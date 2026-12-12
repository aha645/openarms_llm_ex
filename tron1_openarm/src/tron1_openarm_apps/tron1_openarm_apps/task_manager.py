#!/usr/bin/env python3
"""Day2-05 LLM → ROS 2 작업 실행: Task Manager.

  /task/command (std_msgs/String)  ← 자연어 명령 (대시보드/터미널)
  /task/status  (std_msgs/String)  → JSON 상태 (대시보드 SSE 로 전달)
  /task/cancel  (std_srvs/Trigger)

    ros2 run tron1_openarm_apps task_manager --ros-args -p planner:=llm      # OPENAI_API_KEY 필요
    ros2 run tron1_openarm_apps task_manager --ros-args -p planner:=offline  # 키 없이
    ros2 topic pub --once /task/command std_msgs/String "{data: '빨간 상자를 왼쪽 작업대로 옮기고 돌아와'}"
"""
import json
import math
import threading
import time
import traceback

from std_msgs.msg import String
from std_srvs.srv import Trigger

from .llm_planner import plan_offline, plan_to_json, plan_with_llm, table_sides, validate_plan
from .robot_skills import RobotSkills, SkillError


class TaskManager:
    def __init__(self):
        self.sk = RobotSkills.create("task_manager")
        n = self.sk
        n.declare_parameter("planner", "llm")
        n.declare_parameter("model", "")
        n.declare_parameter("fallback_offline", True)
        self.pub = n.create_publisher(String, "/task/status", 10)
        n.create_subscription(String, "/task/command", self.on_command, 10, callback_group=n.cb)
        n.create_service(Trigger, "/task/cancel", self.on_cancel, callback_group=n.cb)
        self.lock = threading.Lock()
        self.worker = None
        self.location = "home"
        self.status = {"state": "idle", "command": "", "steps": [], "current": -1, "message": "대기 중",
                       "warnings": [], "planner": n.get_parameter("planner").value, "history": []}
        n.create_timer(1.0, self.publish, callback_group=n.cb)
        # 출발 지점 (map): '왼쪽/오른쪽 작업대' 를 여기서 작업대들 쪽을 바라본 방향으로 정한다 (llm_planner.table_sides)
        self.start_xy = None
        self._start_timer = n.create_timer(0.5, self._record_start, callback_group=n.cb)
        n.log("task_manager 준비 완료 — /task/command 로 자연어 명령을 보내세요")

    def _record_start(self):
        p = self.sk.robot_pose()
        if p is None:
            return
        self.start_xy = (p[0], p[1])
        self._start_timer.cancel()
        sides = table_sides(self.sk.world, self.start_xy)
        self.sk.log(f"[task] 출발 지점 ({p[0]:.2f}, {p[1]:.2f}) 기준 작업대: "
                    + ", ".join(f"{w}={st}" for st, w in sorted(sides.items(), key=lambda kv: kv[1])))

    def publish(self):
        m = String()
        m.data = json.dumps(self.status, ensure_ascii=False)
        self.pub.publish(m)

    def set(self, **kw):
        self.status.update(kw)
        self.publish()

    def on_cancel(self, req, res):
        self.sk.cancel_event.set()
        res.success = True
        res.message = "취소 요청됨"
        return res

    def on_command(self, msg):
        with self.lock:
            if self.worker and self.worker.is_alive():
                self.sk.log("이미 작업 실행 중 — 무시 (먼저 /task/cancel)")
                return
            self.sk.cancel_event.clear()
            self.worker = threading.Thread(target=self.run, args=(msg.data,), daemon=True)
            self.worker.start()

    # ------------------------------------------------------------------
    STATION_NEAR = 1.0       # 기억한 위치에서 이보다 멀면 다른 방법(RViz 목표 등)으로 움직인 것으로 본다 [m] (도킹·옆걸음은 0.6 m 안)

    def robot_state(self):
        """계획을 시작할 때의 (위치 이름, 들고 있는 상자). 위치를 모르면 'unknown' → 계획에 이동 단계가 들어간다."""
        loc = self.location
        pose = self.sk.robot_pose()
        if loc in self.sk.locations and pose is not None:
            x, y = self.sk.locations[loc][:2]
            if math.hypot(pose[0] - x, pose[1] - y) > self.STATION_NEAR:
                self.sk.log(f"[task] 로봇이 {loc} 에서 벗어나 있음 → 위치를 모르는 것으로 보고 계획")
                loc = self.location = None
        return loc or "unknown", next((o for o in self.sk.holding.values() if o), None)

    def make_plan(self, command, location, holding):
        planner = self.sk.get_parameter("planner").value
        sides = table_sides(self.sk.world, self.start_xy)
        if planner == "offline":
            return plan_offline(command, sides, location, holding), "offline"
        try:
            model = self.sk.get_parameter("model").value or None
            return plan_with_llm(command, model=model, sides=sides, location=location, holding=holding), "llm"
        except Exception as e:  # noqa: BLE001
            if self.sk.get_parameter("fallback_offline").value:
                self.sk.log(f"LLM 실패 → 오프라인 계획 사용: {e}")
                return plan_offline(command, sides, location, holding), "offline(fallback)"
            raise

    def run(self, command):
        t0 = time.time()
        self.set(state="planning", command=command, steps=[], current=-1, message="계획 중...", warnings=[])
        try:
            location, holding = self.robot_state()
            plan, used = self.make_plan(command, location, holding)
            steps, warns = validate_plan(plan, start_location=location, holding=holding)
        except Exception as e:  # noqa: BLE001
            self.set(state="rejected", message=str(e))
            self.sk.log(f"[task] 거부: {e}")
            return
        js = plan_to_json(steps)
        for s in js:
            s["status"] = "pending"
        self.set(state="running", steps=js, planner=used, message=plan.reason, warnings=warns)
        self.sk.log(f"[task] 계획({used}): {plan.reason}")
        try:
            for i, s in enumerate(steps):
                if self.sk.cancel_event.is_set():
                    raise SkillError("사용자 취소")
                js[i]["status"] = "running"
                self.set(current=i, steps=js)
                self.execute(s)
                js[i]["status"] = "done"
                self.set(steps=js)
            self.set(state="done", message=f"완료 ({time.time() - t0:.0f}s)")
        except Exception as e:  # noqa: BLE001
            if 0 <= self.status["current"] < len(js):
                js[self.status["current"]]["status"] = "failed"
            self.set(state="failed", steps=js, message=str(e))
            self.sk.get_logger().error(traceback.format_exc())
        finally:
            hist = self.status["history"][-9:] + [{"command": command, "state": self.status["state"],
                                                   "message": self.status["message"]}]
            self.set(history=hist)

    def execute(self, s):
        a = s.action
        if a == "navigate":
            loc = s.location.value
            self.location = None        # 주행 중 실패·취소하면 위치를 '모름'으로 → 다음 계획에서 이동 단계가 반드시 들어감
            self.sk.navigate(loc)
            self.location = loc
        elif a == "pick":
            self.sk.pick(s.object.value)
        elif a == "place":
            self.sk.place(station=(s.location.value if s.location else self.location))
        elif a == "home_arms":
            self.sk.home_arms()
        elif a == "say":
            self.sk.log(f"[say] {s.text}")
        elif a == "wait":
            time.sleep(float(s.seconds or 1.0))


def main():
    tm = TaskManager()
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        tm.sk.shutdown()


if __name__ == "__main__":
    main()
