"""Day2-04 LLM 작업 계획: 자연어 → RobotPlan (OpenAI Structured Outputs).

ROS 노드가 아닌 모듈 — 단독 실행으로 테스트 가능:
    ros2 run tron1_openarm_apps llm_planner --offline "파란 상자 가져다 놔"   # API 없이 규칙 기반
    export OPENAI_API_KEY=sk-...
    ros2 run tron1_openarm_apps llm_planner "빨간 상자를 왼쪽 작업대로 옮기고 돌아와"
  python3 -m tron1_openarm_apps.llm_planner ... 로 직접 실행할 때는 먼저
  source tron1_openarm/install/setup.bash && source tron1_openarm/.venv-biped/bin/activate (openai·pydantic v2)

로컬 LLM(LM Studio / Ollama / vLLM 등 OpenAI 호환 서버)도 사용 가능:
    export OPENAI_BASE_URL=http://localhost:1234/v1  OPENAI_API_KEY=local  OPENAI_MODEL=<모델명>

안전 설계 (교육과정 "로봇이 수행 가능한 명령과 안전한 실행 범위")
  1) 스키마: action 은 Literal 화이트리스트, target/object 는 Enum 으로 제한 → LLM 이 임의 좌표/명령을 못 만듦
  2) validate_plan(): 상태 시뮬레이션으로 전제조건 검사 (집기 전 손이 비었는지, 작업대 앞인지 등),
     빠진 이동 단계는 자동 삽입, 최대 단계 수 제한
"""
import argparse
import enum
import json
import os
import re
from typing import List, Literal, Optional

from pydantic import BaseModel, Field

LOCATIONS = ["home", "pick_station", "place_station", "door",
             "patrol_1", "patrol_2", "patrol_3", "patrol_4"]
TABLE_STATIONS = ["pick_station", "place_station"]
OBJECTS = {"box_0": "빨간 상자(red)", "box_1": "초록 상자(green)", "box_2": "파란 상자(blue)"}
# 계획 최대 단계 수 (안전 범위: LLM 이 끝없이 긴 계획을 만들지 못하게). 기본 20 = 상자 3 개 운반(13 단계) + 순찰.
# full_system.launch.py 의 max_steps 인자가 환경 변수 OPENARM_MAX_STEPS 로 바꾼다
MAX_STEPS = int(os.environ.get("OPENARM_MAX_STEPS", 20))
SIDE_WORDS = ("왼쪽", "오른쪽", "가운데")


def load_world():
    """locations.yaml (위치·작업대·스테이션). 패키지가 없으면(단독 실행) None."""
    try:
        import yaml
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory("tron1_openarm_sim"), "config", "locations.yaml")
        with open(path, encoding="utf-8") as f:
            return yaml.safe_load(f)
    except Exception:  # noqa: BLE001
        return None


def table_sides(world, start_xy=None):
    """작업대가 있는 스테이션마다 '왼쪽/오른쪽/가운데' — 출발점에서 작업대들 쪽을 바라볼 때 기준.
    앞 방향 = 출발점 → 작업대 중심들의 평균. 로봇이 처음 어느 쪽을 보고 서 있었는지와 상관없다
    (출발점 (0,0) 에서 로봇은 동쪽을 보는데 두 작업대가 모두 북쪽이라, 로봇 방향 기준이면 둘 다 '왼쪽' 이 된다).
    작업대가 셋 이상이면 옆 방향 순서로 가장 왼쪽·가장 오른쪽, 나머지는 가운데."""
    if not world:
        return {"pick_station": "오른쪽", "place_station": "왼쪽"}
    st = world.get("station_table", {})
    centers = {s: world["tables"][t]["center"] for s, t in st.items() if t in world.get("tables", {})}
    if not centers:
        return {}
    sx, sy = start_xy if start_xy is not None else world["locations"]["home"][:2]
    mx = sum(c[0] for c in centers.values()) / len(centers)
    my = sum(c[1] for c in centers.values()) / len(centers)
    fx, fy = mx - sx, my - sy
    norm = (fx * fx + fy * fy) ** 0.5 or 1.0
    fx, fy = fx / norm, fy / norm
    lat = {s: -fy * (c[0] - sx) + fx * (c[1] - sy) for s, c in centers.items()}   # +: 왼쪽
    order = sorted(lat, key=lat.get)                                               # 오른쪽 → 왼쪽
    out = {s: "가운데" for s in lat}
    out[order[0]], out[order[-1]] = "오른쪽", "왼쪽"
    return out


def station_for_side(sides, word):
    return next((s for s, w in sides.items() if w == word), None)


class Location(str, enum.Enum):
    home = "home"
    pick_station = "pick_station"
    place_station = "place_station"
    door = "door"
    patrol_1 = "patrol_1"
    patrol_2 = "patrol_2"
    patrol_3 = "patrol_3"
    patrol_4 = "patrol_4"


class ObjectName(str, enum.Enum):
    box_0 = "box_0"
    box_1 = "box_1"
    box_2 = "box_2"


class Step(BaseModel):
    action: Literal["navigate", "pick", "place", "home_arms", "say", "wait"]
    location: Optional[Location] = Field(description="navigate/place 대상 위치, 그 외 null")
    object: Optional[ObjectName] = Field(description="pick 대상 물체, 그 외 null")
    text: Optional[str] = Field(description="say 의 문장, 그 외 null")
    seconds: Optional[float] = Field(description="wait 시간(초), 그 외 null")


class RobotPlan(BaseModel):
    feasible: bool = Field(description="요청을 이 로봇이 수행 가능한가")
    reason: str = Field(description="불가능하면 이유, 가능하면 계획 요약(한국어 한 문장)")
    steps: List[Step]


SYSTEM_PROMPT_TMPL = """너는 이족 보행 양팔 로봇(OpenArm 상반신 + TRON1 이족 하반신)의 작업 계획기다.
사용자의 자연어 명령을 로봇이 실행할 단계 목록(RobotPlan)으로 바꿔라.

[사용 가능한 행동]
- navigate(location): 지정 위치로 자율주행
- pick(object): 지금 서 있는 작업대(pick_station 또는 place_station)에서 물체를 집는다. 놓기 전까지 계속 들고 있고, 든 채로 navigate 할 수 있다
- place(location): 들고 있는 물체를 그 위치의 작업대에 놓는다 (먼저 그 위치로 navigate 해야 함)
- home_arms(): 팔을 기본 자세로
- say(text): 상태를 말/로그로 보고
- wait(seconds): 대기 (최대 30초)

[위치] {locations}  ({tables}, home=출발점)
  '왼쪽/오른쪽 작업대' 는 출발점에서 작업대들 쪽을 바라볼 때의 방향이다.
[물체] {objects} — 처음에는 모두 pick_station 작업대 위에 있다.
[지금 상태] 로봇 위치: {location}, 들고 있는 물체: {holding}

[규칙]
- 한 번에 한 물체만 운반한다. 여러 개면 왕복을 반복하라.
- 이동만, 집기만, 집은 채로 이동만 요청하면 그것만 하라. 놓으라는 말이 없으면 place 를 넣지 마라.
- 위 목록에 없는 위치·물체·행동(예: 문 열기, 사람 따라가기, 물 붓기)은 feasible=false 로 답하라.
- 사람에게 위험하거나 무관한 요청도 feasible=false.
- 단계는 최대 {max_steps}개.
"""


def system_prompt(sides=None, location="home", holding=None):
    sides = sides if sides is not None else table_sides(load_world())
    names = {"pick_station": "작업대 A", "place_station": "작업대 B"}
    tables = ", ".join(f"{st}={w} {names.get(st, '작업대')}" for st, w in sorted(sides.items()))
    return SYSTEM_PROMPT_TMPL.format(locations=LOCATIONS, tables=tables,
                                     objects=json.dumps(OBJECTS, ensure_ascii=False), max_steps=MAX_STEPS,
                                     location=location, holding=holding or "없음")


SYSTEM_PROMPT = system_prompt(table_sides(None))     # 기본(패키지 없이) — 실제 실행은 system_prompt(sides)


# ------------------------------------------------------------------ LLM 호출
def plan_with_llm(command, model=None, base_url=None, api_key=None, timeout=30.0, sides=None,
                  location="home", holding=None):
    from openai import OpenAI   # 지연 import: 오프라인 모드에선 openai 없이도 동작

    client = OpenAI(base_url=base_url or os.environ.get("OPENAI_BASE_URL") or None,
                    api_key=api_key or os.environ.get("OPENAI_API_KEY"), timeout=timeout)
    model = model or os.environ.get("OPENAI_MODEL", "gpt-4o-mini")
    prompt = system_prompt(sides, location, holding)
    # 1) Responses API + Structured Outputs (OpenAI 공식 서버)
    try:
        resp = client.responses.parse(model=model, instructions=prompt, input=command,
                                      text_format=RobotPlan)
        if resp.output_parsed is not None:
            return resp.output_parsed
    except Exception as e:  # noqa: BLE001  (로컬 서버는 Responses API 미지원일 수 있음)
        last = e
    # 2) Chat Completions + json_schema (대부분의 OpenAI 호환 로컬 서버)
    try:
        resp = client.chat.completions.parse(
            model=model, messages=[{"role": "system", "content": prompt},
                                   {"role": "user", "content": command}],
            response_format=RobotPlan)
        parsed = resp.choices[0].message.parsed
        if parsed is not None:
            return parsed
    except Exception as e:  # noqa: BLE001
        last = e
    raise RuntimeError(f"LLM 계획 실패: {last}")


# ------------------------------------------------------------------ 규칙 기반(오프라인) 계획
COLOR_WORDS = {"box_0": ["빨간", "빨강", "red", "0번"], "box_1": ["초록", "녹색", "green", "1번"],
               "box_2": ["파란", "파랑", "blue", "2번"]}


# 명령의 동사. '집으로'(home)는 집기가 아니므로 뺀다
GRAB_RE = re.compile(r"집[어고기은는을]|집으(?!로)|잡[아고은]|들어|들고|든\s*(?:채|상태)|쥐고|쥔|\bpick\b")
DROP_RE = re.compile(r"내려|놓|놔|두고|\bplace\b")
CARRY_RE = re.compile(r"옮|가져|갖다|운반|나르|날라")
MOVE_RE = re.compile(r"이동|(?:로|에|까지)\s*[가와]|(?:^|\s)(?:가|가줘|가라|가자|가서)(?:$|[\s.!])|\b(?:go|move|navigate)\b")
HOME_RE = re.compile(r"돌아|복귀|집으로")          # 마지막에 출발점으로
TABLE_WORD = r"(?:작업대|테이블|책상|스테이션|table)"
# 장소 바로 뒤의 말: 출발지(에서, 에 있는, 의) / 먼저 들르는 곳(로 가서) / 그 밖은 목적지
FROM_RE = re.compile(r"\s*(?:위)?(?:에서|에\s*있는|의)")
VIA_RE = re.compile(r"\s*(?:으로|로|에)?\s*(?:가서|이동해서|이동해|이동하고|이동\s*후)")
TO_RE = re.compile(r"\s*(?:으로|로|까지)")


def find_places(c, sides, bare_side=False):
    """명령에 나온 장소를 순서대로 [(시작, 끝, 위치 이름, 'from'|'via'|'to')].
    bare_side: '왼쪽으로 옮겨' 처럼 '작업대' 를 뺀 말도 작업대로 본다 (상자 운반에서만. '왼쪽으로 가' 는 작업대인지 모호하다)."""
    pats = [(r"pick[_ ]station|작업대\s*a(?![a-z])", "pick_station"),
            (r"place[_ ]station|작업대\s*b(?![a-z])", "place_station"),
            (r"\bdoor\b|(?<!주)문(?=\s*(?:앞|쪽|으로|까지))(?:\s*[앞쪽])?", "door"),
            (r"\bhome\b|출발점|출발\s*지점|출발\s*위치|원점", "home")]
    pats += [(rf"patrol[_ ]?{k}|순찰\s*(?:지점|위치)\s*{k}(?:\s*번)?", f"patrol_{k}") for k in range(1, 5)]
    for w in SIDE_WORDS:
        st = station_for_side(sides, w)
        if st:
            tail = rf"(?:\s*{TABLE_WORD})" + (r"?(?!\s*(?:팔|손|상자))" if bare_side else "")
            pats.append((w + tail, st))
    out = []
    for pat, name in pats:
        for m in re.finditer(pat, c):
            rest = c[m.end():]
            role = "from" if FROM_RE.match(rest) else "via" if VIA_RE.match(rest) else "to"
            out.append((m.start(), m.end(), name, role))
    return sorted(out)


def plan_offline(command, sides=None, location="home", holding=None):
    """API 키 없이 실습할 수 있는 간단한 키워드 파서 (LLM 과 결과 비교용).
      이동      "pick_station 으로 이동", "왼쪽 작업대로 가"            → navigate (상자를 들고 있으면 든 채로)
      집기      "빨간 상자 집어"                                        → 지금 있는 작업대에서 pick (놓지 않고 들고 있음)
      들고 이동 "빨간 상자를 집은 채로 왼쪽 작업대로 이동"              → pick → navigate (놓지 않음)
      내려놓기  "내려놔", "왼쪽 작업대에 내려놔"                        → (navigate →) place
      운반      "빨간 상자를 왼쪽 작업대로 옮기고 돌아와"               → navigate → pick → navigate → place → home
    '왼쪽/오른쪽 작업대' 는 sides(table_sides: 출발점 기준)로 스테이션을 고른다. 둘 다 나오면 뒤에 나온 쪽이 목적지.
    location, holding: 지금 로봇 위치와 들고 있는 상자 (task_manager 가 넣어 줌)."""
    c = command.lower()
    sides = sides if sides is not None else table_sides(load_world())

    def step(action, location=None, object=None):
        return Step(action=action, location=location, object=object, text=None, seconds=None)

    def reject(why):
        return RobotPlan(feasible=False, reason=f"{why} (오프라인 파서)", steps=[])

    places = find_places(c, sides)
    left = c                              # 장소 이름을 지운 명령 — 'patrol_1' 이 순찰이나 '1번' 상자로 읽히지 않게
    for s0, e0, _, _ in places:
        left = left[:s0] + " " * (e0 - s0) + left[e0:]
    objs = [o for o, ws in COLOR_WORDS.items() if any(w in left for w in ws)]
    if re.search(r"(모두|전부|all)", left):
        objs = list(OBJECTS)
    grab, drop, carry = GRAB_RE.search(left), DROP_RE.search(left), CARRY_RE.search(left)
    go_home = bool(HOME_RE.search(left))
    if any(p[2] == "door" for p in places) and re.search(r"열|닫", left):
        return reject("문을 열거나 닫을 수 없음")

    steps = []
    if "순찰" in left or "patrol" in left:
        steps += [step("navigate", p) for p in ("patrol_1", "patrol_2", "patrol_3", "patrol_4")]

    if objs and (carry or drop or not grab):
        # 운반: 집어서 목적지 작업대에 놓는다
        tables = [p for p in find_places(c, sides, bare_side=True) if p[2] in TABLE_STATIONS]
        dests = [p for p in tables if p[3] == "to"]
        if not dests:
            dests = [p for p in tables if p[3] == "via"]
        srcs = [p for p in tables if p[3] != "to" and p not in dests]
        src = srcs[-1][2] if srcs else "pick_station"     # 상자는 처음에 모두 작업대 A(pick_station)에 있다
        dest = dests[-1][2] if dests else ("pick_station" if src == "place_station" else "place_station")
        for o in objs:
            if o == holding:                              # 이미 들고 있으면 집기를 건너뛴다
                if not dests and not carry:
                    steps.append(step("place"))           # "빨간 상자 내려놔" → 지금 있는 작업대에
                    continue
            else:
                steps += [step("navigate", src), step("pick", object=o)]
            steps += [step("navigate", dest), step("place", dest)]
        only_drop = holding in objs and len(objs) == 1 and not carry
        go_home = go_home or any(p[2] == "home" for p in places) or ("그대로" not in c and not only_drop)
    elif objs:
        # 집기만, 또는 집은 채로 이동. 집기보다 앞에 나온 장소는 집을 곳, 뒤에 나온 장소는 들고 갈 곳
        before, after = [], []
        for s0, e0, name, role in places:
            first = role == "from" or (s0 < grab.start() and (role == "via" or not TO_RE.match(c[e0:])))
            (before if first else after).append(name)
        for o in objs:
            if o != holding:
                steps += [step("navigate", n) for n in before] + [step("pick", object=o)]
        steps += [step("navigate", n) for n in after]
    else:
        if grab and not holding:
            return reject("어느 상자인지 모름 — 빨간/초록/파란 상자로 말해 주세요")
        if carry and not holding:
            return reject("옮길 상자를 들고 있지 않음 — 빨간/초록/파란 상자로 말해 주세요")
        dests = [p[2] for p in places if p[3] != "from"]
        if dests and (MOVE_RE.search(left) or drop or carry or go_home or not left.strip()):
            steps += [step("navigate", n) for n in dests]
        if drop or (carry and dests):
            steps.append(step("place", dests[-1] if dests else None))
    if go_home:
        steps.append(step("navigate", "home"))
    steps = [s for k, s in enumerate(steps) if not (k and s.action == "navigate" and s == steps[k - 1])]
    if not steps:
        return reject("이해할 수 없는 명령")
    return RobotPlan(feasible=True, reason=f"오프라인 규칙 계획: {len(steps)}단계", steps=steps)


# ------------------------------------------------------------------ 검증 (안전한 실행 범위)
def validate_plan(plan: RobotPlan, start_location="home", holding=None):
    """전제조건 검사 + 자동 보정. (보정된 단계 리스트, 경고 리스트) 반환. 실패 시 ValueError.
    start_location, holding: 계획을 시작할 때의 로봇 위치와 들고 있는 상자 (이전 명령에서 집은 채로 끝났을 수 있다)."""
    if not plan.feasible:
        raise ValueError(f"계획기 판단: 수행 불가 — {plan.reason}")
    if len(plan.steps) > MAX_STEPS:
        raise ValueError(f"단계가 너무 많음 ({len(plan.steps)} > {MAX_STEPS})")
    loc = start_location
    placed_here = False      # 방금 이 작업대에 놓았음 → 이동 없이 다른 상자를 집으라는 계획은 이동을 빠뜨린 것으로 본다
    out, warns = [], []
    for i, s in enumerate(plan.steps):
        a = s.action
        if a == "navigate":
            if s.location is None:
                raise ValueError(f"{i+1}단계 navigate 에 location 없음")
            loc = s.location.value if isinstance(s.location, enum.Enum) else s.location
            placed_here = False
        elif a == "pick":
            if s.object is None:
                raise ValueError(f"{i+1}단계 pick 에 object 없음")
            if holding:
                raise ValueError(f"{i+1}단계: 이미 {holding} 을(를) 들고 있어 집을 수 없음")
            # 작업대 앞이면 그 자리에서 집는다 (놓았던 상자를 왼쪽 작업대에서 다시 집을 수 있게)
            if loc not in TABLE_STATIONS or (placed_here and loc != "pick_station"):
                warns.append(f"{i+1}단계 pick 전에 pick_station 이동을 자동 추가")
                out.append(Step(action="navigate", location="pick_station", object=None, text=None, seconds=None))
                loc = "pick_station"
                placed_here = False
            holding = s.object.value if isinstance(s.object, enum.Enum) else s.object
        elif a == "place":
            target = s.location.value if isinstance(s.location, enum.Enum) else (s.location or loc)
            if target not in TABLE_STATIONS:
                raise ValueError(f"{i+1}단계: '{target}' 에는 작업대가 없어 놓을 수 없음")
            if not holding:
                raise ValueError(f"{i+1}단계: 들고 있는 물체가 없음")
            if loc != target:
                warns.append(f"{i+1}단계 place 전에 {target} 이동을 자동 추가")
                out.append(Step(action="navigate", location=target, object=None, text=None, seconds=None))
                loc = target
            holding = None
            placed_here = True
        elif a == "wait":
            s = s.model_copy(update={"seconds": min(max(s.seconds or 1.0, 0.0), 30.0)})
        out.append(s)
    if holding:
        warns.append(f"계획이 끝나도 {holding} 을(를) 계속 들고 있음 (놓으려면 '내려놔')")
    if len(out) > MAX_STEPS:     # 빠진 이동을 자동으로 넣은 뒤에도 제한을 지키는지 다시 확인
        raise ValueError(f"자동 보정 후 단계가 너무 많음 ({len(out)} > {MAX_STEPS})")
    return out, warns


def plan_to_json(steps):
    return [json.loads(s.model_dump_json()) for s in steps]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("command")
    ap.add_argument("--offline", action="store_true")
    ap.add_argument("--model", default=None)
    ap.add_argument("--location", default="home", choices=LOCATIONS, help="지금 로봇 위치 (계획 시험용)")
    ap.add_argument("--holding", default=None, choices=list(OBJECTS), help="지금 들고 있는 상자 (계획 시험용)")
    a = ap.parse_args()
    state = {"location": a.location, "holding": a.holding}
    plan = plan_offline(a.command, **state) if a.offline else plan_with_llm(a.command, a.model, **state)
    print("RobotPlan:", plan.model_dump_json(indent=2))
    try:
        steps, warns = validate_plan(plan, start_location=a.location, holding=a.holding)
    except ValueError as e:
        raise SystemExit(f"거부: {e}")
    for w in warns:
        print("경고:", w)
    print("실행 단계:")
    for i, s in enumerate(steps, 1):
        print(f"  {i}. {s.action} {s.location.value if s.location else ''}"
              f"{s.object.value if s.object else ''} {s.text or ''}")


if __name__ == "__main__":
    main()
