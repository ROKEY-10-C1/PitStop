"""AMR 경로 단계와 각도 도우미 — Isaac 없이 import 가능한 순수 코드."""
import math


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(value, limit):
    return max(-limit, min(limit, value))


def make_plan(r):
    """mission.py의 bring+discharge 계획을 그래프용 단순 단계로 옮긴 것."""
    # 게이트는 셀 라인(y=0) 위다. 입고 통로 (gate_x, bay_y) → 통로를 따라 (gate_x, 0) → +x로 정차점
    # (wheel_cell/layout.py 레인). 예전에는 (gate_x, bay_y)라 게이트→정차점이 맵을 대각선으로 가로질렀다.
    gate = (r["gate_x"], 0., 0.)
    aisle = (r["gate_x"], r["bay_y"], r["yaw"]["in"])
    aisle_fwd = (r["gate_x"], r["bay_y"], 0.)
    slot = (r["slot_x"][0], r["bay_y"], r["yaw"]["in"])
    stops = {key: (x, 0., 0.) for key, x in r["stops"].items()}
    out_aisle = (r["return_x"], -r["bay_y"], 0.)
    out_turn = (r["return_x"], -r["bay_y"], r["yaw"]["out"])
    out_slot = (r["slot_x"][0], -r["bay_y"], r["yaw"]["out"])

    def step(name, target, lift, **extra):
        return {"name": name, "target": target, "lift": lift, **extra}

    if r.get("rail"):
        # 레일 셀: B에 한 번 도킹하고 로봇이 레일로 전륜·후륜을 오간다. A·C 정차와 2.720 m 전진이 없다.
        cell = [step("B 정차", stops["B"], "work", report="docked"),
                step("B 작업 대기", stops["B"], "work", wait="B"),
                step("언도크", stops["B"], "carry", report="undocked")]
    else:
        cell = [step("A 정차", stops["A"], "work", report="docked"),
                step("A 작업 대기", stops["A"], "work", wait="A"),
                step("B 정차", stops["B"], "work", report="docked_b"),
                step("B 작업 대기", stops["B"], "work", wait="B"),
                step("C 정차", stops["C"], "work", report="docked_c"),
                step("C 작업 대기", stops["C"], "work", wait="C"),
                step("언도크", stops["C"], "carry", report="undocked")]
    full = [
        step("입고 칸 진입", slot, "entry"),
        step("차 집기", slot, "stand", report="picked"),
        step("이송 높이", slot, "carry"),
        step("입고 통로 복귀", aisle, "carry"),
        step("입고 통로 회전", aisle_fwd, "carry"),
        step("게이트", gate, "work"),
        *cell,
        step("전방 출차", (r["exit_x"], 0., 0.), "carry"),
        step("동쪽 복귀 통로", (r["return_x"], 0., 0.), "carry"),
        step("출고 통로", out_aisle, "carry"),
        step("출고 통로 회전", out_turn, "carry"),
        step("출고 칸 진입", out_slot, "carry"),
        step("차 내려놓기", out_slot, "stand", report="placed"),
        step("행거 내림", out_slot, "entry"),
        step("빈 차 통로 복귀", out_turn, "entry"),
        step("서쪽 통로", (r["gate_x"], -r["bay_y"], r["yaw"]["out"]), "entry"),
        step("서쪽 통로 회전", (r["gate_x"], -r["bay_y"], r["yaw"]["in"]), "entry"),
        step("시작 자리", aisle, "entry"),
    ]
    if r.get("start_at") in ("A", "B"):
        # 차를 실은 AMR이 그 정차점에 서 있는 상태로 시작(시험용, 입고 칸~게이트 생략). Amr.reset이 자세·차를 맞춘다.
        first = "%s 정차" % r["start_at"]
        return full[next(i for i, s in enumerate(full) if s["name"] == first):]
    return full
