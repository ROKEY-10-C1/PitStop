"""AMR 경로 단계와 각도 도우미 — Isaac 없이 import 가능한 순수 코드."""
import math


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(value, limit):
    return max(-limit, min(limit, value))


def lift_gap(r, a, b, margin):
    """리프트를 a → b로 옮길 때, 남은 거리가 이만큼이면 다음 이동을 시작해도 되는 값(목표 b 기준).
    margin = a에서 b 쪽으로 최소한 움직여야 하는 거리(간섭 여유). 높이 표가 없으면 겹치지 않음(1 mm)."""
    lift = r.get("lift")
    if not lift or a not in lift or b not in lift:
        return 1e-3
    return max(abs(lift[b] - lift[a]) - margin, 1e-3)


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
    charge = r["charge"]                        # 충전 칸 (x, y): AMR은 -x를 보고 선다(wheel_cell/build.charging_bays)

    def step(name, target, lift, field="full", **extra):
        # field: 안전 라이다 구역 세트(safety.py). near = 차 밑·도크 근접 작업(경고 구역 없음), idle = 서서 판정 쉼
        return {"name": name, "target": target, "lift": lift, "field": field, **extra}

    # 레일 셀: B에 한 번 도킹하고 로봇이 레일로 전륜·후륜을 오간다.
    cell = [step("B 정차", stops["B"], "work", report="docked", field="near"),
            step("B 작업 대기", stops["B"], "work", wait="B", field="idle"),
            # 받침대가 없으니 내리면서 바로 출발(work → carry는 다음 이동 중에 마저)
            step("언도크", stops["B"], "carry", report="undocked", field="near",
                 lift_tol=lift_gap(r, "work", "carry", 0.))]
    # fine=True: 차 밑 정차는 마커 정밀 맞춤(0.5 mm)으로 끝낸다. 레인 정차(±20 mm)로 들면 차가 AMR 위에서
    # 그만큼 어긋난다(2026-12-02 사용자: 어긋남이 생기는 걸 먼저 막아야 함)
    full = [
        step("입고 칸 진입", slot, "entry", field="near", fine=True),
        step("차 집기", slot, "stand", report="picked", field="near"),
        # 차가 받침대 위로 2 cm 넘게 뜨면 출발(나머지는 이동하면서 올림, 2026-11-30)
        step("이송 높이", slot, "carry", field="near", lift_tol=lift_gap(r, "carry", "stand", .02)),
        step("입고 통로 복귀", aisle, "carry"),
        step("입고 통로 회전", aisle_fwd, "carry"),
        step("게이트", gate, "work"),
        *cell,
        step("전방 출차", (r["exit_x"], 0., 0.), "carry", field="cell"),
        step("동쪽 복귀 통로", (r["return_x"], 0., 0.), "carry"),
        step("출고 통로", out_aisle, "carry"),
        step("출고 통로 회전", out_turn, "carry"),
        step("출고 칸 진입", out_slot, "carry", field="near", fine=True),
        step("차 내려놓기", out_slot, "stand", report="placed", field="near"),
        # 행거가 차 밑에서 3 cm 내려가면 빠져나간다(나머지는 이동하면서 내림)
        step("행거 내림", out_slot, "entry", field="near", lift_tol=lift_gap(r, "stand", "entry", .03)),
        # 차를 두고 바로 서쪽 통로 끝으로(동쪽 출고 통로 머리로 되돌아가지 않는다, 2026-11-30)
        step("서쪽 통로", (r["gate_x"], -r["bay_y"], r["yaw"]["out"]), "entry"),
        # 끝: 서쪽 통로 끝에서 -x로 돌아 충전 칸 줄에 맞춘 뒤 곧게 들어가 충전기 앞에 선다(2026-11-30)
        step("충전 칸 회전", (r["gate_x"], -r["bay_y"], math.pi), "entry"),
        step("충전 칸 줄 맞춤", (r["gate_x"], charge[1], math.pi), "entry"),
        step("충전 칸 주차", (charge[0], charge[1], math.pi), "entry", report="charging"),
    ]
    if r.get("start_at") == "GATE":
        # 셀 입구(게이트)에서 1번 차를 실은 채 시작(AMR 두 대 구성의 1번). Amr.reset이 자세·차를 맞춘다.
        return full[next(i for i, s in enumerate(full) if s["name"] == "게이트"):]
    if r.get("start_at") == "B":
        # 차를 실은 AMR이 그 정차점에 서 있는 상태로 시작(시험용, 입고 칸~게이트 생략). Amr.reset이 자세·차를 맞춘다.
        first = "%s 정차" % r["start_at"]
        return full[next(i for i, s in enumerate(full) if s["name"] == first):]
    return full
