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


def make_plan(r, slot=1):
    """mission.py의 bring+discharge 계획을 그래프용 단순 단계로 옮긴 것.

    slot: 주문 칸 번호 1~3(입고 칸 = 출고 칸 = 충전 칸 번호, 2026-12-05 AGV 여러 대). 1이면 지금 1대 공정과 같다."""
    if not 1 <= slot <= len(r["slot_x"]):
        raise ValueError("칸 번호는 1~%d: %r" % (len(r["slot_x"]), slot))
    # 게이트는 셀 라인(y=0) 위다. 입고 통로 (gate_x, bay_y) → 통로를 따라 (gate_x, 0) → +x로 정차점
    # (isaac/scene_build/layout.py 레인). 예전에는 (gate_x, bay_y)라 게이트→정차점이 맵을 대각선으로 가로질렀다.
    gate = (r["gate_x"], 0., 0.)
    aisle = (r["gate_x"], r["bay_y"], r["yaw"]["in"])
    aisle_fwd = (r["gate_x"], r["bay_y"], 0.)
    slot_x = r["slot_x"][slot - 1]
    in_slot = (slot_x, r["bay_y"], r["yaw"]["in"])
    stops = {key: (x, 0., 0.) for key, x in r["stops"].items()}
    out_aisle = (r["return_x"], -r["bay_y"], 0.)
    out_turn = (r["return_x"], -r["bay_y"], r["yaw"]["out"])
    out_slot = (slot_x, -r["bay_y"], r["yaw"]["out"])
    charge = r["charges"][slot - 1] if r.get("charges") else r["charge"]   # 충전 칸 (x, y): AMR은 -x를 보고 선다(isaac/scene_build/build.charging_bays)

    def step(name, target, lift, field="full", world=True, **extra):
        # world: 마커·재위치·정밀 맞춤 없이 월드 좌표(AMCL)로만 간다. B 정차만 마커 fine_dock(2026-12-03)
        # field: 안전 라이다 구역 세트(safety.py). near = 차 밑·도크 근접 작업(경고 구역 없음), idle = 서서 판정 쉼
        return {"name": name, "target": target, "lift": lift, "field": field, "world": world, **extra}

    # 레일 셀: B에 한 번 도킹하고 로봇이 레일로 전륜·후륜을 오간다.
    cell = [step("B 정차", stops["B"], "work", report="docked", field="near", world=False),
            step("B 작업 대기", stops["B"], "work", wait="B", field="idle"),
            # 받침대가 없으니 내리면서 바로 출발(work → carry는 다음 이동 중에 마저)
            step("언도크", stops["B"], "carry", report="undocked", field="near",
                 lift_tol=lift_gap(r, "work", "carry", 0.))]
    # 12/03: 출발점~B 직전, B 출발~충전 칸은 월드 좌표만 쓴다(칸 진입의 마커 정밀 맞춤 fine 제거)
    full = [
        step("입고 칸 진입", in_slot, "entry", field="near"),
        step("차 집기", in_slot, "stand", report="picked", field="near"),
        # 차가 받침대 위로 2 cm 넘게 뜨면 출발(나머지는 이동하면서 올림, 2026-11-30)
        step("이송 높이", in_slot, "carry", field="near", lift_tol=lift_gap(r, "carry", "stand", .02)),
        step("입고 통로 복귀", aisle, "carry"),
        step("입고 통로 회전", aisle_fwd, "carry"),
        # 여러 대 공정(gate_wait, 2026-12-05): 돈 그 자리(셀 축 밖)에서 /cell/gate_clear를 기다린다(앞 차 출차·설비 준비)
        *([step("게이트 대기", aisle_fwd, "carry", wait="gate", field="idle")] if r.get("gate_wait") else []),
        # 차를 실은 뒤라 위치와 무관: 올리면서 B 접근을 시작(남은 리프트는 이동 중에, 2026-12-04)
        step("게이트", gate, "work", world=False, lift_tol=lift_gap(r, "carry", "work", 0.)),
        *cell,
        step("전방 출차", (r["exit_x"], 0., 0.), "carry", field="cell"),
        step("동쪽 복귀 통로", (r["return_x"], 0., 0.), "carry"),
        step("출고 통로", out_aisle, "carry"),
        step("출고 통로 회전", out_turn, "carry"),
        step("출고 칸 진입", out_slot, "carry", field="near"),
        step("차 내려놓기", out_slot, "stand", report="placed", field="near"),
        # 행거가 차 밑에서 3 cm 내려가면 빠져나간다(나머지는 이동하면서 내림)
        step("행거 내림", out_slot, "entry", field="near", lift_tol=lift_gap(r, "stand", "entry", .03)),
        # 차를 두고 바로 서쪽 통로 끝으로(동쪽 출고 통로 머리로 되돌아가지 않는다, 2026-11-30)
        step("서쪽 통로", (r["gate_x"], -r["bay_y"], r["yaw"]["out"]), "entry"),
    ]
    # 끝: 서쪽 통로 끝에서 -x로 돌아 충전 칸 줄에 맞춘 뒤 곧게 들어가 충전기 앞에 선다(2026-11-30).
    # AGV 3대(charge_lane_x, 2026-12-05): 옆 충전 칸에 다른 AGV가 서 있으므로, 옆으로 동쪽 차선까지 비킨 뒤 돌고
    # 줄을 맞춘다(통로 끝 x에서 돌면 행거 포함 회전 반경이 옆 칸 AGV 행거 끝과 약 0.5 m 겹친다)
    lane_x = r.get("charge_lane_x", r["gate_x"])
    if lane_x != r["gate_x"]:
        full.append(step("충전 칸 차선", (lane_x, -r["bay_y"], r["yaw"]["out"]), "entry"))
    full += [
        step("충전 칸 회전", (lane_x, -r["bay_y"], math.pi), "entry"),
        step("충전 칸 줄 맞춤", (lane_x, charge[1], math.pi), "entry"),
        step("충전 칸 주차", (charge[0], charge[1], math.pi), "entry", report="charging"),
    ]
    return full


def agv_starts(agvs, start, charges):
    """장면 시작 자세(2026-12-05): AGV 1대면 지금 출발점 하나, 여러 대면 AGV k가 충전 칸 k에 -x를 보고 선다."""
    if agvs == 1:
        return [tuple(start)]
    if not 1 <= agvs <= len(charges):
        raise ValueError("AGV 수는 1~%d: %r" % (len(charges), agvs))
    return [(float(x), float(y), math.pi) for x, y in charges[:agvs]]
