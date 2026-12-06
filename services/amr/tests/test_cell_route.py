"""services.amr.cell_route 순수 시험 — Isaac PC에서: python3 -m pytest services/amr/tests -q"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from cell_route import mission_steps  # noqa: E402

ROUTE = {  # isaac/tests/test_pure.py의 ROUTE + lift 표
    "gate_x": -7.5, "bay_y": 9.69, "slot_x": [-3.12], "stops": {"B": 2.008},
    "exit_x": 11.1, "return_x": 13.1, "yaw": {"in": -math.pi / 2, "out": math.pi / 2},
    "charge": (-10.6, -9.49), "lift": {"entry": 0., "stand": .05, "carry": .08, "work": .12},
}


def test_bring_ends_with_dock():
    s = mission_steps(ROUTE, "bring")
    assert s[0]["name"] == "입고 칸 진입" and s[-1]["kind"] == "dock"
    assert s[-1]["post"] == ["lift:work", "station:B"]
    assert [x["name"] for x in s if "report:picked" in x["post"]] == ["차 집기"]


def test_discharge_starts_with_release_and_parks():
    s = mission_steps(ROUTE, "discharge")
    assert s[0]["kind"] == "release" and s[0]["post"] == ["wait:B"]
    assert s[1]["pre"][0] == "report:undocked"
    assert s[-1]["post"][-1] == "report:charging"


def test_steps_lift_before_move():
    s = mission_steps(ROUTE, "bring")
    names = [x["name"] for x in s]
    assert s[names.index("차 집기")]["kind"] == "lift"
    assert s[names.index("게이트")]["post"] == ["lift:work"]


def test_lift_tol_passes_through_for_overlap():
    s = {x["name"]: x for x in mission_steps(ROUTE, "bring")}
    assert abs(s["게이트"]["lift_tol"] - 0.04) < 1e-9          # carry → work 전부 이동 중에
    assert abs(s["이송 높이"]["lift_tol"] - 0.01) < 1e-9        # stand → carry, 2 cm 뜨면 출발
    assert s["차 집기"]["lift_tol"] is None                     # 차 밑 정차 뒤 제자리 리프트


def test_mission_steps_slot():
    route = {**ROUTE, "slot_x": [-3.12, 0., 3.12]}
    s = mission_steps(route, "bring", 2)
    assert next(x for x in s if x["name"] == "차 집기")["target"][0] == 0.


def test_gate_wait_stays_in_bring():
    """게이트 대기는 bring 안(제자리에서 wait:gate), bring/discharge 경계는 B 작업 대기 그대로."""
    bring = mission_steps({**ROUTE, "gate_wait": True}, "bring")
    gate = next(s for s in bring if s["name"] == "게이트 대기")
    assert gate["kind"] == "lift" and gate["post"] == ["wait:gate"]
    assert bring[-1]["name"] == "B 정차"
    assert mission_steps({**ROUTE, "gate_wait": True}, "discharge")[0]["name"] == "B 작업 대기"
