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


SLOT_ROUTE = dict(ROUTE, slot_x=[-3.12, -6.5, -9.9], charges=[(-10.6, -9.49), (-10.6, -7.29), (-10.6, -5.09)])


def test_slot_selects_bay_and_charge():
    bring = mission_steps(SLOT_ROUTE, "bring", slot=2)
    assert any(abs(s["target"][0] + 6.5) < 1e-9 for s in bring if s["name"] == "입고 칸 진입")
    discharge = mission_steps(SLOT_ROUTE, "discharge", slot=2)
    assert discharge[-1]["target"][:2] == [-10.6, -7.29]
    assert any(abs(s["target"][0] + 6.5) < 1e-9 for s in discharge if s["name"] == "출고 칸 진입")


def test_default_slot_keeps_first_bay_and_single_charge():
    discharge = mission_steps(ROUTE, "discharge")
    assert discharge[-1]["target"][:2] == [-10.6, -9.49]


def test_out_and_charge_slot_can_differ_from_in_slot():
    discharge = mission_steps(SLOT_ROUTE, "discharge", slot=1, out_slot=3, charge_slot=2)
    assert discharge[-1]["target"][:2] == [-10.6, -7.29]
    assert any(abs(s["target"][0] + 9.9) < 1e-9 for s in discharge if s["name"] == "출고 칸 진입")
