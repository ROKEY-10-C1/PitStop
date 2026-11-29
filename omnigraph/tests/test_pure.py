"""Isaac 없이 도는 cell_runtime 순수 로직 시험.

Isaac PC에서: python3 -m pytest /tmp/cn7_build/omnigraph/tests -q  (로컬 PC에서는 돌리지 않는다)
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from cell_runtime.plan import clamp, make_plan, wrap  # noqa: E402
from cell_runtime.robots import FakeRobot, parse_cmd  # noqa: E402

ROUTE = {
    "gate_x": -7.5, "bay_y": 9.69, "slot_x": [-3.12], "stops": {"A": -.45, "B": 2.008, "C": 3.937},
    "exit_x": 11.1, "return_x": 13.1, "yaw": {"in": -math.pi / 2, "out": math.pi / 2},
}


def test_plan_order():
    plan = make_plan(ROUTE)
    assert len(plan) == 24
    assert [s["wait"] for s in plan if "wait" in s] == ["A", "B", "C"]
    reports = [s["report"] for s in plan if "report" in s]
    assert reports == ["picked", "docked", "docked_b", "docked_c", "undocked", "placed"]
    assert plan[-1]["target"] == (-7.5, 9.69, -math.pi / 2)


def test_math():
    assert abs(wrap(3 * math.pi) - math.pi) < 1e-9
    assert clamp(5., 1.) == 1. and clamp(-5., 1.) == -1. and clamp(.3, 1.) == .3


def test_parse_cmd():
    assert parse_cmd("FL:pick") == ("FL", "pick")
    assert parse_cmd(" RR:seat ") == ("RR", "seat")
    assert parse_cmd("XX:pick") is None
    assert parse_cmd("FL") is None
    assert parse_cmd("") is None


def test_fake_robot_done_after_duration():
    r = FakeRobot("mount_left", {"default": 1., "pick": .5})
    assert r.request("FL:pick") is None
    assert r.update(.3) is None
    assert r.update(.3) == "FL:pick:done"
    assert not r.busy


def test_fake_robot_busy_and_repeat():
    r = FakeRobot("mount_left", {"default": 1.})
    r.request("FL:pick")
    assert r.request("FR:pick") == "FR:pick:busy"
    assert r.update(1.) == "FL:pick:done"
    assert r.request("FL:pick") is None            # 같은 명령을 다시 보내도 다시 처리
    assert r.update(1.) == "FL:pick:done"


def test_fake_robot_bad_cmd_and_reset():
    r = FakeRobot("fasten_right", {"default": 1.})
    assert r.request("nope") == "nope:fail:format"
    r.request("RL:tighten")
    r.reset()
    assert not r.busy and r.update(5.) is None


def test_rail_plan():
    plan = make_plan({**ROUTE, "rail": True})
    assert [s["wait"] for s in plan if "wait" in s] == ["B"]
    assert [s["report"] for s in plan if "report" in s] == ["picked", "docked", "undocked", "placed"]
    assert len(plan) == 20


def test_lane_following():
    """고정 레인 추종: 연속한 두 목표 사이에 x와 y가 동시에 바뀌지 않는다(대각선 이동 없음)."""
    for rail in (False, True):
        plan = make_plan({**ROUTE, "rail": rail})
        start = (ROUTE["gate_x"], ROUTE["bay_y"])
        prev = start
        for s in plan:
            x, y, _ = s["target"]
            assert abs(x - prev[0]) < 1e-9 or abs(y - prev[1]) < 1e-9, (s["name"], prev, (x, y))
            prev = (x, y)


def test_start_at_dock():
    plan = make_plan({**ROUTE, "rail": True, "start_at": "B"})
    assert plan[0]["name"] == "B 정차" and plan[0]["report"] == "docked"
    assert [s["report"] for s in plan if "report" in s] == ["docked", "undocked", "placed"]
