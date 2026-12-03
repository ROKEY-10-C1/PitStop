import json
import os
import sys

sys.path[:0] = [os.path.join(os.path.dirname(__file__), ".."), os.path.join(os.path.dirname(__file__), "..", "..", "..", "..")]
from live import Live  # noqa: E402


def ctrl(state, corner="FL", op="fasten", **m):
    return {"ctrl": {"state": state, "operation": op, "corner": corner, "message": "", **m}}


def test_fasten_precision_recorded_once_per_wheel_and_checked_against_tolerance():
    lv = Live()
    lv.on_fasten_feedback("fasten_left", ctrl("SETTLE", seat_error_mm=2.0), "ORD-1", 10)
    for _ in range(5):                                   # 10 Hz로 같은 DONE이 계속 온다
        lv.on_fasten_feedback("fasten_left", ctrl("DONE", seat_error_mm=0.3, wheel_gap_mm=1.0), "ORD-1", 11)
    lv.on_fasten_feedback("fasten_left", ctrl("DONE", "RL", seat_error_mm=0.9), "ORD-1", 40)
    lv.on_fasten_feedback("fasten_left", ctrl("DONE", "RL", op="reload", seat_error_mm=9), "ORD-1", 50)
    v = lv.precision_view()
    assert [r["wheel"] for r in v["rows"]] == ["RL", "FL"]
    s = v["stats"]["seat_error_mm"]
    assert s["n"] == 2 and s["over"] == 1 and s["tol"] == 0.7


def test_stud_protrusion_is_a_minimum_rule():
    lv = Live()
    lv.on_fasten_feedback("fasten_right", ctrl("DONE", "FR", min_stud_protrusion_mm=2.0), "O", 1)
    lv.on_fasten_feedback("fasten_right", ctrl("DONE", "RR", min_stud_protrusion_mm=5.0), "O", 2)
    s = lv.precision_view()["stats"]["min_stud_protrusion_mm"]
    assert s["min_rule"] and s["over"] == 1


def test_vision_stats_by_function():
    lv = Live()
    for ms in (100, 120, 300):
        lv.on_vision(json.dumps({"fn": "studs", "ok": True, "compute_ms": ms}))
    lv.on_vision(json.dumps({"fn": "studs", "ok": False, "error": "no circle"}))
    f = lv.vision_view()["fns"][0]
    assert f["n"] == 4 and f["ok"] == 3 and f["p50"] == 120 and f["max"] == 300


def test_joint_peaks_and_topic_listing():
    lv = Live()
    lv.on_joint("mount_left", ["j1", "j2"], [0.1, 0.2], [1.0, -2.0], [5.0, -7.0], 1.0)
    lv.on_joint("mount_left", ["j1", "j2"], [0.1, 0.2], [0.5, 0.5], [1.0, 1.0], 1.02)
    a = lv.joint_view()["arms"][0]
    assert a["max_vel"] == [1.0, 2.0] and a["max_eff"] == [5.0, 7.0]
    lv.seen("/clock")
    rows = {r["topic"]: r for r in lv.topic_view({"/clock": None, "/x": 10})}
    assert rows["/clock"]["n"] == 1 and rows["/x"]["n"] == 0
