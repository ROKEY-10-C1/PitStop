"""관제 상태 모델 시험(ROS 없음): python3 -m pytest control_tower/app/tests -q"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..", "..", "..", "..")))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..")))

from model import STALL_LIMIT_S, CellModel  # noqa: E402


def make():
    t = {"now": 0.}
    m = CellModel(clock=lambda: t["now"])
    m.on_clock(0.)
    return m, t


def tick(m, t, sec):
    t["now"] = sec
    m.on_clock(sec)


def test_cmd_then_done_marks_wheel_and_clears_running():
    m, t = make()
    m.ingest("/mount_robot/left/cmd", "FL:release")
    assert m.snapshot()["cards"]["mount_left"]["tone"] == "ok"
    tick(m, t, 2)
    m.ingest("/mount_robot/left/state", "FL:release:done")
    s = m.snapshot()
    assert s["wheels"]["FL"] == "mounted"
    assert s["alerts"] == []


def test_running_past_limit_becomes_stall_alert():
    m, t = make()
    m.ingest("/fasten_robot/right/cmd", "RR:tighten")
    tick(m, t, STALL_LIMIT_S["tighten"] + 1)
    a = m.snapshot()["alerts"]
    assert a and a[0]["severity"] == "정체" and a[0]["device"] == "우측 체결"


def test_fail_reason_maps_to_sentence():
    m, t = make()
    m.ingest("/fasten_robot/right/cmd", "RR:tighten")
    m.ingest("/fasten_robot/right/state", "RR:tighten:fail:vision")
    a = m.snapshot()["alerts"][0]
    assert a["severity"] == "작업 중단" and "카메라" in a["cause"]


def test_fasten_carriage_move_from_feedback_and_stall():
    m, t = make()
    fb = lambda pos, x, moving: m.ingest("/fasten_robot/left/feedback", json.dumps({"rail": {"pos": pos, "x": x, "moving": moving}}))
    fb("F", 4.99, False)
    fb("F", 4.5, True)
    s = m.snapshot()
    assert s["carriages"]["frail_left"]["moving"] is True
    tick(m, t, STALL_LIMIT_S["frail"] + 5)
    assert any(a["device"] == "좌측 체결 캐리지" and a["stall"] for a in m.snapshot()["alerts"])
    fb("R", 2.27, False)
    s = m.snapshot()
    assert not s["alerts"] and s["carriages"]["frail_left"]["pos"] == "R"


def test_new_order_resets_wheels_and_counts_history():
    m, t = make()
    m.ingest("/fasten_robot/left/state", "FL:tighten:done")
    assert m.wheels["FL"] == "fastened"
    m.ingest("/cell/order_state", json.dumps({"active": {"order_id": "ORD-2"}, "history": [{"order_id": "ORD-1", "code": "done"}]}))
    s = m.snapshot()
    assert s["wheels"]["FL"] == "none" and s["kpi"]["done"] == 1 and s["kpi"]["rate"] == 100.0


def test_subscribed_topics_come_from_contract():
    m, _ = make()
    assert "/rail/left/state" in m.topic_slot and "/fasten_robot/right/feedback" in m.topic_slot


def test_not_at_pick_is_retry_not_alarm():
    m, t = make()
    m.ingest("/mount_robot/left/cmd", "FL:pick")
    m.ingest("/mount_robot/left/state", "FL:pick:fail:not_at_pick")
    m.ingest("/mount_robot/left/cmd", "FL:pick")          # 시퀀서가 1 s 뒤 다시 보냄
    s = m.snapshot()
    assert s["alerts"] == [] and "판별" in s["cards"]["mount_left"]["state"]


def test_hold_and_safety_are_json():
    m, t = make()
    m.ingest("/cell/hold_state", json.dumps({"state": "held", "active": [], "deferred": 1}))
    m.ingest("/amr_1/safety", json.dumps({"amr": "amr_1", "state": "stop", "field": "full"}))
    sev = [a["severity"] for a in m.snapshot()["alerts"]]
    assert sev[0] == "안전 정지" and "경고" in sev


def test_feedback_job_is_truth():
    m, t = make()
    m.ingest("/fasten_robot/left/feedback", json.dumps({"job": "FL:tighten", "busy": True}))
    c = m.snapshot()["cards"]["fasten_left"]
    assert c["state"].startswith("FL 체결")


def test_return_chip_needs_p0_first():
    m, t = make()
    for w in ("RL", "RR"):
        side = "left" if w == "RL" else "right"
        m.ingest("/mount_robot/%s/state" % side, "%s:judge:done" % w)
        m.ingest("/rail/%s/state" % side, "P+:move:done")          # 시작 위치 이동
    assert m.snapshot()["chips"]["장착"][-1]["state"] != "done"
    for side in ("left", "right"):
        m.ingest("/rail/%s/state" % side, "P0:move:done")
        m.ingest("/rail/%s/state" % side, "P+:move:done")
    assert m.snapshot()["chips"]["장착"][-1]["state"] == "done"


def test_fasten_wait_behind_moving_carriage_is_one_alarm():
    m, t = make()
    m.ingest("/fasten_robot/left/cmd", "FL:reload")
    m.ingest("/fasten_robot/left/feedback", json.dumps({"job": "FL:reload", "rail": {"pos": "F", "x": 4.99, "moving": False}}))
    m.ingest("/fasten_robot/left/feedback", json.dumps({"job": "FL:reload", "rail": {"pos": "F", "x": 4.5, "moving": True}}))
    tick(m, t, 200)
    a = m.snapshot()["alerts"]
    assert [x["device"] for x in a] == ["좌측 체결 캐리지"]


def test_alarm_lifecycle_raise_ack_clear():
    m, t = make()
    m.ingest("/fasten_robot/right/cmd", "RR:tighten")
    m.ingest("/fasten_robot/right/state", "RR:tighten:fail:vision")
    v = m.alarm_view()
    assert v["kpi"]["active"] == 1 and v["kpi"]["unacked"] == 1
    assert m.ack(v["active"][0]["id"]) and m.alarm_view()["kpi"]["unacked"] == 0
    m.ingest("/fasten_robot/right/cmd", "RR:tighten")        # 다시 시도 → 실패 상태가 풀림
    tick(m, t, 5)
    v = m.alarm_view()
    assert v["kpi"]["active"] == 0 and v["history"][0]["state"] == "해제"


def test_amr_step_uses_mission_status_not_isaac_plan0():
    """ROS 구동에서는 Isaac feedback의 step이 plan[0] '입고 칸 진입'에 멈춘다 → mission status의 구간을 쓴다(2026-12-04)."""
    m, t = make()
    m.ingest("/amr_1/feedback", json.dumps({"amrs": [{"amr": "amr_1", "step": "입고 칸 진입", "x": 1.0}]}))
    assert m.snapshot()["amrs"][0]["step"] == "입고 칸 진입"       # status가 오기 전에는 예전 값
    m.ingest("/amr_1/status", json.dumps({"stage": "running", "leg": "출고 칸 진입", "leg_index": 9, "leg_count": 13}))
    assert m.snapshot()["amrs"][0]["step"] == "[10/13] 출고 칸 진입"
    m.ingest("/amr_1/status", json.dumps({"stage": "idle", "leg": "", "leg_index": 0, "leg_count": 0}))
    assert m.snapshot()["amrs"][0]["step"] == "대기"


def test_cell_restart_clears_previous_run_alarms():
    """셀이 다시 시작해 sim 시각이 되돌아가면 이전 실행의 실패·대기 상태를 비운다(가짜 '작업 중단' 방지)."""
    m, t = make()
    tick(m, t, 100)
    m.ingest("/fasten_robot/left/cmd", "FL:tighten")
    m.ingest("/fasten_robot/left/state", "FL:tighten:fail:not_mounted")
    m.ingest("/fasten_robot/right/cmd", "RR:tighten")
    assert any(a["severity"] == "작업 중단" for a in m.alerts())
    tick(m, t, 5)                                                    # 새 실행: 시각이 되돌아감
    assert m.alerts() == []


def test_mount_events_and_amr_fault_reach_screen():
    m, t = make()
    m.ingest("/mount_robot/left/feedback", json.dumps({"job": "FL:insert", "events": [
        {"code": "jam_retry", "wheel": "FL", "attempt": 1}, {"code": "stud_phase", "wheel": "FL", "found": False, "shots": 5}]}))
    texts = [e["text"] for e in m.snapshot()["events"]]
    assert any("걸림, 재시도 1회" in x for x in texts) and any("스터드 위상 못 찾음 (5장)" in x for x in texts)
    m.ingest("/amr_1/status", json.dumps({"stage": "fault", "leg": "전방 출차", "fault": {"code": "dock_failed"}}))
    a = [x for x in m.alerts() if x["device"] == "AMR 1"]
    assert a and a[0]["severity"] == "작업 중단" and "도킹 실패" in a[0]["cause"]
    m.ingest("/amr_1/status", json.dumps({"stage": "running", "leg": "x", "fault": None, "estop": True}))
    assert any(x["severity"] == "안전 정지" for x in m.alerts())
