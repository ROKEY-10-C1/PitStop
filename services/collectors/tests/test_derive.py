"""derive: 레일 셀 토픽(로봇 cmd·state, AMR 상태, /clock) → 표 줄. ROS·DB 없이 돈다."""
from pathlib import Path

from services.collectors.derive import TABLE_KEYS, Deriver

RUN = "11111111-1111-4111-8111-111111111111"
RUN2 = "22222222-2222-4222-8222-222222222222"


def feed(d, seq):
    """[(wall, topic, text)] 또는 ("clock", sim_s)를 차례로 넣고 나온 Row를 모은다. clock의 wall은 sim_s."""
    out = []
    for item in seq:
        if item[0] == "clock":
            out += d.on_clock(item[1], item[1])
        else:
            wall, topic, text = item
            out += d.on_message(topic, text, float(wall))
    return out


def only(rows, table):
    [r] = [r for r in rows if r.table == table]
    return r


def test_cmd_state_pair_makes_step():
    d = Deriver(new_id=lambda: RUN)
    rows = feed(d, [("clock", 0.1), (1.0, "/mount_robot/left/cmd", "FL:pick"),
                    ("clock", 4.3), (4.3, "/mount_robot/left/state", "FL:pick:done")])
    st = only(rows, "step_results")
    assert st.key == (RUN, 1, "mount_left", "FL", "pick", 1)
    assert st.values["start_s"] == 0.1 and round(st.values["duration_s"], 1) == 4.2 and st.values["result"] == "done"
    assert st.values["fail_code"] is None


def test_fail_reason_and_retry_attempt():
    rows = feed(Deriver(new_id=lambda: RUN), [("clock", 1.), (1, "/mount_robot/left/cmd", "FL:insert"),
                                             (2, "/mount_robot/left/state", "FL:insert:fail:jam"),
                                             (3, "/mount_robot/left/cmd", "FL:insert"),
                                             (4, "/mount_robot/left/state", "FL:insert:done")])
    a, b = [r for r in rows if r.table == "step_results"]
    assert (a.key[-1], a.values["result"], a.values["fail_code"]) == (1, "fail", "jam")
    assert (b.key[-1], b.values["result"]) == (2, "done")


def test_busy_ignored_and_rail_wheel_dash():
    rows = feed(Deriver(new_id=lambda: RUN), [("clock", 1.), (1, "/rail/left/cmd", "P+:move"),
                                             (1.1, "/rail/left/state", "P+:move:busy"),
                                             (6, "/rail/left/state", "P+:move:done")])
    st = only(rows, "step_results")
    assert st.key == (RUN, 1, "rail_left", "-", "P+:move", 1)


def test_charging_ends_run_with_wheel_results():
    seq = [("clock", .5)] + [x for w, side in (("FL", "left"), ("FR", "right")) for x in (
        (1, f"/mount_robot/{side}/cmd", f"{w}:judge"), (2, f"/mount_robot/{side}/state", f"{w}:judge:done"),
        (3, f"/fasten_robot/{side}/cmd", f"{w}:tighten"), (4, f"/fasten_robot/{side}/state", f"{w}:tighten:done"))]
    rows = feed(Deriver(new_id=lambda: RUN), seq + [(9, "/amr_1/state", "charging")])
    end = [r for r in rows if r.table == "runs"][-1]
    wheels = {r.key[2]: r for r in rows if r.table == "wheel_results"}
    assert end.values["result"] == "ok" and end.values["complete"] is True
    assert wheels["FL"].values["mounted"] and wheels["FL"].values["fastened"] and set(wheels) == {"FL", "FR"}
    assert end.values["counts"] == {"step_results": 4, "wheel_results": 2, "events": 1}


def test_clock_reset_aborts_and_starts_new():
    ids = iter([RUN, RUN2])
    d = Deriver(new_id=lambda: next(ids))
    rows = feed(d, [("clock", 1.), (1, "/mount_robot/left/cmd", "FL:pick"), ("clock", 50.), ("clock", .2),
                    (.3, "/mount_robot/left/cmd", "FL:prepare")])
    runs = [r for r in rows if r.table == "runs"]
    assert [r.key[0] for r in runs] == [RUN, RUN, RUN2] and runs[1].values["result"] == "aborted"
    assert runs[1].values["complete"] is False


def test_joined_mid_run_incomplete():
    rows = feed(Deriver(new_id=lambda: RUN), [("clock", 80.), (80, "/mount_robot/left/cmd", "RL:pick"),
                                             (81, "/amr_1/state", "charging")])
    end = [r for r in rows if r.table == "runs"][-1]
    assert end.values["result"] == "ok" and end.values["complete"] is False


def test_amr_legs_become_steps():
    rows = feed(Deriver(new_id=lambda: RUN), [("clock", .1), (.1, "/amr_1/state", "docked"), ("clock", 117.5),
                                             (117.5, "/amr_1/state", "undocked"), ("clock", 170.7),
                                             (170.7, "/amr_1/state", "placed"), ("clock", 187.8),
                                             (187.8, "/amr_1/state", "charging")])
    legs = [(r.key[4], round(r.values["duration_s"], 1)) for r in rows if r.table == "step_results"]
    assert legs == [("cell_work", 117.4), ("outbound", 53.2), ("return", 17.1)]
    assert all(r.key[2:4] == ("amr", "-") for r in rows if r.table == "step_results")
    end = [r for r in rows if r.table == "runs"][-1]
    assert end.values["counts"]["step_results"] == 3 and end.values["counts"]["events"] == 4


def test_amr_fault_leg_fails():
    rows = feed(Deriver(new_id=lambda: RUN), [("clock", 1.), (1, "/amr_1/state", "docked"), (5, "/amr_1/state", "fault")])
    st = only(rows, "step_results")
    assert (st.key[4], st.values["result"], st.values["fail_code"]) == ("docked_to_fault", "fail", "fault")
    assert [r for r in rows if r.table == "runs"][-1].values["result"] == "fault"


def test_reject_and_orphan_state_become_events():
    rows = feed(Deriver(new_id=lambda: RUN), [("clock", 1.), (1, "/mount_robot/left/state", "FL:release:fail:order"),
                                             (2, "/amr_1/state", "docked"),
                                             (3, "/wheel_cell/events", '{"code": "seated", "corner": "FL"}')])
    ev = [r for r in rows if r.table == "events"]
    assert [r.values["code"] for r in ev] == ["orphan_state", "docked", "seated"]
    assert [r.key[1] for r in ev] == [1, 2, 3]


def test_garbage_text_does_not_raise():
    rows = feed(Deriver(new_id=lambda: RUN), [("clock", 1.), (1, "/mount_robot/left/state", ""),
                                             (2, "/mount_robot/left/cmd", ":::"),
                                             (3, "/rail/left/state", "P9:fly:done"),
                                             (4, "/wheel_cell/events", "{broken")])
    assert {r.values["code"] for r in rows if r.table == "events"} >= {"bad_message"}


def test_close_aborts_open_run():
    d = Deriver(new_id=lambda: RUN)
    feed(d, [("clock", 1.), (1, "/mount_robot/left/cmd", "FL:pick")])
    end = only(d.close(2.), "runs")
    assert end.values["result"] == "aborted" and d.close(3.) == []


def test_topics_cover_all_slots():
    t = Deriver().topics()
    assert "/mount_robot/left/cmd" in t and "/rail/right/state" in t and "/amr_1/state" in t and len(t) == 26
    assert "/amr_3/work_station" in t and "/amr_2/safety" in t and "/amr/state" not in t    # AMR 3대 × (state·work_station·safety)


def test_any_amr_number_drives_the_run():
    """AMR 2가 낸 state·work_station도 AMR 1과 같이 실행을 만들고 끝낸다(2026-12-02 /amr_<k>/)."""
    rows = feed(Deriver(new_id=lambda: RUN), [("clock", .5), (.5, "/amr_2/work_station", '{"order": "ORD-9", "station": "B"}'),
                                             (.6, "/amr_2/state", "docked"), ("clock", 9.), (9, "/amr_2/state", "charging")])
    runs = [r for r in rows if r.table == "runs"]
    assert runs[-1].values["order_id"] == "ORD-9" and runs[-1].values["result"] == "ok"


def test_table_keys_match_schema():
    sql = (Path(__file__).parents[1] / "schema.sql").read_text()
    for table, cols in TABLE_KEYS.items():
        assert f"PRIMARY KEY ({', '.join(cols)})" in sql or (table == "runs" and "run_id UUID PRIMARY KEY" in sql)


def test_messages_before_first_clock_rebased_to_sim():
    """collector가 켜진 뒤 한참 지나 /clock보다 먼저 온 메시지: 시작 시각을 sim 기준으로 옮긴다(total_s 음수 방지)."""
    d = Deriver(new_id=lambda: RUN)
    d.on_message("/amr_1/state", "idle", 1000.)          # wall 기준 첫 메시지(collector는 이미 오래 떠 있었다)
    rows = []
    rows += d.on_message("/amr_1/state", "picked", 1880.)
    rows += d.on_message("/mount_robot/left/cmd", "FL:pick", 1880.5)
    rows += d.on_clock(1., 1881.)                       # 첫 /clock: sim 1 s = wall 1881
    rows += d.on_message("/mount_robot/left/state", "FL:pick:done", 1890.)
    d._sim = 60.
    rows += d.on_message("/amr_1/state", "charging", 1940.)
    step = [r for r in rows if r.table == "step_results" and r.values["actor"] == "mount_left"][0]
    assert step.values["start_s"] == 0.5 and step.values["duration_s"] == 0.5
    end = [r for r in rows if r.table == "runs"][-1]
    assert end.values["total_s"] >= 0


def test_safety_and_hold_become_events_without_starting_run():
    d = Deriver(new_id=lambda: RUN)
    assert feed(d, [(1, "/amr_1/safety", '{"state": "clear"}')]) == []     # 실행 밖 상태 변화: 새 실행을 만들지 않는다
    rows = feed(d, [(2, "/amr_1/state", "picked"), (3, "/amr_1/safety", '{"state": "stop", "nearest_m": 0.4}'),
                    (4, "/cell/hold_state", '{"state": "held", "active": []}'), (5, "/amr_1/safety", "garbage")])
    codes = [r.values["code"] for r in rows if r.table == "events"]
    assert codes == ["picked", "safety_stop", "hold_held", "bad_message"]
    assert "/amr_1/safety" in d.topics() and "/cell/hold_state" in d.topics()


def _fb(pos, moving):
    return '{"slot": "fasten_left", "rail": {"pos": "%s", "x": 0.0, "moving": %s}}' % (pos, "true" if moving else "false")


def test_fasten_carriage_move_from_feedback():
    d = Deriver(new_id=lambda: RUN)
    assert feed(d, [("clock", 1.), (1, "/fasten_robot/left/feedback", _fb("F", False))]) == []   # 실행 밖: 새 실행 안 만듦
    rows = feed(d, [(2, "/amr_1/state", "picked"), ("clock", 10.), (10, "/fasten_robot/left/feedback", _fb("F", False)),
                    ("clock", 11.), (11, "/fasten_robot/left/feedback", _fb("F", True)),
                    ("clock", 12.), (12, "/fasten_robot/left/feedback", _fb("F", True)),
                    ("clock", 14.5), (14.5, "/fasten_robot/left/feedback", _fb("R", False)),
                    (15, "/fasten_robot/left/feedback", '{"plant": "loading"}')])
    [s] = [r for r in rows if r.table == "step_results"]
    assert s.values["actor"] == "fasten_rail_left" and s.values["step"] == "R:move" and s.values["wheel"] == "-"
    assert s.values["start_s"] == 11. and s.values["duration_s"] == 3.5 and s.values["result"] == "done"
    assert "/fasten_robot/right/feedback" in d.topics()


def test_cars_in_one_play_numbered_and_complete():
    ids = iter([RUN, RUN2])
    d = Deriver(new_id=lambda: next(ids))
    rows = feed(d, [("clock", .5), (.5, "/amr_1/work_station", '{"order": "ORD-1", "station": "B"}'),
                    (1, "/mount_robot/left/cmd", "FL:pick"), (2, "/mount_robot/left/state", "FL:pick:done"),
                    ("clock", 90.), (90, "/amr_1/state", "charging"),
                    ("clock", 95.), (95, "/amr_1/work_station", '{"order": "ORD-2", "station": "B"}'),
                    (96, "/mount_robot/left/cmd", "FL:pick"), (97, "/mount_robot/left/state", "FL:pick:done"),
                    ("clock", 180.), (180, "/amr_1/state", "charging")])
    runs = [r for r in rows if r.table == "runs"]
    assert [r.values.get("vehicle") for r in runs if "host" in r.values] == [1, 2]
    ends = [r for r in runs if "host" not in r.values]
    assert [e.values["order_id"] for e in ends] == ["ORD-1", "ORD-2"]
    assert [e.values["complete"] for e in ends] == [True, True]
    steps = [r for r in rows if r.table == "step_results"]
    assert [s.values["vehicle"] for s in steps] == [1, 2]
    wheels = [r for r in rows if r.table == "wheel_results"]
    assert [w.values["vehicle"] for w in wheels] == [1, 2]


def test_rewind_resets_car_number():
    ids = iter([RUN, RUN2])
    d = Deriver(new_id=lambda: next(ids))
    rows = feed(d, [("clock", 5.), (5, "/amr_1/state", "charging"), ("clock", .2), (.3, "/amr_1/state", "picked")])
    starts = [r for r in rows if r.table == "runs" and "host" in r.values]
    assert [r.values["vehicle"] for r in starts] == [1, 1]
