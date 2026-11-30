"""derive: 레일 셀 토픽(로봇 cmd·state, AMR 상태, /clock) → 표 줄. ROS·DB 없이 돈다."""
from pathlib import Path

from collectors.derive import TABLE_KEYS, Deriver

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
    rows = feed(Deriver(new_id=lambda: RUN), seq + [(9, "/amr/state", "charging")])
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
                                             (81, "/amr/state", "charging")])
    end = [r for r in rows if r.table == "runs"][-1]
    assert end.values["result"] == "ok" and end.values["complete"] is False


def test_amr_legs_become_steps():
    rows = feed(Deriver(new_id=lambda: RUN), [("clock", .1), (.1, "/amr/state", "docked"), ("clock", 117.5),
                                             (117.5, "/amr/state", "undocked"), ("clock", 170.7),
                                             (170.7, "/amr/state", "placed"), ("clock", 187.8),
                                             (187.8, "/amr/state", "charging")])
    legs = [(r.key[4], round(r.values["duration_s"], 1)) for r in rows if r.table == "step_results"]
    assert legs == [("cell_work", 117.4), ("outbound", 53.2), ("return", 17.1)]
    assert all(r.key[2:4] == ("amr", "-") for r in rows if r.table == "step_results")
    end = [r for r in rows if r.table == "runs"][-1]
    assert end.values["counts"]["step_results"] == 3 and end.values["counts"]["events"] == 4


def test_amr_fault_leg_fails():
    rows = feed(Deriver(new_id=lambda: RUN), [("clock", 1.), (1, "/amr/state", "docked"), (5, "/amr/state", "fault")])
    st = only(rows, "step_results")
    assert (st.key[4], st.values["result"], st.values["fail_code"]) == ("docked_to_fault", "fail", "fault")
    assert [r for r in rows if r.table == "runs"][-1].values["result"] == "fault"


def test_reject_and_orphan_state_become_events():
    rows = feed(Deriver(new_id=lambda: RUN), [("clock", 1.), (1, "/mount_robot/left/state", "FL:release:fail:order"),
                                             (2, "/amr/state", "docked"),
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
    assert "/mount_robot/left/cmd" in t and "/rail/right/state" in t and "/amr/state" in t and len(t) == 16


def test_table_keys_match_schema():
    sql = (Path(__file__).parents[1] / "schema.sql").read_text()
    for table, cols in TABLE_KEYS.items():
        assert f"PRIMARY KEY ({', '.join(cols)})" in sql or (table == "runs" and "run_id UUID PRIMARY KEY" in sql)
