"""recorder: 장착·체결 단계마다 앞뒤 여유를 붙여 구간을 자른다. ROS·DB·MinIO 없이 돈다(MCAP 쓰기만 rosbag2_py)."""
import pytest

from services.collectors.derive import Deriver
from services.collectors.recorder import Quota, Recorder, arm_slots, mc_host, parse_du, recording_values, topic_types

RUN = "11111111-1111-4111-8111-111111111111"
REC = "33333333-3333-4333-8333-333333333333"
CMD, STATE, JOINTS = "/mount_robot/left/cmd", "/mount_robot/left/state", "/mount_robot/left/joint_states"


def step_rows(seq):
    d = Deriver(new_id=lambda: RUN)
    out = []
    for wall, topic, text in seq:
        out += d.on_clock(wall, wall) + d.on_message(topic, text, wall)
    return out


def recorder_with_joints(t_end=20.):
    rec = Recorder(pre_s=2., post_s=2., new_id=lambda: REC)
    t = 0.
    while t <= t_end:
        rec.add(JOINTS, b"j", t)
        rec.add("/fasten_robot/left/joint_states", b"other", t)     # 다른 칸: 이 단계 파일에 안 들어감
        t += 0.5
    return rec


def test_arm_slots_only_mount_and_fasten():
    assert set(arm_slots()) == {"mount_left", "mount_right", "fasten_left", "fasten_right"}
    assert arm_slots()["mount_left"][JOINTS] == "sensor_msgs/msg/JointState"
    assert not any(t.startswith("/rail") for t in topic_types())


def test_success_step_waits_post_window_then_cuts_with_margins():
    rec = recorder_with_joints()
    rec.on_rows(step_rows([(5., CMD, "FL:pick"), (9., STATE, "FL:pick:done")]))
    assert rec.due(10.) == []                                 # 끝 9 s + 뒤여유 2 s 전
    [job] = rec.due(11.)
    assert (job.reason, job.wheel, job.step, job.attempt, job.run_id) == ("success", "FL", "pick", 1, RUN)
    assert job.object_key == "success/%s/FL/pick/1.mcap" % RUN
    assert (job.start_s, job.end_s) == (3., 11.)
    assert [m.t for m in job.msgs] == [3. + 0.5 * i for i in range(17)]
    assert {m.topic for m in job.msgs} == {JOINTS}
    assert rec.due(12.) == []                                 # 한 번만


def test_fail_step_goes_to_fail_prefix_and_attempt_counts():
    rec = recorder_with_joints()
    rec.on_rows(step_rows([(1., CMD, "FL:insert"), (2., STATE, "FL:insert:fail:tilt"),
                           (3., CMD, "FL:insert"), (4., STATE, "FL:insert:done")]))
    jobs = rec.due(10.)
    assert [j.object_key for j in jobs] == ["fail/%s/FL/insert/1.mcap" % RUN, "success/%s/FL/insert/2.mcap" % RUN]


def test_rail_and_amr_steps_are_not_recorded():
    rec = recorder_with_joints()
    rec.on_rows(step_rows([(1., "/rail/left/cmd", "P+:move"), (3., "/rail/left/state", "P+:move:done")]))
    assert rec.due(20.) == []


def test_buffer_keeps_data_of_pending_step_but_drops_old():
    rec = recorder_with_joints(t_end=100.)
    rec.due(100., oldest_pending=50.)                       # 50 s에 시작해 아직 답이 없는 단계
    assert rec.buf[0].t == 48.
    rec.due(100.)
    assert rec.buf[0].t == 98.


def test_buffer_capped_by_max_s_even_if_step_never_answers():
    rec = Recorder(pre_s=2., post_s=2., max_s=10.)
    for i in range(101):
        rec.add(JOINTS, b"j", float(i))
    rec.due(100., oldest_pending=0.)
    assert rec.buf[0].t == 90.


def test_flush_writes_waiting_now_and_clears():
    rec = recorder_with_joints()
    rec.on_rows(step_rows([(5., CMD, "FL:pick"), (9., STATE, "FL:pick:done")]))
    [job] = rec.flush()
    assert job.msgs and job.msgs[-1].t == 11.
    assert not rec.buf and not rec.waiting


def test_mc_host_escapes_secret():
    assert mc_host("http://10.10.0.4:9000", "cell_recorder", "a/b@c") == \
        "http://cell_recorder:a%2Fb%40c@10.10.0.4:9000"


def test_parse_du_takes_last_size():
    out = '{"status":"success","prefix":"cn7-cell-bags/fail","size":10}\n' \
          '{"status":"success","prefix":"cn7-cell-bags","size":1234,"objects":3}\n'
    assert parse_du(out) == 1234
    with pytest.raises(ValueError):
        parse_du("error")


def test_quota_stops_at_limit_and_resumes_after_expiry():
    sizes, now = [90, 90, 40], [0.]
    q = Quota(100, lambda: sizes.pop(0), check_s=60., clock=lambda: now[0])
    assert not q.full()                       # 90 < 100
    q.add(15)                                 # 올린 크기를 더해 다음 측정 전에도 멈춤
    assert q.full()
    now[0] = 60.
    assert not q.full()                       # 다시 잼: 90
    now[0] = 120.
    assert not q.full() and q.used == 40      # 보관 기간 만료로 줄어듦


def test_quota_unknown_usage_does_not_block():
    def fail():
        raise RuntimeError("MinIO 꺼짐")
    assert not Quota(100, fail).full()


def test_write_mcap_and_recording_values(tmp_path):
    rosbag2_py = pytest.importorskip("rosbag2_py")
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import JointState
    from services.collectors.recorder import sha256, write_mcap

    rec = Recorder(pre_s=1., post_s=1., new_id=lambda: REC)
    data = serialize_message(JointState(name=["j1"], position=[0.5]))
    for i in range(5):
        rec.add(JOINTS, data, float(i))
    rec.on_rows(step_rows([(1., CMD, "FL:pick"), (3., STATE, "FL:pick:done")]))
    [job] = rec.due(10.)
    path = write_mcap(job, tmp_path)
    assert path.suffix == ".mcap" and path.stat().st_size > 0

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path.parent), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    got = []
    while reader.has_next():
        topic, _, t = reader.read_next()
        got.append((topic, t))
    assert got == [(JOINTS, int(i * 1e9)) for i in range(5)]

    v = recording_values(job, "cn7-cell-bags", path, sha256(path))
    assert v["object_key"] == "success/%s/FL/pick/1.mcap" % RUN and v["reason"] == "success"
    assert v["size_bytes"] == path.stat().st_size and len(v["sha256"]) == 64
