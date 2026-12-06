"""Isaac 없이 도는 cell_runtime 순수 로직 시험.

Isaac PC에서: python3 -m pytest <복제본>/isaac/tests -q  (로컬 PC에서는 돌리지 않는다)
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from common.cell.plan import clamp, make_plan, wrap  # noqa: E402
from cell_runtime.robots import FakeRobot, parse_cmd  # noqa: E402

ROUTE = {
    "gate_x": -7.5, "bay_y": 9.69, "slot_x": [-3.12], "stops": {"B": 2.008},
    "exit_x": 11.1, "return_x": 13.1, "yaw": {"in": -math.pi / 2, "out": math.pi / 2},
    "charge": (-10.6, -9.49),
}


def test_plan_order():
    plan = make_plan(ROUTE)
    assert len(plan) == 20
    assert [s["wait"] for s in plan if "wait" in s] == ["B"]
    reports = [s["report"] for s in plan if "report" in s]
    assert reports == ["picked", "docked", "undocked", "placed", "charging"]
    assert plan[-1]["target"] == (-10.6, -9.49, math.pi)     # 끝: 충전 칸, -x를 보고


ROUTE3 = {**ROUTE, "slot_x": [-3.12, 0., 3.12],
          "charges": [(-10.6, -11.69), (-10.6, -9.49), (-10.6, -7.29)], "charge_lane_x": -6.65}


def _target(plan, name):
    return next(s["target"] for s in plan if s["name"] == name)


def test_plan_slot1_unchanged():
    assert make_plan(ROUTE) == make_plan(ROUTE, 1)


def test_plan_slot_targets():
    for k in (2, 3):
        plan = make_plan(ROUTE3, k)
        x = ROUTE3["slot_x"][k - 1]
        assert _target(plan, "차 집기")[0] == x
        drop = _target(plan, "차 내려놓기")
        assert drop[0] == x and drop[1] == -ROUTE3["bay_y"]
        cx, cy = ROUTE3["charges"][k - 1]
        assert _target(plan, "충전 칸 주차") == (cx, cy, math.pi)
        assert _target(plan, "충전 칸 줄 맞춤")[1] == cy


def test_start_poses_order_mode():
    from common.cell.plan import agv_starts
    start = (-7.5, 9.69, -math.pi / 2)
    assert agv_starts(1, start, ROUTE3["charges"]) == [start]
    assert agv_starts(3, start, ROUTE3["charges"]) == [(-10.6, -11.69, math.pi), (-10.6, -9.49, math.pi),
                                                       (-10.6, -7.29, math.pi)]


def test_charge_turn_clears_parked_agvs():
    """AGV 3대: 돌아오는 AGV가 충전 칸 앞에서 돌 때(행거 포함 반경) 옆 칸에 선 AGV(행거 끝)에 닿지 않는다."""
    half, turn_r = 1.80, math.hypot(1.80, .44)          # 행거 반 길이, 제자리 회전 반경
    bay_x = max(x for x, _ in ROUTE3["charges"])
    for k in (1, 2, 3):
        plan = make_plan(ROUTE3, k)
        names = [s["name"] for s in plan]
        turn = _target(plan, "충전 칸 회전")
        assert turn[0] - turn_r > bay_x + half
        line = _target(plan, "충전 칸 줄 맞춤")
        assert line[0] - half > bay_x + half             # 줄 맞춤(y 이동) 중에도 옆 칸 AGV와 겹치지 않음
        assert names.index("충전 칸 회전") < names.index("충전 칸 줄 맞춤") < names.index("충전 칸 주차")


def test_plan_bad_slot():
    import pytest
    for k in (0, 4):
        with pytest.raises(ValueError):
            make_plan(ROUTE3, k)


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


def test_lane_following():
    """고정 레인 추종: 연속한 두 목표 사이에 x와 y가 동시에 바뀌지 않는다(대각선 이동 없음)."""
    prev = (ROUTE["gate_x"], ROUTE["bay_y"])
    for s in make_plan(ROUTE):
        x, y, _ = s["target"]
        assert abs(x - prev[0]) < 1e-9 or abs(y - prev[1]) < 1e-9, (s["name"], prev, (x, y))
        prev = (x, y)


def test_plan_reports():
    plan = make_plan(ROUTE)
    assert [s["report"] for s in plan if "report" in s] == ["picked", "docked", "undocked", "placed", "charging"]


def test_contract_names():
    """그래프 칸·시퀀서·로봇 칸이 같은 계약(common/contract.py)을 쓴다."""
    from common import contract as C
    from cell_runtime import robots                  # mount.py·rail.py는 carb(Isaac)를 import해 여기서 못 읽는다
    slots = C.robot_slots()
    assert sorted(slots) == ["fasten_left", "fasten_right", "mount_left", "mount_right", "rail_left", "rail_right"]
    assert slots["mount_left"] == ("mount_robot/left/cmd", "mount_robot/left/state")
    assert slots["rail_right"] == ("rail/right/cmd", "rail/right/state")
    assert set(C.MOUNT_AT_HUB) <= set(C.MOUNT_STEPS) and C.RAIL_POSITIONS == ("P+", "P0")
    assert robots.parse_cmd("RL:judge") == ("RL", "judge") and robots.parse_cmd("XX:judge") is None
    assert {w for ws in C.SIDE_WHEELS.values() for w in ws} == set(C.WHEELS)


# ---- 안전 라이다 판정 (cell_runtime/amr_sim/safety.py) ----
from cell_runtime.amr_sim import safety as S  # noqa: E402

BODY = (-1.8, 1.8, -.44, .44)


def test_stop_length_by_speed():
    assert abs(S.stop_length(1., .25) - (.1 + 2. + .3)) < 1e-9
    assert S.stop_length(.3, .25) < S.stop_length(.56, .25) < S.stop_length(1., .25)


def test_judge_front_zones():
    stop = S.stop_length(1., .25)                       # 2.4 m (외형 앞부터)
    ahead = lambda d: [(1.8 + d, 0.)]                   # noqa: E731
    assert S.judge(ahead(stop - .1), BODY, (1., 0.), .25, "full")[0] == "stop"
    assert S.judge(ahead(stop + .5), BODY, (1., 0.), .25, "full")[0] == "slow"
    assert S.judge(ahead(stop + S.WARN_EXTRA + .2), BODY, (1., 0.), .25, "full")[0] == "clear"
    raw, near = S.judge(ahead(1.), BODY, (1., 0.), .25, "full")
    assert raw == "stop" and abs(near - 1.) < 1e-9
    assert S.judge(ahead(stop + .5), BODY, (1., 0.), .25, "near")[0] == "clear"     # near: 경고 구역 없음
    assert S.judge(ahead(1.), BODY, (1., 0.), .25, "idle")[0] == "clear"


def test_judge_direction_and_width():
    """구역은 차체 방향이 아니라 가려는 속도 방향이다(옆으로 가는 게걸음). 뒤·옆 바깥 점은 안 본다."""
    assert S.judge([(0., .44 + .5)], BODY, (0., .56), .25, "full")[0] == "stop"      # 왼쪽으로 가는데 왼쪽에 사람
    assert S.judge([(0., .44 + .5)], BODY, (1., 0.), .25, "full")[0] == "clear"      # 앞으로 가면 옆은 구역 밖
    assert S.judge([(-1.8 - .5, 0.)], BODY, (1., 0.), .25, "full")[0] == "clear"     # 뒤
    edge = .44 + S.SIDE_MARGIN
    assert S.judge([(2.5, edge - .02)], BODY, (1., 0.), .25, "full")[0] == "stop"
    assert S.judge([(2.5, edge + .05)], BODY, (1., 0.), .25, "full")[0] == "clear"
    d = math.sqrt(.5)
    assert S.judge([(2.6, 2.6)], BODY, (d, d), .25, "full")[0] == "stop"             # 대각선으로 가면 대각선 앞


def test_self_points_and_ring():
    car = S.transform_rect((-2.3, 2.3, -.9, .9), 0., 0., 0.)
    rect = S.rect_union(BODY, car)
    assert rect == (-2.3, 2.3, -.9, .9)
    assert S.judge([(2.0, .5), (0., 0.)], rect, (1., 0.), .25, "full") == ("clear", None)   # 실은 차·자기 몸
    assert S.judge([(2.0, .5)], BODY, (1., 0.), .25, "full")[0] == "stop"                # 차가 없으면 사람
    assert S.judge([(1.8 + .15, 0.)], BODY, (0., 0.), .25, "full")[0] == "stop"           # 제자리(회전·리프트): 고리
    assert S.judge([(1.8 + .5, 0.)], BODY, (0., 0.), .25, "full")[0] == "clear"
    r = S.transform_rect((-1., 1., -.5, .5), 1., 0., math.pi / 2)
    assert all(abs(a - b) < 1e-9 for a, b in zip(r, (.5, 1.5, -1., 1.)))


def test_monitor_stop_and_restart_after_clear():
    m = S.SafetyMonitor()
    assert m.observe("stop", .5) and m.state == "stop"
    t = 0.
    while m.scale > 0. and t < 10.:
        m.ramp(.01, 1., .25)
        t += .01
    assert abs(t - 4.) < .05                             # 1 m/s에서 0.25 m/s²: 4 s에 선다
    for _ in range(12):                                  # 0.96 s
        m.observe("clear", None)
    assert m.state == "stop"                             # 1 s가 안 됐다
    m.observe("slow", 1.)                                # 경고 구역에 점이 있으면 처음부터 다시 센다
    for _ in range(12):
        m.observe("clear", None)
    assert m.state == "stop"
    assert m.observe("clear", None) and m.state == "clear"   # 13번째(1.04 s)
    m.ramp(1., 1., .25)
    assert abs(m.scale - .25) < 1e-9                     # 다시 가속도 accel로
    assert m.stopped_s > 0.


def test_monitor_slow_and_hold():
    m = S.SafetyMonitor()
    m.observe("slow", 2.)
    for _ in range(400):
        m.ramp(.01, 1., .25)
    assert abs(m.scale - S.SLOW_SCALE) < 1e-9
    m.observe("clear", None)
    for _ in range(400):
        m.ramp(.01, 1., .25, hold=True)                  # 외부 정지: 상태와 상관없이 선다
    assert m.scale == 0.
    assert m.idle() and m.state == "clear"               # 판정 쉼(idle)이면 상태를 비운다


def test_monitor_scan_period():
    m = S.SafetyMonitor()
    hits = sum(m.due(1. / 240) for _ in range(240))
    assert 12 <= hits <= 13                              # 12.5 Hz


def test_plan_fields():
    plan = make_plan(ROUTE)
    fields = {s["name"]: s["field"] for s in plan}
    assert set(fields.values()) <= set(S.FIELDS)
    assert fields["B 작업 대기"] == "idle" and [n for n, f in fields.items() if f == "idle"] == ["B 작업 대기"]
    assert fields["게이트"] == fields["출고 통로"] == "full" and fields["전방 출차"] == "cell"
    assert fields["입고 칸 진입"] == fields["B 정차"] == "near"


def test_fail_safe_stops_on_sensor_fault():
    assert S.fail_safe("clear", True) == "clear"
    assert S.fail_safe("slow", True) == "slow"
    for raw in ("clear", "slow", "stop"):
        assert S.fail_safe(raw, False) == "stop"           # 못 본 것을 '사람 없음'으로 보지 않는다


def test_drop_inside_world_ignores_docked_twin():
    # AMR at x=-3.4 facing +x; twin box at World x 1.2..4.9: a point 4.7 m ahead (World 1.3) is dropped, 2 m ahead kept
    pts = [(4.7, 0.0), (2.0, 0.0)]
    kept = S.drop_inside_world(pts, (-3.4, 0.0, 0.0), [(1.2, 4.9, -.5, .5)])
    assert kept == [(2.0, 0.0)]
    assert S.drop_inside_world(pts, (0., 0., 0.), []) == pts


def test_cell_field_narrow_side_margin():
    rect = (-2.355, 2.355, -.984, .984)
    robot = [(4.3, 1.13)]                              # 레일 로봇 팔: 차 옆 0.146 m, 앞 1.9 m
    assert S.judge(robot, rect, (1., 0.), .25, "full")[0] == "stop"
    assert S.judge(robot, rect, (1., 0.), .25, "cell")[0] == "clear"
    assert S.judge([(4.3, 0.)], rect, (1., 0.), .25, "cell")[0] == "stop"


def test_exit_post_dropped_but_contact_stops():
    # 출구 기둥(x 6.62~6.68, y 1.13~1.19): 차가 7.5 cm 어긋나도 라이다 판정에서는 빼고, 닿기 직전에만 멈춘다
    rect = (-2.355, 2.355, -.984 + .075, .984 + .075)
    post = [(6.6175, 6.6825, 1.1275, 1.1925)]
    pose = (4.05, 0., 0.)
    pts = [(6.62 - 4.05, 1.1275)]                    # 기둥 앞 안쪽 모서리 점(AMR 기준)
    assert S.judge(pts, rect, (.3, 0.), .25, "cell")[0] == "stop"           # 빼지 않으면 멈춤(이번 사고)
    kept = S.drop_inside_world(pts, pose, post)
    assert kept == [] and S.judge(kept, rect, (.3, 0.), .25, "cell")[0] == "clear"
    assert not S.footprint_hits(rect, pose, post)                         # 옆 틈 0.068 m: 지나감
    wide = (-2.355, 2.355, -.984 + .13, .984 + .13)                       # 13 cm 어긋남: 기둥에 닿음
    assert S.footprint_hits(wide, (4.30, 0., 0.), post)


def test_cell_field_ignores_small_lateral_command():
    # 2026-12-02 11:50: 차 어긋남 0.2 mm, Nav2 판정 속도 (0.675, 0.010)에서 1.19 m 앞 출구 기둥(차 옆 0.14 m)을 보고 정지
    rect = (-2.355, 2.355, -.984, .984)
    post = [(1.18 + 2.355, 1.1275)]
    assert S.judge(post, rect, (.675, .010), .25, "cell")[0] == "clear"
    assert S.judge(post, rect, (.05, .002), .25, "cell")[0] == "clear"       # 기어가는 보정 속도
    assert S.judge([(1.18 + 2.355, 0.)], rect, (.675, .010), .25, "cell")[0] == "stop"   # 앞의 사람은 그대로
    assert S.judge(post, rect, (.675, .010), .25, "full")[0] == "stop"       # 셀 밖은 그대로


def test_brake_speed_caps_zone_near_target():
    rect = (-2.355, 2.355, -.984, .984)
    wall = [(4.7, 0.)]                                 # 차 앞 2.35 m(끝벽), 목표까지 1.5 m 남음
    assert S.judge(wall, rect, (1., 0.), .25, "full")[0] == "stop"
    v = S.brake_speed((1., 0.), 1.5, .25)
    assert v[0] < 1. and S.judge(wall, rect, v, .25, "full")[0] != "stop"
    assert S.brake_speed((1., 0.), 10., .25) == (1., 0.)


SPEED = {"x": 1.0, "y": .56, "yaw": .20, "accel": .25}


def test_drive_body_frame_and_limits():
    from cell_runtime.amr_sim.drive import CmdDrive
    d = CmdDrive(SPEED)
    pose = [0., 0., math.pi / 2]
    d.command(5.0, 0., 0.)                      # 한계 넘는 앞 방향 명령
    for _ in range(1000):                       # 10 s, 명령은 매 0.1 s 다시 온다
        if _ % 10 == 0:
            d.command(5.0, 0., 0.)
        d.step(pose, .01, 1.)
    assert abs(pose[0]) < 1e-6                  # 차체 앞 = 월드 +y
    assert 7.5 < pose[1] < 8.5                  # 가속 0.25로 4 s(2 m) 올라간 뒤 1.0 m/s로 6 s


def test_drive_timeout_stops():
    from cell_runtime.amr_sim.drive import CmdDrive
    d = CmdDrive(SPEED)
    pose = [0., 0., 0.]
    d.command(.5, 0., 0.)
    for _ in range(400):
        v = d.step(pose, .01, 1.)
    assert v == (0., 0., 0.) and pose[0] < 1.0  # 0.5 s 뒤 감속해 섬


def test_drive_scale_zero_holds():
    from cell_runtime.amr_sim.drive import CmdDrive
    d = CmdDrive(SPEED)
    pose = [0., 0., 0.]
    for _ in range(100):
        d.command(.5, .2, .1)
        d.step(pose, .01, 0.)
    assert pose == [0., 0., 0.]


def test_near_axis_and_creep():
    """near: 진행 방향을 몸체 주축으로, 정밀 도킹 속도는 제자리 고리(2026-12-02 출고 칸 펜스 정지)."""
    from cell_runtime.amr_sim import safety as S
    fence = [(1.8 + .27, y) for y in (.6, 1.0, 1.4, 1.8, 2.2)]           # 차 앞 0.27 m, 진행 방향(+y)과 나란한 펜스
    assert S.judge(fence, BODY, (.036, .3), .25, "near")[0] == "clear"    # 7° 기울어도 축 방향으로
    assert S.judge(fence, BODY, (.036, .3), .25, "full")[0] == "stop"     # full은 그대로 속도 방향
    assert S.judge(fence, BODY, (.002, .002), .25, "near")[0] == "clear"  # 정밀 도킹: 고리 0.2 m 밖
    assert S.judge([(1.8 + .15, 0.)], BODY, (.002, .002), .25, "near")[0] == "stop"
    assert S.judge([(0., .44 + .3)], BODY, (.036, .3), .25, "near")[0] == "stop"   # 앞 사람은 그대로 정지


def test_full_creep_axis_at_lane_end():
    """full: 통로 끝 기어가기(옆 보정)에서 보호 구역이 비스듬해져 끝벽에 걸리지 않게 몸체 주축으로(2026-12-02 gui_102b).

    동쪽 복귀 통로 목표 x 13.10 앞 35 mm(13.065, y -0.015)에서 판정 속도 (0.034, 0.015): 24° 기운 구역이 차 앞 대각선의
    끝벽(x 16.48)을 잡아 정지, 같은 명령이 이어져 47 s 뒤 미션 시간 제한으로 fault."""
    from cell_runtime.amr_sim import safety as S
    rect = (-2.355, 2.355, -.984, .984)
    x0, y0 = 13.065, -.015
    wall = [(16.48 - x0, y - y0) for y in (-1.2, -1.0, -.8, -.7, -.5, .5, .7, .9)]
    pillar = [(16.34 - x0, .05 - y0)]                                   # 끝 기둥: 차 앞 0.92 m(로그 0.91)
    assert S.judge(wall + pillar, rect, (.034, .015), .25, "full")[0] == "slow"
    assert S.judge(wall + pillar, rect, (.3, 0.), .25, "full")[0] == "slow"          # 곧게 오면 원래도 slow
    assert S.judge([(2.355 + .2, 0.)], rect, (.034, .015), .25, "full")[0] == "stop"  # 바로 앞 물체는 그대로 정지
    assert S.judge(wall, rect, (.6, .3), .25, "full")[0] in ("stop", "slow")          # 빠를 때는 속도 방향 그대로


def test_map_structures_ignored_but_people_and_contact_kept():
    """맵 고정 구조물은 라이다가 봐도 멈추지 않고, 지도에 없는 것(사람)과 구조물에 닿기 직전은 그대로 정지(2026-12-02)."""
    from cell_runtime.amr_sim import safety as S
    assert S.map_rect((16.34, -.04, 0.), (16.5, .14, 4.9)) == (16.34, 16.5, -.04, .14, True)    # 끝 기둥
    assert S.map_rect((0., 0., 0.), (20., 10., .02)) is None                                  # 바닥: 스캔면 아래
    assert S.map_rect((0., 0., .1), (5., 5., .8)) is None                                     # 넓은 판(사람이 묻힘)
    assert S.map_rect((0., 0., 2.5), (1., .1, 3.)) is None                                    # 스캔면 위(브리지)
    assert S.map_rect((0., 0., 0.), (.4, .4, .3))[4] is False                                 # 낮은 설비: 접촉 정지 제외
    rect = (-2.355, 2.355, -.984, .984)
    pose = (13.065, -.015, 0.)
    walls = [(16.34, 16.5, -.04, .14), (16.48, 16.6, -6.28, .04), (16.48, 16.6, .06, 6.38)]
    seen = [(16.34 - 13.065, .05), (16.48 - 13.065, -.7), (16.48 - 13.065, .9)]
    rects = S.near_rects([w + (True,) for w in walls], pose)
    kept = S.drop_inside_world(seen, pose, [r[:4] for r in rects])
    assert kept == [] and S.judge(kept, rect, (.6, .3), .25, "full")[0] == "clear"
    person = (15.345 + .25 - 13.065, 0.)                                                       # 차 앞 0.25 m 사람
    kept = S.drop_inside_world(seen + [person], pose, [r[:4] for r in rects])
    assert kept == [person] and S.judge(kept, rect, (.3, 0.), .25, "full")[0] == "stop"
    assert not S.footprint_hits(rect, pose, [r[:4] for r in rects if r[4]])
    assert S.footprint_hits(rect, (16.34 - 2.355 - .01, 0., 0.), [r[:4] for r in rects if r[4]])  # 끝 기둥에 닿기 직전
    assert S.near_rects([(100., 101., 0., 1., True)], pose) == []


def test_gate_wait_only_in_order_mode():
    """게이트 대기(2026-12-05 AGV 3대): gate_wait일 때만, 입고 통로를 돈 그 자리(셀 축 밖)에서 "게이트" 바로 앞."""
    names = [s["name"] for s in make_plan(ROUTE3)]
    assert "게이트 대기" not in names
    plan = make_plan({**ROUTE3, "gate_wait": True})
    names = [s["name"] for s in plan]
    assert names.count("게이트 대기") == 1
    i = names.index("게이트 대기")
    assert names[i - 1] == "입고 통로 회전" and names[i + 1] == "게이트"
    assert plan[i]["wait"] == "gate" and plan[i]["target"] == plan[i - 1]["target"]   # 움직이지 않고 기다린다
