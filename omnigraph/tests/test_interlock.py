"""레일 셀 인터록(cell_runtime/interlock.py) 시험 — Isaac 없이 돈다.

    python3 -m pytest omnigraph/tests/test_interlock.py -q
"""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from cell_runtime import interlock as I  # noqa: E402

# build_cell_graph.rail_config()와 같은 값: 장착 베이스 P+ 2.39 / P0 -0.33, 체결 베이스 F 4.99 / R 2.27
CFG = {"p0_x": -0.33, "fasten_p0_x": 2.27, "positions": {"P0": 0., "P+": 2.72, "P-": -2.72},
       "fasten_positions": {"F": 2.72, "R": 0.}, "min_gap": 2.5}
CLEAR, NEAR = (lambda: 2.0), (lambda: 0.5)      # 팔 |y|: 차 통과 영역 밖 / 안


def never():
    raise AssertionError("필요 없는 팔 위치 조회")


# ---- 위치 ----
@pytest.mark.parametrize("wheel,need", [("FL", "P+"), ("FR", "P+"), ("RL", "P0"), ("RR", "P0")])
def test_mount_need(wheel, need):
    assert I.mount_need(wheel) == need


@pytest.mark.parametrize("wheel,step,need", [("FL", "tighten", "F"), ("RL", "tighten", "R"),
                                             ("FL", "reload", "R"), ("RR", "reload", "R")])
def test_fasten_need(wheel, step, need):
    assert I.fasten_need(wheel, step) == need


# ---- 허브 작업 위치 ----
def test_hub_ready_needs_docked_car():
    assert not I.hub_ready("mount", "FL", "align", False, "P+", "F", never)


def test_hub_ready_mount_by_carriage_position():
    assert I.hub_ready("mount", "FL", "align", True, "P+", None, never)
    assert not I.hub_ready("mount", "RL", "align", True, "P+", None, never)
    assert not I.hub_ready("mount", "FL", "align", True, None, None, never)     # 캐리지 이동 중


def test_hub_ready_fasten_waits_for_mount_release():
    assert not I.hub_ready("fasten", "FL", "tighten", True, "P0", "F", lambda: False)
    assert I.hub_ready("fasten", "FL", "tighten", True, "P0", "F", lambda: True)
    assert not I.hub_ready("fasten", "RL", "tighten", True, "P0", "F", lambda: True)   # 후륜은 R
    assert I.hub_ready("fasten", "FL", "reload", True, "P0", "R", never)       # 재장전은 바퀴와 무관


# ---- 장착 로봇이 바퀴를 놓았는가 ----
def test_wheel_released():
    assert I.wheel_released(True, None, "FL", None, never)                     # 판정 결과 있음
    assert not I.wheel_released(False, "RL", "FL", "release", never)           # 다른 바퀴 작업 중
    assert not I.wheel_released(False, "FL", "FL", "insert", never)            # 아직 허브에
    assert not I.wheel_released(False, "FL", "FL", "release", NEAR)            # 놓았지만 팔이 차 옆
    assert I.wheel_released(False, "FL", "FL", "home", CLEAR)


# ---- 같은 레일 두 베이스 간격 ----
@pytest.mark.parametrize("mount,fasten,ok", [
    ("P+", "F", True),     # 전륜 장착 ‖ 대기: 2.39 / 4.99, 2.60 m
    ("P0", "R", True),     # 후륜 장착 ‖ 재장전: -0.33 / 2.27, 2.60 m
    ("P0", "F", True),     # 5.32 m
    ("P+", "R", False),    # 체결이 장착보다 -x 쪽 → 금지
])
def test_gap_static(mount, fasten, ok):
    assert I.gap_ok(CFG, CFG["positions"][mount], CFG["fasten_positions"][fasten]) is ok


def test_gap_checks_move_targets():
    p_plus, f = CFG["positions"]["P+"], CFG["fasten_positions"]["F"]
    assert I.gap_ok(CFG, p_plus, f)
    assert not I.gap_ok(CFG, p_plus, f, fasten_to="R")                         # 체결이 R로 가려면 장착이 먼저 P0
    assert not I.gap_ok(CFG, p_plus, f, fasten_target="R")                     # 이미 R로 가는 중
    p0 = CFG["positions"]["P0"]
    assert I.gap_ok(CFG, p0, f, fasten_to="R")
    assert not I.gap_ok(CFG, p0, CFG["fasten_positions"]["R"], mount_to="P+")  # 체결이 R에 있으면 장착은 P+ 못 감
    assert not I.gap_ok(CFG, p0, f, mount_target="P+", fasten_to="R")


def test_gap_uses_min_gap():
    assert not I.gap_ok(dict(CFG, min_gap=2.7), CFG["positions"]["P+"], CFG["fasten_positions"]["F"])


# ---- 장착 캐리지 이동 ----
def move(**kw):
    args = dict(fault=None, ready=True, moving=False, busy=False, job=None, last=None, lifted=False, arm_y=never)
    args.update(kw)
    return I.can_move_rail(**args)


def test_rail_move_ok_when_idle():
    assert move() == (True, "")


@pytest.mark.parametrize("kw,why", [
    ({"fault": "x"}, "fault"), ({"ready": False}, "not_ready"), ({"moving": True}, "moving"),
    ({"busy": True, "job": "insert", "last": "align"}, "mount_busy"),
    ({"busy": True, "job": "stage", "last": "pick"}, "mount_busy"),             # 타이어를 아직 안 올림
    ({"last": "insert"}, "mount_at_hub"),
    ({"last": "release", "arm_y": NEAR}, "arm_not_clear"),
    ({"busy": True, "job": "home", "last": "release", "arm_y": NEAR}, "arm_not_clear"),
])
def test_rail_move_blocked(kw, why):
    assert move(**kw) == (False, why)


@pytest.mark.parametrize("kw", [
    {"busy": True, "job": "judge", "last": "release", "arm_y": CLEAR},          # 판정 관찰과 겹침
    {"busy": True, "job": "home", "last": "release", "arm_y": CLEAR},           # 홈 복귀(관절 이동)와 겹침
    {"busy": True, "job": "stage", "last": "pick", "lifted": True},             # 타이어를 든 채 P0로
])
def test_rail_move_overlaps(kw):
    assert move(**kw) == (True, "")


# ---- 출차 ----
DONE = [("DONE", "fasten", "RL"), ("PARK", "fasten", "RR")]


def leave(**kw):
    args = dict(fault=None, docked=True, busy=False, results=lambda: ["mounted"] * 4, fasten=lambda: DONE,
                arm_ys=[CLEAR] * 4)
    args.update(kw)
    return I.can_leave(**args)


def test_leave_ok():
    assert leave() == (True, "")


@pytest.mark.parametrize("kw,why", [
    ({"fault": "x"}, "fault"), ({"docked": False}, "not_docked"), ({"busy": True}, "mount_busy"),
    ({"results": lambda: ["mounted"] * 3 + ["failed"]}, "mount"),
    ({"fasten": lambda: [("DONE", "fasten", "FL"), DONE[1]]}, "fasten"),         # 후륜 체결 전
    ({"fasten": lambda: [("DONE", "reload", "RL"), DONE[1]]}, "fasten"),
    ({"fasten": lambda: [("TIGHTEN", "fasten", "RL"), DONE[1]]}, "fasten"),
    ({"arm_ys": [CLEAR, CLEAR, NEAR, CLEAR]}, "arm_not_clear"),
])
def test_leave_blocked(kw, why):
    assert leave(**kw) == (False, why)


def test_leave_does_not_read_fasten_before_mount_done():
    assert leave(results=lambda: [None] * 4, fasten=never, arm_ys=[never]) == (False, "mount")
