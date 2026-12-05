"""teleport.pose_close — AMCL이 순간이동 자세를 잡았는지 판정."""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from teleport import pose_close  # noqa: E402


def test_pose_close():
    assert pose_close((1., 2., 0.), (1.04, 2., math.radians(.9)))
    assert not pose_close((1., 2., 0.), (1.06, 2., 0.))
    assert not pose_close((1., 2., 0.), (1., 2., math.radians(1.5)))
    assert pose_close((0., 0., math.pi), (0., 0., -math.pi + math.radians(.5)))


def test_teleport_waits_for_odom_before_initialpose():
    """AMCL 초기 위치는 Isaac odom이 새 자리를 보인 뒤에만 보낸다(먼저 보내면 AMCL이 옛 odom으로 map→odom을 잡는다,
    2026-12-05 spike12: 0.8 m 어긋남)."""
    from teleport import next_action
    goal = (-7.5, 9.69, -math.pi / 2)
    bay = (-10.6, -11.69, math.pi)
    assert next_action(None, None, goal) == "teleport"          # Isaac odom 아직 없음
    assert next_action(bay, bay, goal) == "teleport"            # Isaac이 아직 옛 자리
    assert next_action(goal, bay, goal) == "initialpose"        # Isaac은 옮겼고 AMCL은 아직
    assert next_action(goal, None, goal) == "initialpose"
    assert next_action(goal, goal, goal) == "done"
