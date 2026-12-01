"""amr_nav.geom 순수 시험 — python3 -m pytest amr_nav/tests -q"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from geom import merge_scans, relative_pose  # noqa: E402


def test_merge_two_lidars_into_base_frame():
    # 앞왼쪽(0.92, 0.32, 45°) 라이다가 자기 정면 1 m에 점 하나, 뒤오른쪽(-0.92, -0.32, -135°)도 정면 1 m
    mounts = [(.92, .32, math.radians(45)), (-.92, -.32, math.radians(-135))]
    scans = [(0., 0., .1, [1.]), (0., 0., .1, [1.])]   # angle_min, angle_max, inc, ranges
    ranges = merge_scans(scans, mounts, n=360, range_max=30.)
    assert len(ranges) == 360
    a1 = math.atan2(.32 + math.sin(math.radians(45)), .92 + math.cos(math.radians(45)))
    i1 = int(round((a1 + math.pi) / (2 * math.pi / 360))) % 360
    r1 = math.hypot(.92 + math.cos(math.radians(45)), .32 + math.sin(math.radians(45)))
    assert abs(ranges[i1] - r1) < 1e-6
    assert sum(1 for r in ranges if math.isfinite(r)) == 2     # 나머지는 inf(측정 없음)


def test_relative_pose_in_robot_frame():
    # 로봇 (1, 2, 90°)에서 본 도크 (1, 3, 90°) = 앞 1 m, 0°
    x, y, yaw = relative_pose((1., 2., math.pi / 2), (1., 3., math.pi / 2))
    assert abs(x - 1.) < 1e-9 and abs(y) < 1e-9 and abs(yaw) < 1e-9
