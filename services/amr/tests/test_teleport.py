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
