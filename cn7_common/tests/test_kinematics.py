"""cn7_common/kinematics.py LulaArm 순수 시험. Lula 대신 수치 Arm으로 같은 함수 모양의 가짜 풀이기를 쓴다."""
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)

from cn7_common.cell.robot import Arm  # noqa: E402
from cn7_common.kinematics import LulaArm, quat_wxyz  # noqa: E402

ARM = Arm(os.path.join(ROOT, "wheel_fasten_sim", "assets", "rs080n.urdf"))


class FakeSolver:
    """LulaKinematicsSolver와 같은 호출 모양. IK는 warm_start 한 점에서만 푼다(Lula처럼 국소 풀이)."""

    def __init__(self, flip_first=False):
        self.Rb, self.pb = np.eye(3), np.zeros(3)
        self.flip_first = flip_first

    def set_robot_base_pose(self, robot_position, robot_orientation):
        w, x, y, z = robot_orientation
        self.Rb, self.pb = Rotation.from_quat([x, y, z, w]).as_matrix(), np.asarray(robot_position, float)

    def compute_forward_kinematics(self, ee, q):
        p, R, _ = ARM.fk(np.zeros(3), np.asarray(q, float))[-1]
        return self.pb + self.Rb @ p, self.Rb @ R

    def compute_inverse_kinematics(self, ee, p, quat, warm_start, position_tolerance, orientation_tolerance):
        w, x, y, z = quat
        R = Rotation.from_quat([x, y, z, w]).as_matrix()
        q = ARM.solve(np.zeros(3), self.Rb.T @ (np.asarray(p) - self.pb), 1,
                      previous=np.clip(np.asarray(warm_start, float), ARM.lower, ARM.upper),
                      fallback=False, rotation=self.Rb.T @ R)
        if q is None:
            return np.zeros(6), False
        if self.flip_first:                          # Lula가 'ok'라 하지만 손목이 180° 뒤집힌 해
            self.flip_first = False
            q = q.copy()
            q[5] += np.pi
        return q, True


def make(flip_first=False, seed=3):
    return LulaArm(FakeSolver(flip_first), ARM.lower, ARM.upper, np.random.default_rng(seed))


def target(q):
    p, R, _ = ARM.fk(np.zeros(3), q)[-1]
    return R, p


Q0 = np.array([.3, -.4, -1.2, .2, -.9, .5])


def errors(arm, q, R, p):
    Rq, pq = arm.fk(q)
    ang = np.degrees(np.arccos(np.clip((np.trace(R @ Rq.T) - 1) / 2, -1, 1)))
    return float(np.linalg.norm(pq - p)), float(ang)


def test_nearest_reaches_target():
    arm = make()
    R, p = target(Q0)
    q = arm.nearest(R, p, warm=Q0 + .3)
    pos, ang = errors(arm, q, R, p)
    assert pos < 1e-3 and ang < .5


def test_nearest_prefers_warm_branch():
    arm = make()
    R, p = target(Q0)
    q = arm.nearest(R, p, warm=Q0 + .05)
    assert float(np.max(np.abs(q - Q0))) < .5


def test_flipped_solution_rejected():
    arm = make(flip_first=True)
    R, p = target(Q0)
    q = arm.nearest(R, p, warm=Q0 + .05)
    assert arm.rejected >= 1
    pos, ang = errors(arm, q, R, p)
    assert pos < 1e-3 and ang < .5


def test_unreachable_returns_none():
    arm = make()
    R, p = target(Q0)
    assert arm.nearest(R, p + np.array([5., 0., 0.]), warm=Q0) is None


def test_set_base_moves_solution():
    arm = make()
    R, p = target(Q0)
    shift = np.array([1., 0., 0.])
    arm.set_base(np.eye(3), shift)
    q = arm.nearest(R, p + shift, warm=Q0 + .05)       # 베이스와 함께 옮긴 목표 → 같은 관절 해
    assert float(np.max(np.abs(q - Q0))) < .05
    pos, _ = errors(arm, q, R, p + shift)
    assert pos < 1e-3


def test_quat_wxyz_identity_and_z90():
    assert np.allclose(quat_wxyz(np.eye(3)), (1, 0, 0, 0))
    Rz = Rotation.from_euler("z", 90, degrees=True).as_matrix()
    assert np.allclose(quat_wxyz(Rz), (np.cos(np.pi / 4), 0, 0, np.sin(np.pi / 4)))


class FarSolver(FakeSolver):
    """warm_start를 무시하고 같은 끝점의 다른 가지 해(far)를 'ok'로 돌려준다(Lula가 손목 가지를 바꾼 경우)."""

    def __init__(self, far):
        super().__init__()
        self.far = far

    def compute_inverse_kinematics(self, ee, p, quat, warm_start, position_tolerance, orientation_tolerance):
        return self.far.copy(), True


def test_local_stays_on_warm_branch():
    R, p = target(Q0)
    far = ARM.solve(np.zeros(3), p, 1, previous=Q0 + np.array([0, 0, 0, 3., 0, 3.]), fallback=False, rotation=R)
    assert far is not None and float(np.max(np.abs(far - Q0))) > .5      # 정말 다른 가지
    arm = LulaArm(FarSolver(far), ARM.lower, ARM.upper, np.random.default_rng(3))
    warm = Q0 + .02
    q = arm.local(R, p, warm)
    assert float(np.max(np.abs(q - warm))) < .5
    pos, ang = errors(arm, q, R, p)
    assert pos < 1e-3 and ang < .5


def test_local_none_when_no_close_solution():
    R, p = target(Q0)
    arm = make()
    assert arm.local(R, p + np.array([5., 0., 0.]), Q0) is None
