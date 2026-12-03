"""services.amr.fine_dock 순수 시험 — 운동학 AMR(가속 0.25 m/s²)로 0.5 mm 도킹 (2026-12-01)."""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from fine_dock import FineDock  # noqa: E402


class Sim:
    """Isaac CmdDrive와 같은 식: 차체 속도가 가속 한계로 명령을 따라간다."""
    def __init__(self, pose):
        self.t, self.pose_, self.v, self.cmd = 0., list(pose), [0., 0., 0.], (0., 0., 0.)

    def pose(self):
        return tuple(self.pose_)

    def send(self, vx, vy, wz):
        self.cmd = (vx, vy, wz)

    def sleep(self, s):
        end = self.t + s
        while self.t < end - 1e-9:
            dt = min(1 / 240, end - self.t)
            for k in range(2):
                dv = self.cmd[k] - self.v[k]
                self.v[k] += max(-.25 * dt, min(.25 * dt, dv))
            self.v[2] = self.cmd[2]
            c, s_ = math.cos(self.pose_[2]), math.sin(self.pose_[2])
            self.pose_[0] += (c * self.v[0] - s_ * self.v[1]) * dt
            self.pose_[1] += (s_ * self.v[0] + c * self.v[1]) * dt
            self.pose_[2] += self.v[2] * dt
            self.t += dt

    def now(self):
        return self.t


def test_fine_dock_reaches_half_millimetre():
    target = (2.27, 0., 0.)
    sim = Sim((2.27 - .042, .004, math.radians(.5)))      # opennav_docking 뒤 남은 42 mm·0.5° (cycle4)
    fd = FineDock(sim.pose, sim.send, sim.now, sim.sleep, lambda s: None, tol=.0005, yaw_tol=math.radians(.05))
    ok, (ex, ey, ew), _ = fd.run(target)
    assert ok
    assert math.hypot(ex, ey) <= .0005 and abs(ew) <= math.radians(.05)


def test_fine_dock_yaw_to_thousandth_degree():
    """각도는 사실상 0°: 0.001°(차 끝 4.7 m에서 약 0.08 mm, 2026-12-01 사용자)."""
    target = (2.27, 0., 0.)
    sim = Sim((2.27 - .042, .004, math.radians(.8)))
    fd = FineDock(sim.pose, sim.send, sim.now, sim.sleep, lambda s: None, tol=.0005, yaw_tol=math.radians(.001))
    ok, (ex, ey, ew), _ = fd.run(target)
    assert ok
    assert abs(ew) <= math.radians(.001) and math.hypot(ex, ey) <= .0005
