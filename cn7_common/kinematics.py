"""장착·체결 로봇(RS080N)이 같이 쓰는 Lula IK (2026-11-30, docs/superpowers/specs/2026-11-30-lula-ik-unify-design.md).

절차는 장착 로봇에서 검증한 그대로다: 시드(warm, J1 20°씩, 무작위) → Lula IK → refine → 위치 1 mm·자세 0.5° 안만
남김(Lula 'ok'만으로는 180° 뒤집힌 해가 지나갔다) → warm에 가까운 해.

Lula(isaacsim.robot_motion.motion_generation)는 Isaac 안에서만 있다. 이 모듈은 numpy만으로 import되고,
풀이기는 LulaArm.lula()가 만들거나 같은 함수 모양의 객체를 넘긴다(순수 시험). Isaac 밖 도구는 cell.robot.Arm을 쓴다.
"""
import numpy as np

POS_TOL, ORI_TOL = 2e-4, 2e-3              # Lula 허용 오차
KEEP_POS, KEEP_DEG = 1e-3, .5              # 남길 해: 위치 1 mm, 자세 0.5°
J1_SWEEP = np.radians(np.arange(-170., 171., 20.))
CLOSE = .5                                  # warm과 max |Δq| < 0.5 rad면 바로 쓴다


def quat_wxyz(R):
    """회전 행렬 → Lula 자세 입력 (w, x, y, z)."""
    m = np.asarray(R, float)
    w = np.sqrt(max(0., 1 + m[0, 0] + m[1, 1] + m[2, 2])) / 2
    x = np.sqrt(max(0., 1 + m[0, 0] - m[1, 1] - m[2, 2])) / 2
    y = np.sqrt(max(0., 1 - m[0, 0] + m[1, 1] - m[2, 2])) / 2
    z = np.sqrt(max(0., 1 - m[0, 0] - m[1, 1] + m[2, 2])) / 2
    return np.array([w, np.copysign(x, m[2, 1] - m[1, 2]), np.copysign(y, m[0, 2] - m[2, 0]),
                     np.copysign(z, m[1, 0] - m[0, 1])])


class LulaArm:
    def __init__(self, solver, lo, hi, rng, ee="link6"):
        self.solver, self.ee = solver, ee
        self.lo, self.hi = np.asarray(lo, float), np.asarray(hi, float)
        self.rng = rng
        self.rejected = 0

    @classmethod
    def lula(cls, description, urdf, lo, hi, rng, ee="link6"):
        from isaacsim.robot_motion.motion_generation import LulaKinematicsSolver
        return cls(LulaKinematicsSolver(robot_description_path=str(description), urdf_path=str(urdf)),
                   lo, hi, rng, ee)

    def set_base(self, R, p):
        self.solver.set_robot_base_pose(robot_position=np.asarray(p, float), robot_orientation=quat_wxyz(R))

    def fk(self, q):
        p, R = self.solver.compute_forward_kinematics(self.ee, q)
        return np.asarray(R), np.asarray(p)

    def refine(self, q, Rt, pt, iters=6):
        q = np.asarray(q, float).copy()

        def err(R, p):
            dR = Rt @ R.T
            return np.concatenate([pt - p, np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]]) / 2])
        for _ in range(iters):
            e = err(*self.fk(q))
            if np.linalg.norm(e[:3]) < 2e-6 and np.linalg.norm(e[3:]) < 1e-5:
                break
            J = np.zeros((6, 6))
            for i in range(6):
                dq = np.zeros(6)
                dq[i] = 1e-6
                J[:, i] = (e - err(*self.fk(q + dq))) / 1e-6
            q = q + np.linalg.solve(J.T @ J + 1e-9 * np.eye(6), J.T @ e)
        return q

    def candidates(self, Rt, pt, warm, n=40):
        """Lula 해 후보(거른 뒤). 시드 순서·rng 호출 순서는 예전 MountSide.candidates와 같다."""
        out, sweep = [], []
        for j1 in J1_SWEEP if n else ():
            s = np.array(warm, float).copy()
            s[0] = j1
            sweep.append(s)
        quat = quat_wxyz(Rt)
        for s0 in [warm] + sweep + [self.rng.uniform(self.lo, self.hi) for _ in range(n)]:
            q, ok = self.solver.compute_inverse_kinematics(self.ee, pt, quat, warm_start=s0,
                                                           position_tolerance=POS_TOL, orientation_tolerance=ORI_TOL)
            if ok:
                q = np.asarray(q)
                if all(np.max(np.abs(q - c)) > 1e-3 for c in out):
                    out.append(q)
        good = []
        for q in out:
            q = self.refine(q, Rt, pt)
            R, p = self.fk(q)
            ang = np.degrees(np.arccos(np.clip((np.trace(Rt @ R.T) - 1) / 2, -1, 1)))
            if np.linalg.norm(p - pt) < KEEP_POS and ang < KEEP_DEG:
                good.append(q)
            else:
                self.rejected += 1
        return good

    def _keep(self, q, Rt, pt):
        R, p = self.fk(q)
        ang = np.degrees(np.arccos(np.clip((np.trace(Rt @ R.T) - 1) / 2, -1, 1)))
        return np.linalg.norm(p - pt) < KEEP_POS and ang < KEEP_DEG

    def local(self, Rt, pt, warm, max_step=CLOSE):
        """warm과 같은 가지의 해(제어 주기마다 따라가는 서보용). Lula가 끝점은 같은 다른 가지(손목 반 바퀴 등)를
        주면 버리고, warm에서 refine로 직접 따라간다(2026-11-30 체결 RL ENGAGE: 손목 가지가 바뀌어 특이점에서 실패).
        max|q-warm| < max_step인 해가 없으면 None."""
        warm = np.asarray(warm, float)
        qs = [q for q in self.candidates(Rt, pt, warm, n=0) if np.max(np.abs(q - warm)) < max_step]
        if not qs:
            q = np.clip(self.refine(warm, Rt, pt, iters=20), self.lo, self.hi)
            if np.max(np.abs(q - warm)) < max_step and self._keep(q, Rt, pt):
                qs = [q]
        return min(qs, key=lambda q: float(np.max(np.abs(q - warm)))) if qs else None

    def nearest(self, Rt, pt, warm, key=None):
        """warm 근처 해(시드 warm·없음)가 있으면 그것, 아니면 전체 후보에서 key(기본 max|Δq|) 최소. 없으면 None."""
        warm = np.asarray(warm, float)
        close = [q for q in self.candidates(Rt, pt, warm, n=0) if np.max(np.abs(q - warm)) < CLOSE]
        if close and key is None:
            return close[0]
        qs = self.candidates(Rt, pt, warm)
        if not qs:
            return None
        return min(qs, key=key or (lambda q: float(np.max(np.abs(q - warm)))))
