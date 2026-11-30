"""Isaac PC에서 체결 로봇 Lula 모델이 수치 Arm과 같은지 본다(docs/superpowers/plans/2026-11-30-lula-ik-unify.md Task 3).

    amr_part/tools/isaac_run.py wheel_fasten_sim/tools/lula_check.py --host 10.10.0.1   (저장소 경로는 REPO)
1) 무작위 관절 200개: LulaArm.fk vs Arm.fk link6 위치·자세 차이 최대값 (기준 0.1 mm, 0.01°)
2) 대표 목표 40개(무작위 관절의 FK 자세): Arm.solve 해와 LulaArm.nearest 해의 관절 차이, 실패 수
"""
import os
import sys

import numpy as np

REPO = os.environ.get("CN7_REPO") or os.path.expanduser("~/cn7_build_claude")
sys.path.insert(0, REPO)
from cn7_common.cell.robot import Arm  # noqa: E402
from cn7_common.kinematics import LulaArm  # noqa: E402

A = os.path.join(REPO, "wheel_fasten_sim", "assets")
arm = Arm(os.path.join(A, "rs080n.urdf"))
lula = LulaArm.lula(os.path.join(A, "rs080n_lula.yaml"), os.path.join(A, "rs080n.urdf"), arm.lower, arm.upper,
                    np.random.default_rng(41))
rng = np.random.default_rng(7)
dp, da = 0., 0.
for q in rng.uniform(arm.lower, arm.upper, (200, 6)):
    p, R, _ = arm.fk(np.zeros(3), q)[-1]
    Rl, pl = lula.fk(q)
    dp = max(dp, float(np.linalg.norm(p - pl)))
    da = max(da, float(np.degrees(np.arccos(np.clip((np.trace(R @ Rl.T) - 1) / 2, -1, 1)))))
print("FK max diff %.4f mm %.4f deg  (기준 0.1 mm, 0.01 deg) %s" % (dp * 1000, da, "OK" if dp < 1e-4 and da < .01 else "NG"))
fails, diffs = 0, []
for q0 in rng.uniform(arm.lower * .6, arm.upper * .6, (40, 6)):
    p, R, _ = arm.fk(np.zeros(3), q0)[-1]
    warm = np.clip(q0 + rng.normal(0, .1, 6), arm.lower, arm.upper)
    qa = arm.solve(np.zeros(3), p, 1, previous=warm, fallback=False, rotation=R)
    ql = lula.nearest(R, p, warm)
    if ql is None:
        fails += 1
        continue
    if qa is not None:
        diffs.append(float(np.max(np.abs(qa - ql))))
print("IK lula fail %d/40, Arm-Lula max|dq| median %.4f max %.4f rad (n=%d)" % (
    fails, float(np.median(diffs)) if diffs else -1, max(diffs) if diffs else -1, len(diffs)))
