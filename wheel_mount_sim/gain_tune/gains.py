"""장착 로봇(RS080N) 팔 관절 게인 읽기·쓰기 도구 (게인 튜닝 시험, 2026-12-02).

USD 각도 드라이브 게인은 도(deg) 단위(N·m/deg, N·m·s/deg)이고, PhysX 텐서 API(articulation view)는 라디안 단위다.
여기서는 사람이 읽는 값과 후보 파일을 모두 **USD 단위(deg)**로 쓰고, 텐서 API로 넣고 뺄 때만 바꾼다.
팔 관절 joint1..joint6만 다룬다. 같은 articulation의 그리퍼 조·RCC 슬라이드·웹 푸셔는 건드리지 않는다
(RCC 강성은 MountSide.rcc_lock()이 운전 중에 바꾼다).
"""
import numpy as np

ARM_JOINTS = tuple(f"joint{i}" for i in range(1, 7))
RAD_PER_DEG = np.pi/180.


def arm_index(unit):
    """articulation DOF 순서에서 joint1..6의 위치. MountSide.command()가 q[:6]을 팔로 쓰므로 앞 6개여야 한다."""
    idx = [unit.dofs.index(n) for n in ARM_JOINTS]
    assert idx == list(range(6)), f"arm joints are not the first 6 DOFs: {unit.dofs}"
    return np.array(idx)


def read(unit):
    """PhysX가 실제로 쓰는 팔 게인 (USD 단위: N·m/deg, N·m·s/deg, 최대 토크 N·m)."""
    i = arm_index(unit)
    k = np.array(unit.av.get_dof_stiffnesses(), float)[0, i]*RAD_PER_DEG
    c = np.array(unit.av.get_dof_dampings(), float)[0, i]*RAD_PER_DEG
    f = np.array(unit.av.get_dof_max_forces(), float)[0, i]
    return dict(kp_deg=k.tolist(), kd_deg=c.tolist(), max_force=f.tolist())


def apply(unit, kp_deg, kd_deg):
    """팔 joint1..6 게인을 PhysX에 바로 넣고 다시 읽어 확인한다 (세션 레이어에 쓰면 장면을 다시 열 때 사라진다:
    체결 쪽 튜닝 기록). 다른 DOF는 지금 값 그대로 돌려 넣는다."""
    i = arm_index(unit)
    k = np.array(unit.av.get_dof_stiffnesses(), np.float32)
    c = np.array(unit.av.get_dof_dampings(), np.float32)
    k[0, i] = np.asarray(kp_deg, float)/RAD_PER_DEG
    c[0, i] = np.asarray(kd_deg, float)/RAD_PER_DEG
    unit.av.set_dof_stiffnesses(k, unit.IDX0)
    unit.av.set_dof_dampings(c, unit.IDX0)
    got = read(unit)
    for name, want in (("kp_deg", kp_deg), ("kd_deg", kd_deg)):
        if not np.allclose(got[name], want, rtol=1e-4):
            raise RuntimeError(f"{unit.label} {name} not applied: want {want}, PhysX {got[name]}")
    return got


def usd_gains(stage, unit):
    """USD에 적힌 팔 드라이브 값(장면 생성 기준값). 텐서 API 단위 확인에 쓴다."""
    from pxr import UsdPhysics
    paths = {1: "base_link/joint1", 2: "link1/joint2", 3: "link2/joint3", 4: "link3/joint4", 5: "link4/joint5",
             6: "link5/joint6"}
    out = dict(kp_deg=[], kd_deg=[], max_force=[])
    for j in range(1, 7):
        d = UsdPhysics.DriveAPI(stage.GetPrimAtPath(f"{unit.prefix}/Arm/{paths[j]}"), "angular")
        out["kp_deg"].append(float(d.GetStiffnessAttr().Get()))
        out["kd_deg"].append(float(d.GetDampingAttr().Get()))
        out["max_force"].append(float(d.GetMaxForceAttr().Get()))
    return out
