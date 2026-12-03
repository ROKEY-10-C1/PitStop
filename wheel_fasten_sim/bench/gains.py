"""체결 로봇(RS080N) 관절 게인: 기록 · 후보 적용 · 추종 오차 계측 · 스텝 응답 (시험 스크립트 전용).

Isaac Sim Gain Tuner의 Step Response와 같은 지표(상승·정착 시간, 오버슈트, 정상상태 오차, 정지 구간
속도 흔들림)를 5축 체결 헤드를 단 실제 셀 자세에서 잰다. map 자산의 게인은 바꾸지 않고, 후보는
세션 레이어에만 덮어쓴다(채택하면 map의 한 곳에서 바꾼다).

단위: USD 각도 드라이브는 도 단위다. 가속도형(acceleration) 드라이브는 관성으로 정규화되므로
    ωn = sqrt(Kp·180/π)  [rad/s],   ζ = Kd·(180/π) / (2·ωn)
이고 관절마다 관성이 달라도 같은 Kp·Kd가 같은 응답을 준다(중력 등 외력 처짐만 다르다).
"""
import math

import numpy as np

ROBOTS = {"L": "/World/LeftFastenRobot", "R": "/World/RightFastenRobot"}
JOINTS = tuple(f"joint_{i}" for i in range(1, 7))
DEG = 180. / math.pi
ASSET_KP = 3500.                                   # wheel_fasten_sim/assets/RS080N.usdc (6관절 동일)


def natural_frequency(kp):
    return math.sqrt(kp * DEG)


def damping_ratio(kp, kd):
    return kd * DEG / (2. * natural_frequency(kp))


def damping_for(kp, zeta):
    return 2. * zeta * natural_frequency(kp) / DEG


# 이름 → (Kp, Kd), 도 단위. None은 자산 값을 그대로 쓴다.
PROFILES = {
    "asset": None,                                            # 현재 통합 장면의 게인
    "zeta1": (ASSET_KP, round(damping_for(ASSET_KP, 1.), 2)),     # 같은 ωn, 임계 감쇠
    "zeta1.5": (ASSET_KP, round(damping_for(ASSET_KP, 1.5), 2)),
    "zeta2": (ASSET_KP, round(damping_for(ASSET_KP, 2.), 2)),
    "zeta4": (ASSET_KP, round(damping_for(ASSET_KP, 4.), 2)),
    "kp2_zeta1.5": (2 * ASSET_KP, round(damping_for(2 * ASSET_KP, 1.5), 2)),   # 중력 처짐 1/2
    "kp4_zeta1.5": (4 * ASSET_KP, round(damping_for(4 * ASSET_KP, 1.5), 2)),   # 중력 처짐 1/4
}


def read(stage):
    """두 체결 로봇의 관절 드라이브 값(합성된 현재 값)."""
    from pxr import PhysxSchema, UsdPhysics
    out = {}
    for side, robot in ROBOTS.items():
        rows = {}
        for joint in JOINTS:
            prim = stage.GetPrimAtPath(f"{robot}/Joints/{joint}")
            if not prim:
                continue
            drive = UsdPhysics.DriveAPI(prim, "angular")
            physx = PhysxSchema.PhysxJointAPI(prim)
            get = lambda attr: attr.Get() if attr else None   # noqa: E731
            kp, kd = get(drive.GetStiffnessAttr()), get(drive.GetDampingAttr())
            rows[joint] = {"type": get(drive.GetTypeAttr()), "kp": kp, "kd": kd,
                           "max_force": get(drive.GetMaxForceAttr()),
                           "max_velocity_deg_s": get(physx.GetMaxJointVelocityAttr()),
                           "zeta": round(damping_ratio(kp, kd), 3) if kp and kd is not None else None,
                           "wn_rad_s": round(natural_frequency(kp), 1) if kp else None}
        out[side] = rows
    return out


def apply(stage, name):
    """후보 게인을 세션 레이어에 쓴다. 적용한 (Kp, Kd)를 돌려준다(None이면 자산 값)."""
    if name not in PROFILES:
        raise ValueError(f"게인 후보 {name} 없음: {', '.join(PROFILES)}")
    gains = PROFILES[name]
    if gains is None:
        return None
    from pxr import Usd, UsdPhysics
    kp, kd = gains
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for robot in ROBOTS.values():
            for joint in JOINTS:
                prim = stage.GetPrimAtPath(f"{robot}/Joints/{joint}")
                if not prim:
                    raise RuntimeError(f"관절 없음: {robot}/Joints/{joint}")
                drive = UsdPhysics.DriveAPI(prim, "angular")
                drive.GetStiffnessAttr().Set(float(kp))
                drive.GetDampingAttr().Set(float(kd))
    return gains


def apply_physx(sim_view, name):
    """후보 게인을 PhysX 관절 묶음에 직접 넣는다(설비가 묶인 뒤). USD 세션 레이어 값은 런타임이 장면을
    다시 열며 사라져 적용되지 않았다(2026-12-02). 텐서 API는 라디안 단위라 도 단위 값에 180/π를 곱한다.
    적용 전후 값을 돌려준다(도 단위로 되돌려 기록)."""
    out = {}
    gains = PROFILES[name]
    for side, robot in ROBOTS.items():
        view = sim_view.create_articulation_view(robot)
        names = list(view.shared_metatype.dof_names)
        idx = np.array([names.index(j) for j in JOINTS])
        kp = np.array(view.get_dof_stiffnesses(), np.float32)
        kd = np.array(view.get_dof_dampings(), np.float32)
        before = {"kp": (kp[0, idx] / DEG).round(3).tolist(), "kd": (kd[0, idx] / DEG).round(3).tolist()}
        if gains is not None:
            kp[0, idx], kd[0, idx] = gains[0] * DEG, gains[1] * DEG
            all_idx = np.arange(view.count, dtype=np.int32)
            view.set_dof_stiffnesses(kp, all_idx)
            view.set_dof_dampings(kd, all_idx)
        kp = np.array(view.get_dof_stiffnesses(), np.float32)
        kd = np.array(view.get_dof_dampings(), np.float32)
        out[side] = {"before": before,
                     "after": {"kp": (kp[0, idx] / DEG).round(3).tolist(), "kd": (kd[0, idx] / DEG).round(3).tolist()}}
    return out


# ---- 체결 중 추종 오차 ----
TRACKED_STATES = ("ALIGN", "ENGAGE", "RUN_DOWN", "SEAT", "RETRACT")
SERIES_LIMIT = 60


def control_sample(f, obs):
    """제어 스텝 직전: 지령 관절각의 FK 플랜지 위치 − 실제 플랜지 위치 (mm)."""
    commanded = obs.base.point(f.arm.fk(np.zeros(3), f.q)[-1][0])
    return float(1000. * np.linalg.norm(commanded - obs.flange.xyz))


def add_sample(rec, state, t, track_mm, position_mm):
    """rec["tracking"][state]에 제어 스텝 하나를 더한다."""
    if state not in TRACKED_STATES:
        return
    row = rec.setdefault("tracking", {}).setdefault(state, {"n": 0, "series": []})
    row["n"] += 1
    row["track_max_mm"] = round(max(row.get("track_max_mm", 0.), track_mm), 4)
    row["track_last_mm"] = round(track_mm, 4)
    if position_mm is not None:
        row["position_last_mm"] = round(position_mm, 4)
    if len(row["series"]) < SERIES_LIMIT:
        row["series"].append([round(t, 4), round(track_mm, 4),
                              None if position_mm is None else round(position_mm, 4)])


# ---- 스텝 응답 (Gain Tuner의 Step Function과 같은 지표) ----
class StepTest:
    """두 체결 로봇의 관절을 하나씩 +amplitude → 원위치로 움직이며 물리 스텝마다 관절각을 기록한다.

    차량·휠은 활성화하지 않고 로봇이 시작 자세(HOME)에 있을 때만 돈다. 관절 목표는 체결 컨트롤러와
    같은 경로(USD 드라이브 목표)로 바꾼다."""

    def __init__(self, stage, sim_view, amplitude_deg=5., hold_s=.8, joints=JOINTS):
        from pxr import UsdPhysics
        self.amplitude, self.hold, self.joints = amplitude_deg, hold_s, tuple(joints)
        self.views, self.index, self.targets, self.base = {}, {}, {}, {}
        for side, robot in ROBOTS.items():
            view = sim_view.create_articulation_view(robot)
            names = list(view.shared_metatype.dof_names)
            self.views[side] = view
            self.index[side] = [names.index(j) for j in JOINTS]
            self.targets[side] = [UsdPhysics.DriveAPI(stage.GetPrimAtPath(f"{robot}/Joints/{j}"), "angular")
                                  .GetTargetPositionAttr() for j in JOINTS]
            self.base[side] = [float(a.Get()) for a in self.targets[side]]
        self.plan = [(j, s) for j in range(len(JOINTS)) if JOINTS[j] in self.joints for s in (+1, 0)]
        self.step, self.t, self.samples, self.done = -1, 0., [], False
        self.results = {side: {} for side in ROBOTS}
        self.clock, self.trace = 0., []          # 그래프용 원자료: [시각, 스텝 번호, L q·목표 6, R q·목표 6, L v 6, R v 6]
        self._next()

    def _positions(self):
        out = {}
        for side, view in self.views.items():
            q = np.asarray(view.get_dof_positions())[0]
            v = np.asarray(view.get_dof_velocities())[0]
            out[side] = (np.degrees(q[self.index[side]]), np.degrees(v[self.index[side]]))
        return out

    def _next(self):
        if self.step >= 0:
            self._evaluate()
        self.step += 1
        if self.step >= len(self.plan):
            self.done = True
            return
        joint, up = self.plan[self.step]
        self.t, self.samples = 0., []
        self.start = self._positions()
        for side in ROBOTS:
            self.targets[side][joint].Set(self.base[side][joint] + up * self.amplitude)

    def on_physics_step(self, dt):
        if self.done:
            return
        self.t += dt
        self.clock += dt
        positions = self._positions()
        self.samples.append((self.t, positions))
        row = [self.clock, self.step]
        for side in ROBOTS:
            row += list(positions[side][0]) + [float(a.Get()) for a in self.targets[side]]
        for side in ROBOTS:
            row += list(positions[side][1])
        self.trace.append(row)
        if self.t >= self.hold:
            self._next()

    def _evaluate(self):
        joint, up = self.plan[self.step]
        name = JOINTS[joint]
        for side in ROBOTS:
            q0 = self.start[side][0][joint]
            target = self.base[side][joint] + up * self.amplitude
            t = np.array([s[0] for s in self.samples])
            q = np.array([s[1][side][0][joint] for s in self.samples])
            v = np.array([s[1][side][1][joint] for s in self.samples])
            others = np.array([np.delete(s[1][side][0] - self.start[side][0], joint) for s in self.samples])
            self.results[side].setdefault(name, {})["up" if up else "down"] = step_metrics(
                t, q, v, q0, target, others)

    def save_trace(self, path):
        """원자료를 npz로 저장한다(plot.py가 읽는다)."""
        np.savez_compressed(path, trace=np.array(self.trace, np.float64), joints=np.array(JOINTS),
                            sides=np.array(list(ROBOTS)), plan=np.array(self.plan),
                            amplitude=self.amplitude, hold=self.hold,
                            columns=np.array(["t", "step"] + [f"{s}_{k}_{j}" for s in ROBOTS for k in ("q", "target")
                                                              for j in JOINTS] +
                                             [f"{s}_v_{j}" for s in ROBOTS for j in JOINTS]))

    def summary(self):
        return {"amplitude_deg": self.amplitude, "hold_s": self.hold, "joints": self.results}


def step_metrics(t, q, v, q0, target, others=None, band=.02):
    """상승 시간(10→90%), 정착 시간(±band·변화량 안에 끝까지 머무는 첫 시각), 오버슈트(%),
    정상상태 오차(마지막 0.1 s 평균), 정지 구간 속도 흔들림(마지막 0.1 s 표준편차, °/s)."""
    span = target - q0
    if abs(span) < 1e-9 or len(t) < 5:
        return {}
    progress = (q - q0) / span
    rise = None
    above10, above90 = np.flatnonzero(progress >= .1), np.flatnonzero(progress >= .9)
    if above10.size and above90.size:
        rise = float(t[above90[0]] - t[above10[0]])
    outside = np.flatnonzero(np.abs(q - target) > band * abs(span))
    settle = float(t[outside[-1] + 1]) if outside.size and outside[-1] + 1 < len(t) else (
        float(t[0]) if not outside.size else None)
    tail = t >= t[-1] - .1
    out = {"rise_ms": None if rise is None else round(1000 * rise, 1),
           "settle_ms": None if settle is None else round(1000 * settle, 1),
           "overshoot_pct": round(100 * max(0., float(np.max(progress)) - 1.), 2),
           "steady_error_deg": round(float(np.mean(q[tail]) - target), 5),
           "velocity_ripple_deg_s": round(float(np.std(v[tail])), 4),
           "samples": int(len(t)), "dt_ms": round(1000 * float(np.median(np.diff(t))), 3)}
    if others is not None and len(others):
        out["coupling_max_deg"] = round(float(np.max(np.abs(others))), 4)
    return out
