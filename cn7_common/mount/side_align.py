"""MountSide 허브 정렬(교시·비전·레이저) 단계 (cn7_common/mount/mount_control.py에서 나눔, 2026-11-30).

메서드는 MountSide(side.py)의 self 상태를 그대로 쓴다. 따로 쓰지 않는다.
"""
from .control_base import *  # noqa: F401,F403
from .control_base import Rotation_vec, StopSide, register  # noqa: F401


class AlignSteps:
    def vision_target(self, gap):
        """Vision at the hub: wheel pose relative to the hub (+ noise) -> grip-frame target that puts the measured
        wheel on the hub axis, parallel, holes on studs, `gap` out from the seat. Also re-measures the flange bias."""
        st = self.station
        Rh, oh = self.pose(st.hub_path)
        Rw, ow = self.pose(st.wheel)
        ow = ow+self.rng.normal(0, CENTER_NOISE, 3)
        Rw = Rw@S.rot(self.rng.normal(0, 1, 3), self.rng.normal(0, NOISE_DEG))
        RG, oG = self.grip_frame()
        R_GW, p_GW = RG.T@Rw, RG.T@(ow-oG)
        x = Rh.T@Rw[:, 0]
        phi = degrees(atan2(x[1], x[0]))
        Rw_des = Rh@S.rot((0, 0, 1), phi-((phi+36.) % 72.-36.))
        ow_des = oh+Rh@np.array([0, 0, gap])
        RG_t = Rw_des@R_GW.T
        Rf, of = self.pose(self.prefix+"/Arm/link6")
        Rfk, pfk = self.fk(self.q[:6])
        self.bias["p"] = of-pfk
        self.bias["R"] = Rf@Rfk.T
        return RG_t, ow_des-RG_t@p_GW

    def align(self):
        """Two vision passes at the hub (one left 0.064-0.074 mm and jammed at 9 mm in 2 of 4 runs)."""
        FAST = self.prof.fast
        st = self.station
        self.phase = "align"
        self.gap_pre = gap_pre = .12
        RG_t, oG_t = self.R_mount, self.pre
        key = f"{st.name}:align"
        if PERCEPTION == "teach" and key in self.env.teach and not TEACH_RECORD:
            # no vision: go to the taught insertion start (taught with the robot calibration bias of that pose)
            a = self.env.teach[key]
            RG_t, oG_t = np.array(a["RG"]), np.array(a["oG"])
            self.bias = dict(R=np.array(a["bR"]), p=np.array(a["bp"]))
            yield from self.move_joints(self.solve(RG_t, oG_t, self.q[:6]), scale=.2 if FAST else .08)
            yield from self.wait(.10 if FAST else .4)
            rel, _ = self.seat()
            self.event("aligned_taught", radial_mm=round(float(np.hypot(rel[0], rel[1]))*1000, 3))
            passes = 0
            if LASER:
                self.RG_t, self.oG_t = RG_t, oG_t
                yield from self.laser_align()
                RG_t, oG_t = self.RG_t, self.oG_t
        else:
            # 실제 레이저가 있으면(반복 벤치 C) 정답 자세 비전 정렬 대신 레이저 정렬만 한다
            passes = 0 if getattr(self.env, "laser", None) else 2
        noise = PERCEPTION == "vision"
        for it in range(passes):
            Rh, oh = self.pose(st.hub_path)
            Rw, ow = self.pose(st.wheel)
            if noise:
                ow = ow+self.rng.normal(0, CENTER_NOISE, 3)
                Rw = Rw@S.rot(self.rng.normal(0, 1, 3), self.rng.normal(0, NOISE_DEG))
            RG, oG = self.grip_frame()
            R_GW, p_GW = RG.T@Rw, RG.T@(ow-oG)
            x = Rh.T@Rw[:, 0]
            phi = degrees(atan2(x[1], x[0]))
            Rw_des = Rh@S.rot((0, 0, 1), phi-((phi+36.) % 72.-36.))
            ow_des = oh+Rh@np.array([0, 0, gap_pre])
            RG_t = Rw_des@R_GW.T
            oG_t = ow_des-RG_t@p_GW
            Rf, of = self.pose(self.prefix+"/Arm/link6")
            Rfk, pfk = self.fk(self.q[:6])
            self.bias["p"] = of-pfk
            self.bias["R"] = Rf@Rfk.T
            yield from self.move_joints(self.solve(RG_t, oG_t, self.q[:6]), scale=.2 if FAST else .08)
            yield from self.wait(.10 if FAST else .4)
            rel, _ = self.seat()
            self.event(f"aligned_{it}", radial_mm=round(float(np.hypot(rel[0], rel[1]))*1000, 3))
        if passes and PERCEPTION == "teach":
            self.env.teach[key] = dict(RG=RG_t.tolist(), oG=list(map(float, oG_t)), bR=self.bias["R"].tolist(),
                                       bp=list(map(float, self.bias["p"])))
            self.env.teach_dirty = True
            self.event("taught", point=key)
            if LASER:
                # 새로 티칭한 위치(레일 셀 P+ 전륜 등)도 레이저 정렬을 한다. 시각 2회만으로는 0.4 mm가 남아
                # 파일럿 끝 9 mm에서 걸렸다(2026-11-29 레일 셀 FL). 티칭된 위치는 위에서 이미 레이저 정렬을 한다.
                self.RG_t, self.oG_t = RG_t, oG_t
                yield from self.laser_align()
                RG_t, oG_t = self.RG_t, self.oG_t
        if PERCEPTION != "teach" and (getattr(self.env, "laser", None) or LASER):
            # 측정 정렬 2회 뒤 레이저 정렬(실제 레이저 또는 잡음 모델). 시각 2회만으로는 0.4 mm가 남아 9 mm에서 걸렸다
            self.RG_t, self.oG_t = RG_t, oG_t
            yield from self.laser_align(gap=gap_pre)
            RG_t, oG_t = self.RG_t, self.oG_t
        self.RG_t, self.oG_t = RG_t, oG_t
        Rh, oh = self.pose(st.hub_path)
        Rw, ow = self.pose(st.wheel)
        holes = [Rh.T@(ow+Rw@np.array([P.PCD/2*cos(k*tau/5), P.PCD/2*sin(k*tau/5), 0])-oh) for k in range(5)]
        studs = [self._stud_local(st, i) for i in range(5)]
        self.event("hole_check", hole_to_stud_mm=[round(float(min(np.hypot(*(h[:2]-s[:2])) for s in studs))*1000, 3)
                                                  for h in holes])

    def laser_measure(self):
        """Wheel pose in the grip frame from the gripper's laser displacement sensors (with sensor noise)."""
        RG, oG = self.grip_frame()
        Rw, ow = self.pose(self.station.wheel)
        R_GW, p_GW = RG.T@Rw, RG.T@(ow-oG)
        real = getattr(self.env, "laser", {}).get(self.label)
        if real is not None:
            # 실제 레이저 프로파일러(env.laser가 있을 때, 2026-12-01 반복 벤치에서 검증): 빔 레이캐스트로 잰 값. 정답과의 차이는 기록만 한다
            real.follow(RG, oG, beam_on=True)
            Rm, pm, diag = real.measure(RG, oG, getattr(self, "spin_in_G", 0.))
            if Rm is None:
                self.event("laser_failed", **diag)
                raise StopSide("laser profiler failed: " + diag.get("reason", ""), "laser")
            tilt = degrees(np.arccos(np.clip(Rm[:, 2]@R_GW[:, 2], -1, 1)))
            x = R_GW.T@Rm[:, 0]
            spin = (degrees(atan2(x[1], x[0]))+36.) % 72.-36.
            self.event("laser_real", err_mm=[round(float(v)*1000, 4) for v in pm-p_GW], tilt_err_deg=round(float(tilt), 4),
                       spin_err_deg=round(float(spin), 4), **diag)
            return Rm, pm
        p_GW = p_GW+self.rng.normal(0, LASER_SIGMA_MM/1000, 3)*np.array([1., 1., .2])
        R_GW = R_GW@S.rot(np.r_[self.rng.normal(0, 1, 2), 0.], self.rng.normal(0, LASER_SIGMA_DEG))
        return R_GW, p_GW

    def laser_align(self, passes=2, gap=None):
        """No camera: taught hub + measured wheel-in-gripper -> grip target that puts the wheel on the hub axis,
        holes on the studs (phase from the robot's own pose), `gap` out. The robot calibration bias stays the
        taught one."""
        FAST = self.prof.fast
        gap = self.gap_pre if gap is None else gap
        Rh, oh = self.hub_pose()
        prev = None
        # 기본 2회. 레이저가 잰 그리퍼 안 휠 위치가 직전과 LASER_STABLE_MM 넘게 다르면(휠이 아직 미끄러지는 중)
        # LASER_MAX_PASSES까지 더 한다. 판단은 센서 값만 쓴다(2026-11-29 레일 셀: 이동 뒤 집게 안에서 2 mm 밀린 휠).
        self.laser_status = dict(passes=passes, max=max(passes, LASER_MAX_PASSES), stable_mm=LASER_STABLE_MM,
                                 it=0, change_mm=None)      # 화면 표시용(omnigraph/cell_runtime/sensors.py), 제어에 안 씀
        for it in range(max(passes, LASER_MAX_PASSES)):
            R_GW, p_GW = self.laser_measure()
            self.wheel_RG, self.wheel_pG = np.asarray(R_GW, float), np.asarray(p_GW, float)   # 허브 앞 기울기 보정에 씀
            change = None if prev is None else float(np.linalg.norm(p_GW-prev))*1000
            self.laser_status.update(it=it+1, change_mm=change)
            if it >= passes and prev is not None and np.linalg.norm(p_GW-prev) <= LASER_STABLE_MM/1000.:
                break
            prev = np.array(p_GW, float).copy()
            RG, oG = self.grip_frame()
            Rw = RG@R_GW
            x = Rh.T@Rw[:, 0]
            phi = degrees(atan2(x[1], x[0]))
            Rw_des = Rh@S.rot((0, 0, 1), phi-((phi+36.) % 72.-36.))
            RG_t = Rw_des@R_GW.T
            oG_t = oh+Rh@np.array([0, 0, gap])-RG_t@p_GW
            yield from self.move_joints(self.solve(RG_t, oG_t, self.q[:6]), scale=.2 if FAST else .08)
            yield from self.wait(.10 if FAST else .3)
            rel, _ = self.seat()
            self.event(f"laser_aligned_{it}", radial_mm=round(float(np.hypot(rel[0], rel[1]))*1000, 3),
                       **self._pose_diag(RG_t, oG_t))
        if getattr(self.env, "laser", None):
            self.env.laser[self.label].follow(*self.grip_frame(), beam_on=False)
        self.RG_t, self.oG_t = RG_t, oG_t

    def relative_align(self, RG_t, o, axis, passes=8, done_mm=.010, done_mrad=.3):
        """허브 앞(스터드 직전)에서 실제 레이저로 허브를 잰다(정답·설계값에 기대지 않음, 2026-12-01). 빔이 보어를 지나 허브 파일럿
        끝면을 본다:
          옆 어긋남  보어 현 중점(휠)과 파일럿 끝면 현 중점(허브)의 차이 → 그만큼 옆으로
          축 기울기  파일럿 끝면 깊이의 선 방향 기울기(두 선) = 허브 축 → 그리퍼 안 휠 축(laser_align)과 맞게 그리퍼를 돌림
          축 거리    파일럿 끝면 깊이 → 휠 결합면–허브 면 거리 = 남은 압입량
        결과: self.rel_o(시작 위치), self.RG_t(자세), self.axis_meas(허브 축, World), self.hub_gap_meas(남은 압입량)."""
        real = self.env.laser[self.label]
        R_t, o = np.asarray(RG_t, float), np.asarray(o, float)
        w_G = getattr(self, "wheel_RG", np.eye(3))[:, 2]
        p_G = getattr(self, "wheel_pG", np.zeros(3))
        axis_m, gap_m = np.asarray(axis, float), None
        for it in range(passes):
            RG, oG = self.grip_frame()
            real.follow(RG, oG, beam_on=True)
            e, diag = real.measure_relative(RG, oG)
            # 평가용 정답(기록만, 제어에 안 씀)
            rel, _ = self.seat()
            gt = float(np.hypot(rel[0], rel[1]))*1000
            Rh, oh = self.pose(self.station.hub_path)
            _, ow = self.pose(self.station.wheel)
            d = oh-ow
            d = d-Rh[:, 2]*(d@Rh[:, 2])
            true_e = RG.T@d
            if e is None:
                self.event(f"laser_rel_{it}", **diag)
                raise StopSide("relative laser failed: " + diag.get("reason", ""), "laser")
            k = np.array(diag["tilt_mrad"], float)/1000
            n_h = np.array([k[0], k[1], 1.])
            n_h /= np.linalg.norm(n_h)                         # 허브 축(G, 바깥 = 그리퍼 쪽)
            axis_m = RG@n_h
            gap_m = float(np.median(diag["hub_gap_mm"]))/1000
            ang = float(np.arccos(np.clip(w_G@n_h, -1., 1.)))
            self.event(f"laser_rel_{it}", e_mm=[round(float(v)*1000, 4) for v in e], tilt_mrad=round(ang*1000, 3),
                       hub_gap_mm=round(gap_m*1000, 3), true_gap_mm=round(float(rel[2])*1000, 3),
                       true_tilt_mrad=round(float(np.arccos(np.clip((RG.T@Rh[:, 2])@n_h, -1, 1)))*1000, 3),
                       true_e_mm=[round(float(v)*1000, 4) for v in true_e[:2]], true_radial_mm=round(gt, 4),
                       line_tilt_mrad=diag.get("tilt_mrad"), line_gap_mm=diag.get("hub_gap_mm"))
            getattr(self, "laser_status", {}).update(rel_mm=float(np.linalg.norm(e))*1000, tilt_mrad=ang*1000,
                                                     hub_gap_mm=gap_m*1000)   # 화면 표시용(측정값)
            lat_ok = float(np.linalg.norm(e))*1000 < done_mm
            if ang*1000 > done_mrad:
                # 기울기: 그리퍼 안 휠 축 w_G를 허브 축 n_h로 돌린다(휠 중심 그대로). 돌린 뒤 다시 잰다
                c = np.cross(w_G, n_h)
                R_c = S.rot(c/np.linalg.norm(c), float(np.degrees(ang)))
                R_new = R_t@R_c
                o_new = o+R_t@p_G-R_new@p_G
                yield from self.move_joints(self.solve(R_new, o_new, self.q[:6]), scale=.05)
                yield from self.wait(.15)
                R_t, o = R_new, o_new
                continue
            if lat_ok:
                break
            shift = RG@np.array([e[0], e[1], 0.])
            shift = shift-axis_m*(shift@axis_m)
            yield from self.move_line(R_t, o, o+shift, .005)
            yield from self.wait(.15)
            o = o+shift
        self.rel_o, self.RG_t = o, R_t
        self.axis_meas = axis_m
        self.hub_gap_meas = gap_m
        real.follow(*self.grip_frame(), beam_on=False)

    def _pose_diag(self, RG_t, oG_t):
        """Diagnostics only (no control effect): where the robot really is against where it was told to be.
        grip_err_mm: gripper frame actual - commanded target (World); link6_err_mm: link6 actual - (FK + bias);
        base_err_mm / base_tilt_mrad: base_link against the IK base (rail carriage compliance check);
        jaws_mm: jaw positions across the tread; wheel_in_G_mm: wheel centre in the gripper frame."""
        RG, oG = self.grip_frame()
        Rf, of = self.pose(self.prefix+"/Arm/link6")
        Rfk, pfk = self.fk(self.q[:6])
        Rb, pb = self.pose(self.prefix+"/Arm/base_link")
        Rn = S.rot((0, 0, 1), self.yaw_deg-90.)       # base_link yaw = robot yaw - 90 (world2base in the USD)
        tilt = float(np.linalg.norm(Rotation_vec(Rn.T@Rb)))
        _, ow = self.pose(self.station.wheel)
        q = np.array(self.av.get_dof_positions()[0], float)
        return dict(grip_err_mm=[round(float(v)*1000, 3) for v in (oG-oG_t)],
                    link6_err_mm=[round(float(v)*1000, 3) for v in (of-(pfk+self.bias["p"]))],
                    base_err_mm=[round(float(v)*1000, 3) for v in (pb-self.base)],
                    base_tilt_mrad=round(tilt*1000, 4),
                    jaws_mm=[round(float(q[self.JR])*1000, 3)],
                    wheel_in_G_mm=[round(float(v)*1000, 3) for v in RG.T@(ow-oG)])


register(globals())
