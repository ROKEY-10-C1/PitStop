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
        key = f"{st.name}:align:dx{self.env.car_dx:.3f}"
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
        if getattr(self.env, "laser", None) and PERCEPTION != "teach":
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
            # 실제 레이저 프로파일러(반복 벤치 C 단계, MOUNT_LASER_REAL=1): 빔 레이캐스트로 잰 값. 정답과의 차이는 기록만 한다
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
        for it in range(max(passes, LASER_MAX_PASSES)):
            R_GW, p_GW = self.laser_measure()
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
            fig_dir = os.environ.get("MOUNT_FIG_DIR")
            if fig_dir and it == 0 and getattr(self.env, "laser", None):
                self.env.laser[self.label].follow(*self.grip_frame(), beam_on=True)
                self._figure(f"{fig_dir}/{self.station.name}_coarse")
        if getattr(self.env, "laser", None):
            self.env.laser[self.label].follow(*self.grip_frame(), beam_on=False)
        self.RG_t, self.oG_t = RG_t, oG_t

    def relative_align(self, RG_t, o, axis, passes=4, done_mm=.010):
        """허브 앞(스터드 직전)에서 휠–허브 상대 측정(반복 벤치 C, 실제 레이저): 빔이 보어를 지나 허브 파일럿 끝을 보게 해 보어 중심과
        파일럿 중심의 차이를 그리퍼 기준으로 재고 그만큼 옆으로 옮긴다. 로봇 자세 오차(관절 처짐 0.2 mm)와 상관없이 휠을 허브
        축에 맞춘다(2026-11-30). 결과 위치는 self.rel_o."""
        real = self.env.laser[self.label]
        for it in range(passes):
            RG, oG = self.grip_frame()
            real.follow(RG, oG, beam_on=True)
            e, diag = real.measure_relative(RG, oG)
            fig_dir = os.environ.get("MOUNT_FIG_DIR")
            if fig_dir:                                       # 발표용: 이 순간의 스캔과 확인용 카메라 화면
                tag = f"{fig_dir}/{self.station.name}_rel{it}"
                np.savez(tag + "_scan.npz", s=real.last[0][0], d0=real.last[0][1], d1=real.last[1][1],
                         e=np.zeros(2) if e is None else e)
                self._figure(tag)
            rel, _ = self.seat()
            gt = float(np.hypot(rel[0], rel[1]))*1000          # 평가용 정답(휠 중심의 허브 축 밖 거리), 제어에는 안 씀
            Rh, oh = self.pose(self.station.hub_path)
            _, ow = self.pose(self.station.wheel)
            d = oh-ow
            d = d-Rh[:, 2]*(d@Rh[:, 2])                        # 허브 축에 수직인 성분(허브 − 휠)
            true_e = RG.T@d                                     # 그리퍼 기준(레이저 e와 같은 정의)
            self.event(f"laser_rel_{it}", e_mm=None if e is None else [round(float(v)*1000, 4) for v in e],
                       true_e_mm=[round(float(v)*1000, 4) for v in true_e[:2]], true_radial_mm=round(gt, 4), **diag)
            if e is None:
                raise StopSide("relative laser failed: " + diag.get("reason", ""), "laser")
            if float(np.linalg.norm(e))*1000 < done_mm:
                break
            shift = RG@np.array([e[0], e[1], 0.])
            shift = shift-axis*(shift@axis)
            yield from self.move_line(RG_t, o, o+shift, .005)
            yield from self.wait(.15)
            o = o+shift
            self.oG_t = self.oG_t+shift                       # 삽입 기준선도 같이 옮긴다
        self.rel_o = o
        real.follow(*self.grip_frame(), beam_on=False)

    def _figure(self, tag):
        """발표용: 지금 장면을 동영상 카메라(근접 zoom_* 등, 조명 있음)로 렌더해 PNG로. 동영상을 켠 실행에서만(MOUNT_CAMS)."""
        writers = getattr(self.env, "writers", None)
        if not writers:
            return
        import cv2
        figs = getattr(self.env, "fig_cams", None)
        if figs is not None:
            figs.follow(*self.grip_frame())
        for _ in range(3):                      # 조명·노출이 자리 잡게 몇 장 렌더하고 마지막 장을 쓴다
            self.env.render()
        for k, (_, frames) in writers.items():
            if frames:
                cv2.imwrite(f"{tag}_{k}.png", np.ascontiguousarray(frames[-1][..., ::-1]))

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
