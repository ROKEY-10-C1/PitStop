"""MountSide 허브 정렬(교시·비전·레이저) 단계 (isaac/cell_runtime/mount/mount_control.py에서 나눔, 2026-11-30).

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
        """허브 120 mm 앞 정렬. 실제 레이저가 있으면(통합 셀·장착 시험 셀) laser_align 한 가지만 한다: 그리퍼 안 휠을
        레이저로 재고 휠 축을 허브 설계 축에 맞춘다. teach 경로와 정답 자세로 하는 비전 2회(passes)는 레이저가 없는
        예전 시험 셀용으로 남아 있다. 끝에 구멍–스터드 거리를 기록한다(hole_check, 평가용)."""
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
        """허브 앞 `gap`(기본 120 mm)에서: 그리퍼 레이저로 그리퍼 안 휠 자세(R_GW, p_GW)를 재고, 그 휠이 허브 설계 축 위·
        `gap` 앞에 오도록 그리퍼 목표를 정해 움직인다. 위상은 지금 휠 각도에서 72° 주기로 가장 가까운 스터드 자리로 맞춘다.
        휠이 그리퍼 안에서 멈출 때까지(변화 ≤ LASER_STABLE_MM) passes ~ LASER_MAX_PASSES회 반복한다.
        허브의 실제 위치는 여기서 재지 않는다(34 mm에서 relative_align이 잰다)."""
        FAST = self.prof.fast
        gap = self.gap_pre if gap is None else gap
        Rh, oh = self.hub_pose()
        prev = None
        # 기본 2회. 레이저가 잰 그리퍼 안 휠 위치가 직전과 LASER_STABLE_MM 넘게 다르면(휠이 아직 미끄러지는 중)
        # LASER_MAX_PASSES까지 더 한다. 판단은 센서 값만 쓴다(2026-11-29 레일 셀: 이동 뒤 집게 안에서 2 mm 밀린 휠).
        self.laser_status = dict(passes=passes, max=max(passes, LASER_MAX_PASSES), stable_mm=LASER_STABLE_MM,
                                 it=0, change_mm=None)      # 화면 표시용(isaac/cell_runtime/mount/sensors.py), 제어에 안 씀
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
            # 설계 위상을 믿지 않으니 지금 위상 그대로(축·중심만 맞춤), 위상은 스터드 탐색이 맞춘다
            Rw_des = Rh@S.rot((0, 0, 1), phi)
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

    def laser_hub_gap(self):
        """지금 자리에서 실제 레이저로 잰 휠 결합면–허브 면 틈(m). 허브를 못 보면 None."""
        real = self.env.laser[self.label]
        RG, oG = self.grip_frame()
        real.follow(RG, oG, beam_on=True)
        e, diag = real.measure_relative(RG, oG)
        if e is None or not diag.get("hub_gap_mm"):
            return None
        return float(np.median(diag["hub_gap_mm"]))/1000

    def relative_align(self, RG_t, o, axis, passes=8, done_mm=.010, done_mrad=.3, stud=True):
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
        # stud=False: 스터드 위상은 보지 않는다(걸림 첫 재시도: 걸리기 전에 맞췄고, 스터드가 구멍 안이라 돌리면 휠을 뚫는다)
        stud_done = not (stud and STUD_VISION and getattr(self.env, "wrist", {}).get(self.label) is not None)
        for it in range(passes+3):
            RG, oG = self.grip_frame()
            wrist = getattr(self.env, "wrist", {}).get(self.label)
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
            if it == 1 and LASER_SWEEP:
                yield from self._laser_sweep(R_t, o, p_G, axis_m)
                raise StopSide("laser sweep done (test)", "laser")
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
            if not stud_done and float(np.linalg.norm(e))*1000 < STUD_LAT_MM:
                # 스터드 위상(2026-12-01): 기울기·옆 어긋남을 맞춘 뒤(옆으로 9 mm 어긋난 채 재면 위상이 틀렸다, 도킹 오차 시험)
                # 손목 D405로 볼트 구멍 너머 스터드 끝을 보고 휠을 허브 축 둘레로 돌린다. 돌린 뒤 레이저로 다시 잰다.
                # 옆 맞춤 완료 기준(10 µm)은 레이저 잡음(±25 µm)보다 작아 패스를 다 쓰곤 해 0.1 mm 안이면 스터드부터 본다
                stud_done = True
                R_t, o, p_G = yield from self.stud_align(R_t, o, p_G)
                w_G = self.wheel_RG[:, 2]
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

    def _laser_sweep(self, R_t, o, p_G, axis_w, step=4., half=36.):
        """확인 시험(2026-12-01, MOUNT_LASER_SWEEP=1, 시험 셀 전용): 허브 34 mm 앞에서 꽂지 않고 그리퍼를 허브 축 둘레로 −half → +half
        step°씩 돌리며 레이저 상대 측정(옆 어긋남)과 정답의 차이를 각도별로 남긴다. 치우침이 45° 주기(파일럿 8조각 충돌체)인지,
        기울기 측정과 같이 움직이는지(k·D 항) 가린다."""
        real = self.env.laser[self.label]
        cur = 0.
        for target in np.arange(-half, half+1e-6, step):
            R_new = S.rot(axis_w, float(target-cur))@R_t
            o_new = o+R_t@p_G-R_new@p_G
            yield from self.move_joints(self.solve(R_new, o_new, self.q[:6]), scale=STUD_ROT_SPEED)
            yield from self.wait(.15)
            R_t, o, cur = R_new, o_new, float(target)
            RG, oG = self.grip_frame()
            real.follow(RG, oG, beam_on=True)
            e, diag = real.measure_relative(RG, oG)
            Rh, oh = self.pose(self.station.hub_path)
            _, ow = self.pose(self.station.wheel)
            d = oh-ow
            d = d-Rh[:, 2]*(d@Rh[:, 2])
            true_e = RG.T@d
            xh = Rh.T@RG[:, 0]
            roll = float(np.degrees(np.arctan2(xh[1], xh[0])))
            if e is None:
                self.event("laser_sweep", rot_deg=cur, hub_roll_deg=round(roll, 2), reason=diag.get("reason"))
                continue
            err = np.array([e[0], e[1], 0.])-np.array([true_e[0], true_e[1], 0.])
            self.event("laser_sweep", rot_deg=cur, hub_roll_deg=round(roll, 2),
                       e_mm=[round(float(v)*1000, 4) for v in e[:2]], true_e_mm=[round(float(v)*1000, 4) for v in true_e[:2]],
                       err_G_mm=[round(float(v)*1000, 4) for v in err[:2]],
                       err_hub_mm=[round(float(v)*1000, 4) for v in (Rh.T@RG@err)[:2]],
                       line_tilt_mrad=diag.get("tilt_mrad"), line_gap_mm=diag.get("hub_gap_mm"),
                       one_sided=diag.get("one_sided"), pilot_edges_mm=diag.get("pilot_edges_mm"),
                       bore_edges_mm=diag.get("bore_edges_mm"), pilot_chord_mm=diag.get("pilot_chord_mm"),
                       edge_hits=self._edge_hits(real, diag))
        real.follow(*self.grip_frame(), beam_on=False)

    @staticmethod
    def _edge_hits(real, diag):
        """파일럿 경계 바로 안(−0.2 mm)·밖(+0.2 mm) 점이 맞은 충돌 형상 이름(선마다, 양 끝)."""
        out = []
        for k, edges in enumerate(diag.get("pilot_edges_mm") or []):
            sk = real.last[k][0]*1000
            paths = real.last_paths[k]
            row = []
            for j, edge in enumerate(edges):
                sgn = 1. if j == 0 else -1.                      # 안쪽 방향
                pick = []
                for dlt in (.2*sgn, -.2*sgn):
                    i = int(np.argmin(np.abs(sk-(edge+dlt))))
                    pth = paths[i]
                    pick.append(None if pth is None else str(pth).split("/")[-1])
                row.append(pick)
            out.append(row)
        return out

    def stud_align(self, R_t, o, p_G):
        """스터드 위상(2026-12-01): 허브 34 mm 앞에서 손목 D405로 볼트 구멍 너머 스터드 끝을 보고 휠을 허브 축 둘레로 돌린다.
        허브 중심·축·거리는 그 자리 레이저 상대 측정(relative_align), 스터드 패턴은 설계값. 허브는 브레이크로 고정이지만
        스터드 각도는 모른다고 보고(그냥 집음) 0°에서 안 보이면 한 방향 탐색(STUD_SWEEP_*)으로 찾고, 못 찾으면 StopSide('stud').
        찾으면 측정 → 돌림 → 다시 찍어 STUD_DONE_DEG 안이면 끝(최대 2번).
        34 mm에서 스터드 끝은 휠 면 4 mm 뒤라 돌려도 닿지 않는다. 돌린 뒤 그리퍼 안 휠을 레이저로 다시 잰다.
        (120 mm에서 찍는 안은 뺐다: 허브 중심을 설계값으로 둬야 해 2 mm 어긋남이 위상 2°로 보였다, 3회 중 2바퀴 오측정.)
        반환 (R_t, o, p_G)."""
        wrist, real = self.env.wrist[self.label], self.env.laser[self.label]
        self.stud_status = dict(active=True, t=self.env.t, text="Stud phase (D405): measuring")

        def rotate(deg, axis_w):
            nonlocal R_t, o, p_G
            gap = self.laser_hub_gap()
            if gap is None or gap < STUD_ROTATE_MIN_GAP:
                # 안전장치: 스터드 끝이 볼트 구멍 안이면(또는 틈을 못 재면) 돌리지 않고 멈춘다
                self.stud_status.update(active=False, t=self.env.t, text="Stud phase (D405): studs in bolt holes\n"
                                        "rotation refused, stopped")
                self.event("stud_rotate_refused", rotate_deg=round(float(deg), 3),
                           hub_gap_mm=None if gap is None else round(gap*1000, 2), min_gap_mm=STUD_ROTATE_MIN_GAP*1000)
                raise StopSide("stud phase rotation refused: hub gap %s mm < %.0f mm (studs in bolt holes)"
                               % ("?" if gap is None else "%.1f" % (gap*1000), STUD_ROTATE_MIN_GAP*1000), "stud")
            R_new = S.rot(axis_w, deg)@R_t
            o_new = o+R_t@p_G-R_new@p_G                       # 휠 중심 그대로
            yield from self.move_joints(self.solve(R_new, o_new, self.q[:6]), scale=STUD_ROT_SPEED)
            yield from self.wait(.15)
            R_t, o = R_new, o_new
            R_GW, p_GW = self.laser_measure()                  # 돌리는 동안 밀렸는지 다시 잰다
            self.wheel_RG, self.wheel_pG = np.asarray(R_GW, float), np.asarray(p_GW, float)
            p_G = self.wheel_pG

        def shoot(tag):
            RG, oG = self.grip_frame()
            real.follow(RG, oG, beam_on=True)
            e, diag = real.measure_relative(RG, oG)           # 그 자리의 허브 중심·축·거리(레이저)
            if e is None:
                return None, None
            k = np.array(diag["tilt_mrad"], float)/1000
            n_h = np.array([k[0], k[1], 1.])
            n_h /= np.linalg.norm(n_h)
            gap = float(np.median(diag["hub_gap_mm"]))/1000
            shot = yield from wrist.capture_frames(RG, oG, hold=self.command)
            meas = yield from self._save_hub_shot(shot, e, n_h, gap, tag=tag)
            r_mm = getattr(self, "last_stud_diag", {}).get("r_mm")
            if meas is not None and gap > STUD_R_CHECK_GAP and r_mm is not None and r_mm > STUD_R_MAX_MM:
                # 짧은 호로 맞춘 거울 답일 수 있다 → 못 찾음으로 보고 탐색(더 잘 보이는 자리에서 다시 잰다)
                self.event("stud_reject", tag=tag, phase_meas_deg=round(meas, 3), r_mm=r_mm, why="fit radius too large")
                meas = None
            return meas, RG@n_h
        n_shots, searched = 0, 0.

        def sweep(targets=None, final=True):
            """한 방향 탐색(2026-12-03): 지금 자리에서 안 보이면 −END로 한 번 돌리고, 그 뒤로는 +쪽으로만 STEP씩 옮겨 찍는다.
            0° 근처(±STEP/2 안)는 처음에 이미 봤으니 건너뛴다. 되짚는 회전이 없어 최악 회전량이 가장 작다.
            넓은 슈·아래 끝 손가락(−60°)이라 ±38°(끝 자리 + 미세 보정)까지 돌려도 휠하우스 라이너(−9.9° 위)에 안 닿는다.
            targets: 찍을 자리(처음 자리 기준 °, 순서대로). final이면 끝까지 못 찾을 때 처음 자리로 돌린 뒤
            StopSide('stud')(실제 셀에는 정답 각도가 없으니 꽂지 않는다), 아니면 (None, None)을 돌려준다."""
            nonlocal n_shots, searched
            ax_s = self.grip_frame()[0][:, 2]
            if targets is None:
                n_pos = int(round(STUD_SWEEP_END/STUD_SWEEP_STEP))
                targets = [k*STUD_SWEEP_STEP for k in range(-n_pos, n_pos+1) if abs(k*STUD_SWEEP_STEP) > STUD_SWEEP_STEP/2]
            m, a = None, None
            for target in targets:
                self.stud_status.update(t=self.env.t, text="Stud phase (D405): not visible\nsweeping one way, rotate to %+.0f deg"
                                        % target)
                yield from rotate(target-searched, ax_s)
                searched = target
                m, a = yield from shoot(f"s{n_shots}")
                n_shots += 1
                if m is not None:
                    break
            self.event("stud_search", found=m is not None, searched_deg=searched, shots=n_shots, mode="one_way",
                       targets_deg=targets)
            if m is None and not final:
                return None, None
            if m is None:
                if searched:
                    yield from rotate(-searched, ax_s)
                    searched = 0.
                self.stud_status.update(active=False, t=self.env.t, text="Stud phase (D405): NOT FOUND\nstopped (no insert)")
                self.event("stud_phase", found=False, shots=n_shots)
                raise StopSide("stud phase not found after one-way sweep %+.0f..%+.0f deg"
                               % (-STUD_SWEEP_END, STUD_SWEEP_END), "stud")
            return m, a

        meas, axis_w = yield from shoot("s0")
        n_shots = 1
        if meas is None:
            meas, axis_w = yield from sweep()
        hist = [meas]                                         # 창 글자: 처음 잰 값 → 돌린 뒤 잰 값(D405 측정값만)

        def seq():
            return " -> ".join("%.2f" % abs(m) for m in hist)
        first = meas
        fixes, resweeps = 0, 0
        while abs(meas) > STUD_DONE_DEG and fixes < 2:
            self.stud_status.update(t=self.env.t, text="Stud phase (D405): %s deg\nrotating %+.2f deg (done <= %.2f)"
                                    % (seq(), -meas, STUD_DONE_DEG))
            yield from rotate(-meas, axis_w)
            m2, a2 = yield from shoot(f"s{n_shots}")
            n_shots += 1
            tol_pred = max(STUD_PRED_TOL_DEG, STUD_PRED_TOL_FRAC*abs(meas))
            if m2 is None or abs(m2) > tol_pred:
                # 예측과 다름(2026-12-03 통합 셀 FL: 거울 답 −5.25°로 반대로 돌려 5.5 → 10.7°, 다시 찍으니 안 보였는데 그대로 꽂아 걸림):
                # −m 돌렸으면 0 근처가 보여야 한다. 안 보이거나 크게 벗어나면 앞 측정을 믿지 않는다 → 돌린 만큼 되돌리고
                # 한 번만 다시 탐색한다. 두 번째도 이러면 멈춘다(꽂지 않음)
                yield from rotate(meas, axis_w)
                self.event("stud_unconfirmed", undo_deg=round(meas, 3), resweep=resweeps+1,
                           after_deg=None if m2 is None else round(m2, 3), tol_deg=round(tol_pred, 2))
                if resweeps >= 1:
                    self.stud_status.update(active=False, t=self.env.t, text="Stud phase (D405): lost after rotation\nstopped")
                    self.event("stud_phase", found=False, shots=n_shots, lost_after_rotation=True)
                    raise StopSide("stud lost after phase rotation (measurement not confirmed)", "stud")
                resweeps += 1
                # 그 자리에서는 스터드가 보였으니(측정만 틀림) 가까이 있다: 반 칸(±STEP/2) 비켜 다른 시점에서 먼저 보고,
                # 그래도 없으면 전체 한 방향 탐색
                h = STUD_SWEEP_STEP/2
                meas, axis_w = yield from sweep([searched-h, searched+h], final=False)
                if meas is None:
                    meas, axis_w = yield from sweep()
                hist.append(meas)
                fixes = 0
                continue
            meas, axis_w = m2, a2
            hist.append(meas)
            fixes += 1
        if abs(meas) > STUD_FINAL_MAX_DEG:
            self.stud_status.update(active=False, t=self.env.t, text="Stud phase (D405): %s deg\nnot converged, stopped" % seq())
            self.event("stud_phase", found=True, converged=False, first_deg=round(first, 3), final_deg=round(meas, 3),
                       shots=n_shots, true_after_deg=round(float(self.phase_error()), 3))
            raise StopSide("stud phase not converged (%.2f deg > %.2f)" % (abs(meas), STUD_FINAL_MAX_DEG), "stud")
        self.stud_status.update(active=False, t=self.env.t, text="Stud phase (D405): %s deg\nCOMPLETE (done <= %.2f deg%s)"
                                % (seq(), STUD_DONE_DEG, (", searched %+.0f" % searched) if searched else
                                   (", no rotation" if len(hist) == 1 else "")))
        self.event("stud_phase", found=True, first_deg=round(first, 3), final_deg=round(meas, 3), shots=n_shots, searched_deg=searched,
                   true_after_deg=round(float(self.phase_error()), 3))
        return R_t, o, p_G

    def _save_hub_shot(self, shot, e=None, n_h=None, gap=None, tag=""):
        """허브 앞 D405 영상 → 스터드 위상(측정값) 반환(generator: 계산은 비전 서비스, 기다리는 동안 제자리).
        평가용으로 실제 스터드 끝 자리를 영상에 찍어 둔다(정답은 그림·기록에만)."""
        st = self.station
        if shot is None:
            self.event("hub_shot", ok=False)
            return None
        import cv2
        from common.mount.vision.wrist_estimate import USD_FROM_OPTICAL
        rgb, depth, k, R_cam, p_cam = shot
        img = np.ascontiguousarray(np.asarray(rgb)[..., 2::-1]).copy()
        R = R_cam@USD_FROM_OPTICAL

        def px(pw):
            pc = R.T@(np.asarray(pw)-p_cam)
            if pc[2] <= 0:
                return None
            u = k@(pc/pc[2])
            return int(round(u[0])), int(round(u[1]))
        Rh, oh = self.pose(st.hub_path)
        tips = []
        for i in range(5):
            s_loc = self._stud_local(st, i)
            tip = oh+Rh@np.array([s_loc[0], s_loc[1], P.OFFSET+.030])   # 허브 면(OFFSET) + 스터드 돌출 30 mm
            q = px(tip)
            if q is not None:
                cv2.circle(img, q, 8, (0, 0, 255), 2)
                tips.append((q, float((R.T@(tip-p_cam))[2])))
        base = str(self.env.out/f"hub_{st.name}{'_'+tag if tag else ''}")
        np.save(base+"_depth.npy", np.asarray(depth, np.float32))
        cv2.imwrite(base+"_rgb.png", np.ascontiguousarray(np.asarray(rgb)[..., 2::-1]))
        cv2.imwrite(base+"_marked.png", img)
        d = np.asarray(depth, np.float32)
        ok = np.isfinite(d) & (d > .05) & (d < 1.)
        lo, hi = (np.percentile(d[ok], 2), np.percentile(d[ok], 98)) if ok.any() else (.1, .5)
        u8 = (255*(1-np.clip((np.nan_to_num(d, nan=hi)-lo)/max(hi-lo, 1e-3), 0, 1))).astype(np.uint8)
        dimg = cv2.applyColorMap(u8, cv2.COLORMAP_JET)
        for q, _ in tips:
            cv2.circle(dimg, q, 8, (255, 255, 255), 2)
        cv2.imwrite(base+"_depth.png", dimg)
        # 스터드 끝 자리의 깊이 vs 실제 스터드 끝까지 거리(보이면 같다, 가려지면 더 가깝다)
        seen = []
        for (u, v), z in tips:
            if 0 <= v < d.shape[0] and 0 <= u < d.shape[1]:
                seen.append([round(float(d[v, u])*1000, 1), round(z*1000, 1)])
        meas, sdiag = None, {}
        if e is not None:
            from services.vision.vision_service import client as vision
            RG, oG = self.grip_frame()
            studs = [self._stud_local(st, i) for i in range(5)]          # 설계 스터드 패턴(허브 프레임)
            arrays = dict(depth=depth, k=k, R_cam=R_cam, p_cam=p_cam, RG=RG, oG=oG, R_GW=self.wheel_RG,
                          p_GW=self.wheel_pG, e_G=e, n_G=n_h, studs=np.asarray(studs, float))
            req = vision.call("mount_stud", arrays, {"gap": float(gap)}, robot="mount_%s" % self.label)
            try:
                out = yield from vision.wait(req, hold=self.command)
                meas, sdiag = out["meas"], out["diag"]
            except RuntimeError as error:                                 # 계산 실패 = 스터드를 못 본 것과 같게
                meas, sdiag = None, {"vision_error": str(error)}
        self.last_stud_diag = dict(sdiag)
        true = float(self.phase_error())                                  # 평가용 정답
        self.event("hub_shot", ok=True, image=base+"_marked.png", depth_range_mm=[round(lo*1000), round(hi*1000)],
                   stud_depth_vs_true_mm=seen, phase_meas_deg=None if meas is None else round(meas, 3),
                   phase_true_deg=round(true, 3),
                   phase_err_of_meas_deg=None if meas is None else round((meas-true+36.) % 72.-36., 3), **sdiag)
        return meas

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
