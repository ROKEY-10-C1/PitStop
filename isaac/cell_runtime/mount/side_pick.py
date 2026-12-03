"""MountSide 타이어 준비·집기·허브 앞까지 옮기기 단계 (isaac/cell_runtime/mount/mount_control.py에서 나눔, 2026-11-30).

메서드는 MountSide(side.py)의 self 상태를 그대로 쓴다. 따로 쓰지 않는다.
"""
from .control_base import *  # noqa: F401,F403
from .control_base import Rotation_vec, StopSide, register  # noqa: F401


class PickSteps:
    # ================================================================== cycle steps (sequencer calls these)
    def prepare(self):
        """Empty gripper over the pick point (cycle steady state: the robot ends each cycle there)."""
        pre_pick = np.array([L.PICK_X, self.side*L.LINE_Y, L.BELT_Z+.1025+.20])
        q_pre = self.solve(S.rot((0, 0, 1), 90.), pre_pick, self.q[:6], key=self.pick_key(self.q[:6]))
        yield from self.move_joints(q_pre, scale=EMPTY_SPEED)

    def wait_tire(self, timeout=None):
        st = self.station
        self.phase = "wait_tire"
        t_end = None if timeout is None else self.env.t+timeout
        while st.phase != "pick_ready":
            if st.phase in ("feed_failed",):
                raise StopSide(f"feed {st.phase}", "feed")
            if t_end is not None and self.env.t > t_end:
                raise StopSide("tire wait timeout", "timeout")
            self.command()
            yield
        self.event("pick_ready", along_mm=round(getattr(st.zone, "along_mm", 0.), 2),
                   across_mm=round(getattr(st.zone, "across_mm", 0.), 2))

    def measure_pick(self):
        """Pick-point measurement: wheel centre and spin from the wrist D405 (WHEEL_MODE on the rendered RGB-D),
        hub stud angle from the hub design value. Generator: the camera frame arrives over a few physics steps while
        the robot holds still (2026-12-01: 통합 셀에서 정답 대신 실제 영상 측정). Sets the grip yaws for pick()."""
        self.stud_status = None                               # 스터드 위상 창 글자(side_align.stud_align)는 바퀴마다 새로
        self.gap_corr = None                                  # 남은 거리 창 표시의 레이저 보정(side_insert.laser_search)도 바퀴마다 새로
        st = self.station
        self.t0 = self.env.t
        _, _, hub_deg = self.hub_design()
        wrist = getattr(self.env, "wrist", {}).get(self.label)
        if wrist is not None:
            from types import SimpleNamespace
            from common.mount.vision.wrist_estimate import save_shot
            from services.vision.vision_service import client as vision
            RG, oG = self.grip_frame()
            shot = yield from wrist.capture_frames(RG, oG, hold=self.command)
            save_shot(shot, str(self.env.out/f"wrist_{st.name}"))
            if shot is None:
                self.event("vision_failed", reason="no frame")
                raise StopSide("wheel vision failed", "vision")
            # 휠 원점·회전각 계산은 비전 서비스(통합 모드: 인식 PC 노드). 기다리는 동안 로봇은 제자리
            req = vision.call("mount_wheel", dict(zip(("rgb", "depth", "k", "R_cam", "p_cam"), shot)),
                              robot="mount_%s" % self.label)
            try:
                out = yield from vision.wait(req, hold=self.command)
            except RuntimeError as error:
                self.event("vision_failed", reason=str(error))
                raise StopSide("wheel vision failed", "vision")
            ov = None if out["origin"] is None else np.asarray(out["origin"], float)
            sv, res = out["spin_deg"], SimpleNamespace(**out)
            if ov is None:
                self.event("vision_failed", reason=res.failure_reason)
                raise StopSide("wheel vision failed", "vision")
            Rw, ow_true = self.pose(st.wheel)                  # 평가용 정답(기록만, 제어에 안 씀)
            d_spin = (sv - degrees(atan2(Rw[1, 0], Rw[0, 0])) + 36.) % 72. - 36.
            self.event("vision_pick", err_mm=[round(float(v)*1000, 3) for v in ov-ow_true],
                       spin_err_deg=round(float(d_spin), 3), holes=int(res.detected_feature_count),
                       rmse_mm=round(float(res.pattern_rmse)*1000, 3), proc_s=round(res.processing_time, 3))
            ow, spin = np.asarray(ov, float), float(sv)
        else:
            # 카메라가 없을 때(단독 계산 시험): 교시값 또는 정답 + 잡음 모델. 통합 셀은 카메라를 쓴다(sensors.MountSensors)
            def compute(noise):
                Rw, ow = self.pose(st.wheel)
                spin = degrees(atan2(Rw[1, 0], Rw[0, 0]))
                if noise:
                    ow = ow+self.rng.normal(0, CENTER_NOISE, 3)*np.array([1, 1, 0])
                    spin += self.rng.normal(0, NOISE_DEG)
                return dict(ow=ow.tolist(), spin=float(spin))
            m = self.taught(f"{st.name}:pick" + (f":x{L.PICK_X:.3f}" if L.FLAT else ""), compute)
            ow, spin = np.array(m["ow"]), m["spin"]
            self.event("perception_model", note="no wrist camera: modelled measurement")
        # the wheel x axis ends up at (180 - g) in the knuckle frame on the left (R_mount has a 180 deg turn about
        # the hub axis) and at -g on the right, and must sit on a stud
        g = ((180. if self.side > 0 else 0.)-hub_deg) % 72.
        # the 5 holes leave 5 grip yaws; take the one with the jaws closest to across the flow (world y)
        self.yaws = sorted((spin+g+72.*k for k in range(5)), key=lambda a: abs((a-90.+90.) % 180.-90.))
        if STUD_SEARCH_DEG:
            # 스터드 찾으며 돌리기 시험(2026-12-01 사용자): 스터드 각도를 모른다고 보니 설계 위상으로 돌려 집을 이유가 없다 →
            # 조가 벨트를 가로지르게(world y) 그냥 집고, 허브 34 mm 앞 D405가 찾아 돌린다
            self.yaws = [90., -90.]
        self.ow_pick = ow
        self.pick_spin_world = spin                     # 집을 때 잰 회전각(실제 레이저가 그리퍼 기준으로 이어 씀)
        self.event("measured", wheel_spin_deg=round(spin, 3), hub_deg=round(hub_deg, 3), grip_yaw_deg=round(g, 3),
                   jaw_axis_deg=round(self.yaws[0] % 180., 2))

    def pick(self):
        FAST = self.prof.fast
        st = self.station
        ow = self.ow_pick
        self.phase = "approach"
        above = ow+np.array([0, 0, .20])
        R_pick, q_above = None, None
        for a in self.yaws[:3]:
            try:
                R_pick = S.rot((0, 0, 1), a)
                q_above = self.solve(R_pick, above, self.q[:6], key=self.pick_key(self.q[:6], closest=True))
                break
            except StopSide:
                continue
        if q_above is None:
            raise StopSide("no pick pose", "pick")
        self.R_pick, self.above = R_pick, above
        self.event("approach_plan", dq_deg=[round(float(v), 1) for v in np.degrees(q_above-self.q[:6])])
        yield from self.move_joints(q_above, scale=EMPTY_SPEED)
        self.phase = "descend"
        yield from self.move_line(R_pick, above, ow, .25 if FAST else .10)
        RG, oG = self.grip_frame()
        _, ow_now = self.pose(st.wheel)
        _, ot_now = self.pose(st.tire)
        Rf, of = self.pose(self.prefix+"/Arm/link6")
        self.event("descended", wheel_in_G_mm=[round(float(v)*1000, 1) for v in RG.T@(ow_now-oG)],
                   tire_in_G_mm=[round(float(v)*1000, 1) for v in RG.T@(ot_now-oG)],
                   link6_vs_fk_mm=round(float(np.linalg.norm(self.fk(self.q[:6])[1]-of))*1000, 2),
                   link6_vs_target_mm=round(float(np.linalg.norm(S.flange_pose(R_pick, ow)[1]-of))*1000, 2),
                   z_G_world=[round(float(v), 3) for v in RG[:, 2]], x_G_world=[round(float(v), 3) for v in RG[:, 0]])
        self.phase = "close"
        self.grip(True)
        # wait for the jaws to stop on the tread, then hold: a fixed t_close+0.2 s was enough only when the jaws
        # started near the tire (first cycle). After a release the jaws are 55 mm open, closing took 0.75 s of the
        # 1.29 s and the rear wheel was lifted 0.54 s after contact with 4-580 N (car42 RL: lifted 24 mm only)
        t_c0, last, still = self.env.t, None, 0
        while self.env.t-t_c0 < GRIP_TIMEOUT:
            jq = float(self.av.get_dof_positions()[0][self.JR])
            still = still+1 if (last is not None and abs(jq-last) < 2e-5) else 0
            last = jq
            self.command()
            yield
            if still >= 12:                               # 0.05 s without jaw motion
                break
        t_contact = self.env.t-t_c0
        yield from self.wait(GRIP_HOLD if FAST else GRIP_HOLD+.4)
        # grip check before lifting: some second-cycle grips stopped at jaw 0.33-0.35 mm with 0-8 N on the drive
        # (carNS42 RL, car1 RR; good grips 0.19-0.24 mm, 430-1760 N) and the wheel came up only 23 mm, tilted
        for attempt in range(1, 3):
            jf = float(self.av.get_dof_projected_joint_forces()[0][self.JR])
            if abs(jf) >= GRIP_MIN_N:
                break
            jq = float(self.av.get_dof_positions()[0][self.JR])
            self.event("regrip", attempt=attempt, jaw_N=round(jf, 1), jaw_mm=round(jq*1000, 2))
            self.grip(False)
            q_open = jq+.010
            while float(self.av.get_dof_positions()[0][self.JR]) < q_open:
                self.command()
                yield
            self.grip(True)
            yield from self.wait(GRIP_HOLD)
        jf = float(self.av.get_dof_projected_joint_forces()[0][self.JR])
        if abs(jf) < GRIP_MIN_N:
            raise StopSide(f"no grip force ({jf:.0f} N)", "pick")
        self.lock_bottom()
        jq = self.av.get_dof_positions()[0]
        # 넓은 슈는 원호 끝이 먼저 닿아 잡은 자리 조가 3–5 mm 벌어져 있다: 미끄럼 판정은 잡은 자리 대비 변화로
        self.jaw_q_grip = float(jq[self.JR])
        self.event("gripped", close_s=round(t_contact, 3), jaw_mm=[round(float(jq[self.JR])*1000, 2),
                                      round(float(jq[self.dofs.index("JawLSlide")])*1000, 2)],
                   bottom_mm=None if self.JB is None else round(float(jq[self.JB])*1000, 2))
        RG, oG = self.grip_frame()
        _, ow_ = self.pose(st.wheel)
        self.w_in_G0 = RG.T@(ow_-oG)
        # 그리퍼 기준 휠 회전각(측정값 + 로봇이 아는 그리퍼 자세): 실제 레이저 프로파일러는 회전각을 못 재므로 이어 쓴다
        self.spin_in_G = float(np.radians(getattr(self, "pick_spin_world", 0.)))-atan2(RG[1, 0], RG[0, 0])
        self.phase = "lift"
        self.up = ow+np.array([0, 0, .25])
        self.clear = ow+np.array([0, 0, .05])              # straight up off the belt and the next tire first
        yield from self.move_line(R_pick, ow, self.clear, .10)
        _, ow_up = self.pose(st.wheel)
        rise = float(ow_up[2]-ow[2])                       # ground truth, for the log only
        jq = float(self.av.get_dof_positions()[0][self.JR])
        jf = float(self.av.get_dof_projected_joint_forces()[0][self.JR])
        if jq-getattr(self, "jaw_q_grip", 0.) > .0015 or abs(jf) < GRIP_MIN_N:             # jaws opened or lost force: the wheel slipped out
            self.event("pick_lost", rise_mm=round(rise*1000, 1), jaw_mm=round(jq*1000, 2), jaw_N=round(jf, 1))
            raise StopSide(f"wheel slipped in the jaws after lifting (jaw {jq*1000:.1f} mm, {jf:.0f} N)", "pick")
        st.zone.picked()                                   # the next tire moves into the stop
        self.event("lifted", rise_mm=round(rise*1000, 1))

    def transfer(self, stage_only=False):
        """Pick -> wheel standing at the via point 450 mm out on the hub axis -> line in to `pre` (120 mm).
        stage_only: stop at the via point and wait there (the car may still be coming in: at 450 mm the tire stays
        outside the car's path); the next transfer() then only does the line in."""
        FAST = self.prof.fast
        st = self.station
        self.phase = "transfer"
        Rh, oh = self.hub_pose()
        axis = Rh[:, 2]
        via = oh+axis*.45
        self.pre = pre = oh+axis*.12
        if getattr(self, "staged", False):
            self.staged = False
            yield from self.move_line(self.R_mount, via, pre, .30 if FAST else .15)
            yield from self._at_hub()
            return
        q_via = self._solve_at_goal(via)
        # 1) tuck the flat wheel in to R_TUCK, 2) swing on J1 only through the -x side, 3) stand it up to the via
        d = (self.up-self.base)[:2]
        tuck = np.array([*(self.base[:2]+d/np.linalg.norm(d)*R_TUCK), self.up[2]])
        # all the way up first: pulling in has a +x part toward the next tire on the belt (fastL8)
        yield from self.move_line(self.R_pick, self.clear, self.up, .25 if FAST else .10)
        self.lifted = True                                 # above the guides: the carriage may move from here on
        yield from self.move_line(self.R_pick, self.up, tuck, .40 if FAST else .15)
        self.q_tuck = self.q[:6].copy()
        q_swing = self.q[:6].copy()
        q_swing[0] = q_via[0]
        yield from self.move_joints(q_swing, scale=SWING_SPEED if FAST else self.prof.transfer)
        self.event("swung", j1_deg=round(float(np.degrees(q_via[0])), 1))
        yield from self.move_joints(q_via, scale=self.prof.transfer)
        if stage_only:
            self.staged = True
            RG, oG = self.grip_frame()
            _, ow_ = self.pose(st.wheel)
            self.event("staged", slip_mm=round(float(np.linalg.norm(RG.T@(ow_-oG)-self.w_in_G0))*1000, 2))
            return
        yield from self.move_line(self.R_mount, via, pre, .30 if FAST else .15)
        yield from self._at_hub()

    def _solve_at_goal(self, via):
        """Joints for the standing wheel at the via point. When the carriage is about to move or moving to this wheel's
        position (base_goal, set by the plant) they are solved for the base where it will stop: the arm stands the
        wheel up during the move with joint moves only; the line in to the hub waits for the arrival."""
        goal = getattr(self, "base_goal", None)
        if goal is None:
            return self.solve(self.R_mount, via, self.q[:6], key=self.swing_key(self.q[:6]))
        here = self.base
        self.set_base(goal)
        try:
            return self.solve(self.R_mount, via, self.q[:6], key=self.swing_key(self.q[:6]))
        finally:
            self.set_base(here)

    def _at_hub(self):
        FAST = self.prof.fast
        st = self.station
        RG, oG = self.grip_frame()
        _, ow_ = self.pose(st.wheel)
        self.event("at_hub", transfer_slip_mm=round(float(np.linalg.norm(RG.T@(ow_-oG)-self.w_in_G0))*1000, 2))
        yield from self.wait(.1 if FAST else .5)


register(globals())
