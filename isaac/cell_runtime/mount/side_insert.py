"""MountSide 힘 제어 압입·안착 판정·걸림 재시도 단계 (isaac/cell_runtime/mount/mount_control.py에서 나눔, 2026-11-30).

메서드는 MountSide(side.py)의 self 상태를 그대로 쓴다. 따로 쓰지 않는다.
"""
from .control_base import *  # noqa: F401,F403
from .control_base import Rotation_vec, StopSide, register  # noqa: F401


class InsertSteps:
    def force_insert(self, R_G, o_start, axis, v, expect):
        """Admittance insertion on the flange F/T sensor (145 N set point, 25 N/mm lateral, seat = >= 90 % force
        and < 0.02 mm in 0.3 s, then the press force is ramped down). 240 Hz loop in the robot controller."""
        FAST = self.prof.fast
        c = getattr(self, "cfg", {})                       # per-robot overrides (benches run variants side by side)
        Kl, Fset = c.get("Kl", P.LATERAL_COMPLIANCE), c.get("Fset", P.PRESS_FORCE)
        z_slow, z_rate, z_dead = c.get("pilot_slow", PILOT_SLOW), c.get("pilot_lat_rate", PILOT_LAT_RATE), \
            c.get("pilot_deadband", PILOT_DEADBAND)
        lat_rate, lat_dead, lat_on = c.get("lat_rate", .0005), c.get("lat_deadband", 10.), c.get("lat_contact_n", LAT_CONTACT_N)
        zone = c.get("pilot_zone", PILOT_ZONE)
        v = v*c.get("v_scale", 1.)
        st = dict(s=0., lat=np.zeros(3), Ff=np.zeros(3), f_ax=0., q_prev=self.q[:6].copy())
        tare = self.ft_world()
        sub_n = int(self.env.HZ/60)
        still_n = int(P.SEAT_STILL[0]*60)
        gaps, seated = [], False

        def cycle(setpoint):
            F = -(self.ft_world()-tare)
            st["Ff"] = st["Ff"]+(F-st["Ff"])*.15
            f_ax = float(st["Ff"]@axis)
            st["f_ax"] = f_ax
            f_lat = st["Ff"]-f_ax*axis
            left = expect-st["s"]                          # travel to the seat known from vision
            self.ins_left_mm = max(left, 0.)*1000          # 화면 표시용
            in_pilot = zone[0] < left < zone[1]
            n_lat = np.linalg.norm(f_lat)
            dead, rate = (z_dead, z_rate) if in_pilot else (lat_dead, lat_rate)
            f_lat = f_lat*max(n_lat-dead, 0.)/n_lat if n_lat > 1e-9 else f_lat
            slow = z_slow if in_pilot else 1.
            err = float(np.clip(1-f_ax/setpoint, -.5, 1.))
            if f_ax > SEAT_CONTACT*setpoint and left < SEAT_NEAR:
                # on the seat (servo-press force hold): low gain, and no motion inside the force band. At the approach
                # gain the loop ran a limit cycle against the seated wheel (2026-11-30 FL/FR: command +-0.3-0.5 mm,
                # 72-170 N, wheel still within 3 um), so the 0.02 mm stillness check passed only by chance.
                slow *= SEAT_GAIN
                err = 0. if abs(err) < SEAT_BAND else err
            # 시작점보다 바깥으로는 빼지 않는다(2026-11-30 RL: 닿지 않았는데 +233 N이 읽혀 147 mm를 빼냈다)
            st["s"] = max(st["s"]+v*slow/60*err, 0.)
            # lateral admittance only once the wheel is in contact: without contact the F/T read 4-11 N sideways
            # (tare offset after the 100 mm/s approach) and moved the wheel 0.3 mm off the axis before the pilot,
            # which jammed the bore chamfer on the pilot at 9 mm (fx_dins FR, contact Web_255MSCh | PilotTip)
            if f_ax > lat_on:
                goal = np.clip(f_lat/Kl, -.005, .005)
                st["lat"] = st["lat"]+np.clip(goal-st["lat"], -rate/60, rate/60)
            o = o_start-axis*st["s"]+st["lat"]
            q_next = self.solve(R_G, o, st["q_prev"])
            for j in range(1, sub_n+1):
                self.q[:6] = st["q_prev"]+(q_next-st["q_prev"])*j/sub_n
                self.command()
                yield
            st["q_prev"] = q_next
            st["o"] = o
            if hasattr(self, "ins_log"):
                rel, tilt = self.seat()
                top = sorted(getattr(self, "now_contacts", {}).items(), key=lambda kv: -kv[1][0])[:4]
                jf = np.asarray(self.av.get_link_incoming_joint_force()[0], float)
                links = list(self.av.shared_metatype.link_names)
                jaw_f = {n: [round(float(v), 1) for v in jf[links.index(n)][:3]] for n in ("JawR", "JawL", "JawB")
                         if n in links}
                self.ins_log.append(dict(t=round(self.env.t, 4), s=round(st["s"]*1000, 4), jaw_f=jaw_f,
                                         enc=round(float(self.fk(np.asarray(self.av.get_dof_positions()[0][:6], float))[1]@axis)*1000, 4),
                                         gap=round(float(rel[2])*1000, 3),
                                         rad=round(float(np.hypot(rel[0], rel[1]))*1000, 3), tilt=round(float(tilt), 3),
                                         f_ax=round(f_ax, 1), f_lat=[round(float(v), 1) for v in (st["Ff"]-f_ax*axis)],
                                         lat=[round(float(v)*1000, 3) for v in st["lat"]], top=top))

        for _ in range(int(15.*60)):
            yield from cycle(Fset)
            # flange position from the joint encoders (robot side), not the wheel gap
            q_enc = np.asarray(self.av.get_dof_positions()[0][:6], float)
            gaps.append(float(self.fk(q_enc)[1]@axis))
            if st["f_ax"] >= P.SEAT_FORCE_RATIO*Fset and len(gaps) > still_n:   # 진단: 힘 조건일 때 가장 작은 흔들림 폭
                span = max(gaps[-still_n:])-min(gaps[-still_n:])
                st["still_min"] = min(st.get("still_min", 1.), span)
                st["still_last"] = span
            if (st["f_ax"] >= P.SEAT_FORCE_RATIO*Fset and len(gaps) > still_n
                    and max(gaps[-still_n:])-min(gaps[-still_n:]) < P.SEAT_STILL[1]):
                # stopping well short of the travel known from vision under full force is a jam, not a seat
                seated = st["s"] >= expect-.003
                break
        top = sorted(getattr(self, "now_contacts", {}).items(), key=lambda kv: -kv[1][0])[:10]
        self.event("force_insert_end", seated=seated, car_mm_yaw=self.env.car_offset_mm(), expected_mm=round(expect*1000, 2), contacts_N_sepmm=top,
                   travel_mm=round(st["s"]*1000, 2), lateral_mm=[round(float(x)*1000, 3) for x in st["lat"]],
                   f_axial_N=round(st["f_ax"], 1),
                   still_min_mm=round(st.get("still_min", -1.)*1000, 4), still_last_mm=round(st.get("still_last", -1.)*1000, 4))
        if seated:
            for _ in range(int((.4 if FAST else .6)*60)):
                yield from cycle(c.get("relief_N", max(RELEASE_PRESS, P.RELEASE_FORCE)))
            self.event("press_relieved", f_axial_N=round(st["f_ax"], 1))
        self.stopped_at = st["o"]
        self.seated = seated
        if hasattr(self, "ins_log"):
            (self.env.out/f"insert_log_{self.station.name}.json").write_text(json.dumps(self.ins_log))

    def hold_press(self, R_G, o_start, axis, force, seconds, v=.010, s_max=.002):
        """Axial force control only (no lateral): keep pressing the wheel on the hub with `force` N for `seconds`
        while something else happens (jaws opening). Travel limited to s_max past o_start, so once the shoes are
        off the tire the flange cannot run on toward the car."""
        st = dict(s=0., Ff=np.zeros(3), q_prev=self.q[:6].copy())
        tare = getattr(self, "tare_free", None)
        if tare is None:
            tare = np.zeros(3)
        sub_n = int(self.env.HZ/60)
        f_log = []
        for _ in range(int(seconds*60)):
            F = -(self.ft_world()-tare)
            st["Ff"] = st["Ff"]+(F-st["Ff"])*.15
            f_ax = float(st["Ff"]@axis)
            f_log.append(f_ax)
            st["s"] = float(np.clip(st["s"]+v/60*float(np.clip(1-f_ax/force, -.5, 1.)), -.002, s_max))
            o = o_start-axis*st["s"]
            q_next = self.solve(R_G, o, st["q_prev"])
            for j in range(1, sub_n+1):
                self.q[:6] = st["q_prev"]+(q_next-st["q_prev"])*j/sub_n
                self.command()
                yield
            st["q_prev"] = q_next
        self.stopped_at = o_start-axis*st["s"]
        self.hold_log = dict(f_first=round(f_log[0], 1) if f_log else 0., f_last=round(f_log[-1], 1) if f_log else 0.,
                             travel_mm=round(st["s"]*1000, 2))

    def spiral_search(self, R_G, o_jam, axis, force=None, r_max=None, step=None, dwell=None):
        """Jam at the pilot without vision: relieve 0.5 mm, then keep `force` N axially while the flange moves on an
        Archimedean spiral in the hub plane (0.03 -> r_max mm). The wheel drops into the pilot where the offset is
        right: the flange (joint encoders) advances > 1 mm -> found. Returns the lateral offset found or None."""
        c = getattr(self, "cfg", {})
        force = force or c.get("search_force", 60.)
        r_max = r_max or c.get("search_r_max", .0004)
        step = step or c.get("search_pitch", .000045)
        dwell = dwell or int(c.get("search_dwell", 4))
        e1 = np.cross(axis, [0., 0., 1.])
        e1 = e1/np.linalg.norm(e1)
        e2 = np.cross(axis, e1)
        tare = getattr(self, "tare_free", np.zeros(3))
        o_base = np.asarray(o_jam)+axis*.0005
        q_enc = np.asarray(self.av.get_dof_positions()[0][:6], float)
        x0 = float(self.fk(q_enc)[1]@axis)
        st = dict(s=0., Ff=np.zeros(3), q_prev=self.q[:6].copy())
        sub_n = int(self.env.HZ/60)
        th = 0.
        while True:
            r = .00003+step*th/(2*np.pi)
            if r > r_max:
                self.event("search_end", found=False)
                return None
            lat = r*(np.cos(th)*e1+np.sin(th)*e2)
            for _ in range(dwell):
                F = -(self.ft_world()-tare)
                st["Ff"] = st["Ff"]+(F-st["Ff"])*.15
                f_ax = float(st["Ff"]@axis)
                st["s"] = float(np.clip(st["s"]+.010/60*float(np.clip(1-f_ax/force, -.5, 1.)), -.002, .004))
                o = o_base-axis*st["s"]+lat
                q_next = self.solve(R_G, o, st["q_prev"])
                for j in range(1, sub_n+1):
                    self.q[:6] = st["q_prev"]+(q_next-st["q_prev"])*j/sub_n
                    self.command()
                    yield
                st["q_prev"] = q_next
                q_enc = np.asarray(self.av.get_dof_positions()[0][:6], float)
                if x0-float(self.fk(q_enc)[1]@axis) > .001:   # moved 1 mm toward the hub: in the pilot
                    self.stopped_at = o
                    self.event("search_end", found=True, lat_mm=[round(float(v)*1000, 3) for v in lat],
                               r_mm=round(r*1000, 3))
                    return lat
            th += c.get("search_dtheta", .6)

    def _stud_local(self, st, i):
        """Stud position in the hub frame from the authored USD (static offset under the hub body)."""
        key = (st.hub_path, i)
        cache = self.env.__dict__.setdefault("_stud", {})
        if key not in cache:
            xc = UsdGeom.XformCache()
            mh = xc.GetLocalToWorldTransform(self.env.stage.GetPrimAtPath(st.hub_path))
            ms = xc.GetLocalToWorldTransform(self.env.stage.GetPrimAtPath(f"{st.hub_path}/Stud_{i}"))
            rel = ms*mh.GetInverse()
            cache[key] = np.array(rel.ExtractTranslation())
        return cache[key]

    def pilot_offset(self, value):
        """Contact offset of the hub pilot colliders: small while inserting (0.1 mm: the 0.35 mm offset, 4x the
        0.08 mm radial clearance, made the pad stick to the pilot at 9 mm), larger once seated (0.1 mm let the
        hanging wheel jitter off the pilot after the robot left, bench lip_t E0)."""
        if value is None:
            return
        hub = self.env.stage.GetPrimAtPath(self.station.hub_path)
        for prim in Usd.PrimRange(hub):
            if "Pilot" in prim.GetName() and prim.HasAPI(PhysxSchema.PhysxCollisionAPI):
                PhysxSchema.PhysxCollisionAPI(prim).GetContactOffsetAttr().Set(float(value))

    def laser_search(self, RG_t, axis, o_seat0, stop):
        """레이저로 찾으며 다가가기(2026-12-01, AMR 도킹 오차): 지금 자리(설계 틈 SEARCH_GAP)에서 레이저로 파일럿 끝을 찾는다.
        보이면 레이저가 잰 휠–허브 틈으로 APPROACH_GAP 자리까지 옮기고, 안 보이면 SEARCH_STEP씩 들어가며 다시 잰다
        (설계 틈 SEARCH_MIN_GAP까지, 힘 감시). 스터드 끝은 허브 면에서 30 mm라 잰 틈 34 mm 자리는 어디서도 닿지 않는다.
        반환: 찾았으면 True(self.stopped_at = 측정 자리)."""
        real = self.env.laser[self.label]
        o = np.asarray(self.stopped_at, float)
        found = None
        for k in range(40):
            RG, oG = self.grip_frame()
            real.follow(RG, oG, beam_on=True)
            yield from self.wait(.05)
            e, diag = real.measure_relative(RG, oG)
            design_gap = float((o-o_seat0)@axis)
            rel, _ = self.seat()                                  # 평가용 정답(기록만)
            self.event("laser_search", step=k, design_gap_mm=round(design_gap*1000, 2), found=e is not None,
                       hub_gap_mm=None if e is None else diag.get("hub_gap_mm"), true_gap_mm=round(float(rel[2])*1000, 2),
                       reason=None if e is not None else diag.get("reason"))
            if e is not None:
                found = float(np.median(diag["hub_gap_mm"]))/1000
                break
            if design_gap-SEARCH_STEP < SEARCH_MIN_GAP:
                break
            o_new = o-axis*SEARCH_STEP
            yield from self.move_line(RG_t, o, o_new, .010, stop=stop)
            o = np.asarray(self.stopped_at, float)
            if float(np.linalg.norm(o-o_new)) > .001:            # 힘으로 멈춤
                self.event("laser_search_force", design_gap_mm=round(float((o-o_seat0)@axis)*1000, 2))
                break
        if found is None:
            real.follow(*self.grip_frame(), beam_on=False)
            self.event("laser_search_failed")
            return False
        # 창 표시용: 로봇 자세·설계값 어림 틈과 레이저가 잰 틈의 차이(isaac/cell_runtime/mount/sensors.py가 남은 거리 표시에 더함)
        try:
            RG, oG = self.grip_frame()
            Rh, oh = self.hub_pose()
            self.gap_corr = found-float((oG+RG@np.asarray(getattr(self, "wheel_pG", np.zeros(3)), float)-oh)@Rh[:, 2])
        except Exception:
            self.gap_corr = None
        o_meas = o-axis*(found-APPROACH_GAP)
        yield from self.move_line(RG_t, o, o_meas, .010, stop=stop)
        yield from self.wait(.1)
        rel, _ = self.seat()
        self.event("laser_search_done", measured_gap_mm=round(found*1000, 2), moved_mm=round((found-APPROACH_GAP)*1000, 2),
                   true_gap_after_mm=round(float(rel[2])*1000, 2))
        return True

    def back_to_stud_gap(self, RG_t, o, axis):
        """걸림 마지막 재시도(2026-12-04, 다시 누르기 JAM_PRESS_RETRIES번 뒤): 스터드 위상을 다시 찾기 전에 레이저로 잰 틈이 APPROACH_GAP이 될 때까지 축 방향으로
        뺀다(휠은 슈 안 타이어가 늘어나 플랜지보다 덜 따라오니 재고 다시 뺀다). 플랜지는 RESTUD_BACK_MAX까지만.
        스터드 끝 앞(STUD_ROTATE_MIN_GAP)까지 못 빼면 돌리지 않고 멈춘다. 반환: 물러난 그리퍼 원점."""
        o = np.asarray(o, float)
        backed = 0.
        gap = self.laser_hub_gap()
        while (gap is None or gap < APPROACH_GAP-.0005) and backed < RESTUD_BACK_MAX-1e-9:
            step = .004 if gap is None else float(np.clip(APPROACH_GAP-gap+.0005, .001, .006))
            step = min(step, RESTUD_BACK_MAX-backed)
            yield from self.move_line(RG_t, o, o+axis*step, .010)
            o, backed = o+axis*step, backed+step
            yield from self.wait(.1)
            gap = self.laser_hub_gap()
        self.event("jam_restud_back", backed_mm=round(backed*1000, 1),
                   hub_gap_mm=None if gap is None else round(gap*1000, 2))
        if gap is None or gap < STUD_ROTATE_MIN_GAP:
            raise StopSide("jam retry: could not back off to the stud phase gap (%s mm)"
                           % ("?" if gap is None else "%.1f" % (gap*1000)), "jam")
        return o

    def insert(self):
        """허브 앞 압입 전체: 120 mm → 설계 틈 58 mm까지 직선 접근(힘 감시) → laser_search(5 mm씩, 잰 틈 34 mm에 섬) →
        relative_align(휠–허브 상대 옆·기울기 보정, 그 안에서 stud_align 스터드 위상) → force_insert(순응 압입·안착 판정).
        걸리면 스터드에 걸친 채 물러나 다시 재고 최대 2회 재시도한다."""
        FAST = self.prof.fast
        st = self.station
        self.phase = "insert"
        if os.environ.get("MOUNT_INS_LOG") == "1":       # position/force log only (no contact reports)
            self.ins_log = []
        if os.environ.get("MOUNT_DIAG_INSERT") == "1":
            # contact reports from insertion start only (switching them on from the start changed the outcome)
            # 그리퍼·팔 끝도(진단: 바퀴·타이어 접촉이 없는데 힘센서에 −230 N이 걸린 후륜, 2026-11-30)
            grip = [self.prefix+p for p in ("/Tool", "/JawR", "/JawL", "/JawB", "/Arm/link6", "/Arm/link5")]
            for path in (st.wheel, st.tire, *grip):
                if not self.env.stage.GetPrimAtPath(path):
                    continue
                api = PhysxSchema.PhysxContactReportAPI.Apply(self.env.stage.GetPrimAtPath(path))
                api.CreateThresholdAttr(0.)
                api.CreateReportPairsRel().ClearTargets(True)   # all pairs again (Cell hub_reports=False limits them)
            self.env.diag = True
            self.ins_log = []
        self.pilot_offset(PILOT_CO_INSERT)               # 0.1 mm while inserting, 0.35 mm again once seated
        Rh, oh = self.hub_pose()
        axis = Rh[:, 2]
        self.oh, self.axis = oh, axis
        self.rcc_lock(False)
        if self.rcc:
            # the released unit settles a little off centre (preload error, 0.19 mm for 5 N): read its slide
            # sensors and move the flange back by that much so the wheel is on the taught line again
            yield from self.wait(.3)
            x = np.asarray(self.av.get_dof_positions()[0], float)
            Rf, _ = self.pose(self.prefix+"/Arm/link6")
            shift = -(Rf[:, 0]*x[self.rcc[0]]+Rf[:, 1]*x[self.rcc[1]])
            self.oG_t = self.oG_t+shift
            yield from self.move_joints(self.solve(self.RG_t, self.oG_t, self.q[:6]), scale=.2)
            yield from self.wait(.2)
            x2 = np.asarray(self.av.get_dof_positions()[0], float)
            rel, _ = self.seat()
            self.event("rcc_recentred", slide_mm=[round(float(x[i])*1000, 3) for i in self.rcc],
                       after_mm=[round(float(x2[i])*1000, 3) for i in self.rcc],
                       radial_mm=round(float(np.hypot(rel[0], rel[1]))*1000, 3))
        RG_t, oG_t, gap_pre = self.RG_t, self.oG_t, self.gap_pre
        laser_on = getattr(self.env, "laser", None) is not None
        # 레이저 상대 측정 위치(설계값 기준). 실제 레이저면 설계값으로는 SEARCH_GAP까지만 가고 레이저로 찾으며 다가간다(아래):
        # AMR 진입 각 1°면 허브가 축 방향으로 ±18 mm 달라져 설계 34 mm에 멈추면 스터드에 닿거나 레이저 범위 밖이었다(2026-12-01)
        near = oG_t-axis*(gap_pre-(SEARCH_GAP if laser_on else APPROACH_GAP))
        tare = self.ft_world()
        self.tare_free = tare
        # 빠른 접근 멈춤: 스터드 끝이 닿을 수 있는 곳(남은 틈 < 32 + 10 mm)에서만 400 N. 그보다 멀면 닿을 것이 없으니
        # 2배(800 N, 실제 충돌)에서만 멈춘다. 후륜에서 닿는 것 없이 −250~−300 N이 읽혀 접근이 바로 멈추고 86 mm를
        # 느린 힘 제어로 밀었다(2026-11-30, 원인 조사 중) — 그런 힘은 이벤트로 남긴다.
        flagged = {}

        o_seat0 = oG_t-axis*gap_pre                       # 측정으로 정한 안착 위치(그리퍼 원점)

        def stop():
            f = float(np.linalg.norm(self.ft_world()-tare))
            # 남은 틈: 로봇 자세(그리퍼)와 측정으로 정한 안착 위치의 축 방향 거리(2026-12-01: 휠–허브 정답 대신)
            gap = float((self.grip_frame()[1]-o_seat0)@axis)
            if f > F_STOP and gap > APPROACH_GAP+.010 and not flagged:
                flagged["f"] = f
                self.event("approach_force", force_N=round(f, 1), wheel_gap_mm=round(gap*1000, 1))
            return (f > F_STOP and gap <= APPROACH_GAP+.010) or f > 2*F_STOP
        yield from self.move_line(RG_t, oG_t, near, .100 if FAST else .020, stop=stop)
        # 계획한 측정 위치까지 왔으면(빈 공간에서 읽힌 가짜 힘으로 표시만 된 경우 포함) 레이저로 허브를 잰다. 2026-12-01: 접근 시작에
        # 아무 데도 안 닿았는데 478 N이 읽혀 측정을 건너뛰고 설계 근삿값(2 mm 어긋남)으로 밀어 9 mm에서 걸렸다
        reached = float((np.asarray(self.stopped_at)-o_seat0)@axis) > APPROACH_GAP-.002
        if laser_on and reached:
            reached = yield from self.laser_search(RG_t, axis, o_seat0, stop)
        if laser_on and reached:
            # 실제 레이저(반복 벤치 C): 스터드 직전에서 휠–허브 상대 측정 후 옆으로 맞추고 삽입
            yield from self.relative_align(RG_t, np.asarray(self.stopped_at), axis)
            # 레이저가 잰 허브(축·거리)로 바꾼다: 압입 방향 = 측정 허브 축, 남은 압입량 = 측정 휠–허브 거리
            self.stopped_at, RG_t = self.rel_o, self.RG_t
            if self.hub_gap_meas is not None:
                axis = self.axis_meas
                self.axis = axis
                self.oG_t = oG_t = self.rel_o-axis*self.hub_gap_meas+axis*gap_pre
        expect = float((np.asarray(self.stopped_at)-(oG_t-axis*gap_pre))@axis)      # travel left to the seat
        yield from self.force_insert(RG_t, np.asarray(self.stopped_at), axis, v=.020 if FAST else .010, expect=expect)
        # jam recovery: back off out of the pilot (still on the studs), measure again and press again
        for attempt in range(1, JAM_PRESS_RETRIES+2):     # 다시 누르기 JAM_PRESS_RETRIES번 + 34 mm 재탐색 1번
            if self.seated:
                break
            self.event("jam_retry", attempt=attempt)
            if SEARCH and attempt == 1:
                o_jam = np.asarray(self.stopped_at)
                gen = self.spiral_search(RG_t, o_jam, axis)
                try:
                    while True:
                        next(gen)
                        yield
                except StopIteration as fin:
                    lat = fin.value
                if lat is not None:
                    o_now = np.asarray(self.stopped_at)
                    o_seat = self.oG_t-axis*gap_pre+lat
                    yield from self.force_insert(RG_t, o_now, axis, v=.010, expect=float((o_now-o_seat)@axis))
                    continue
            if PERCEPTION == "teach" or getattr(self.env, "laser", None):
                # 센서만으로(2026-12-01: 실제 레이저도 이 길): back the flange off a fixed 16 mm (the wheel follows only part of it, the tire stretches
                # in the shoes), return to the taught axis line and press again with the travel known from the teach
                o_seat = self.oG_t-axis*gap_pre
                o_now = np.asarray(self.stopped_at)
                o_back = o_seat+axis*float((o_now-o_seat)@axis+RETRY_BACK)
                yield from self.move_line(RG_t, o_now, o_back, .010)
                yield from self.wait(.1)
                # 스터드 위상: 다시 누르기(JAM_PRESS_RETRIES번)는 다시 찾지 않는다(걸리기 전에 맞췄고, 16 mm 물러난 자리는 스터드가
                # 구멍 안이다, 2026-12-04 FL). 마지막 재시도만 스터드 끝 앞(APPROACH_GAP)까지 물러나 다시 찾는다
                restud = attempt > JAM_PRESS_RETRIES and STUD_VISION and getattr(self.env, "wrist", {}).get(self.label) is not None
                if restud and getattr(self.env, "laser", None):
                    o_back = yield from self.back_to_stud_gap(RG_t, o_back, axis)
                if getattr(self.env, "laser", None):
                    # 실제 레이저(2026-12-01): 물러난 자리에서 허브를 다시 잰다(옆·기울기·거리). 설계값으로 다시 맞추면 안 된다
                    yield from self.relative_align(RG_t, o_back, axis, stud=restud)
                    o_back, RG_t = np.asarray(self.rel_o), self.RG_t
                    if self.hub_gap_meas is not None:
                        axis = self.axis_meas
                        self.axis = axis
                        o_seat = o_back-axis*self.hub_gap_meas
                        self.oG_t = o_seat+axis*gap_pre
                    self.RG_t = RG_t
                elif LASER:                                 # measure the wheel in the gripper again (noise model)
                    gap_b = float((o_back-o_seat)@axis)+0.
                    yield from self.laser_align(passes=1, gap=gap_b)
                    o_back, o_seat = np.asarray(self.oG_t), self.oG_t-axis*gap_b
                RG_t = self.RG_t
                exp = float((o_back-o_seat)@axis)
                self.event("jam_backed", backed_mm=round(RETRY_BACK*1000, 1), expect_mm=round(exp*1000, 2),
                           restud=bool(restud))
                yield from self.force_insert(RG_t, o_back, axis, v=.010, expect=exp)
                continue
            # back off until the bore is off the pilot (tip at 12 mm): backing the flange 5 mm left the wheel at
            # 8.5-11.8 mm (the tire stretched in the shoes), still on the pilot, and it re-jammed at the same gap
            o_now = np.asarray(self.stopped_at)
            gap_back = float(self.seat()[0][2])
            backed = 0.
            while gap_back < RETRY_CLEAR and backed < RETRY_BACK_MAX-1e-9:
                yield from self.move_line(RG_t, o_now, o_now+axis*.004, .010)
                o_now, backed = o_now+axis*.004, backed+.004
                yield from self.wait(.05)
                gap_back = float(self.seat()[0][2])
            self.event("jam_backed", backed_mm=round(backed*1000, 1), gap_back_mm=round(gap_back*1000, 2))
            if gap_back < RETRY_CLEAR:
                raise StopSide(f"wheel stuck on the pilot at {gap_back*1000:.1f} mm", "jam")
            RG_t, oG_t = self.vision_target(gap_back)
            yield from self.move_joints(self.solve(RG_t, oG_t, self.q[:6]), scale=.2 if FAST else .08)
            yield from self.wait(.1)
            yield from self.force_insert(RG_t, oG_t, axis, v=.010, expect=gap_back)
        self.RG_t = RG_t
        if not self.seated:                                # still jammed after the retries: hold it, alarm
            raise StopSide("not seated after jam retries", "jam")
        yield from self.wait(.1 if FAST else .3)
        self.stop_at = np.asarray(self.stopped_at)
        self.pilot_offset(PILOT_CO_SEATED)
        self.event("inserted")


register(globals())
