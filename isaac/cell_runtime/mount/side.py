"""MountSide: 장착 로봇 한 대(RS080N + 그리퍼). 단계 생성기는 side_pick·side_align·side_insert와 이 파일에 있다
(isaac/cell_runtime/mount/mount_control.py에서 나눔, 2026-11-30).
"""
from .control_base import *  # noqa: F401,F403
from .control_base import Rotation_vec, StopSide, register  # noqa: F401
from .side_align import AlignSteps
from .side_insert import InsertSteps
from .side_pick import PickSteps


class MountSide(PickSteps, AlignSteps, InsertSteps):
    """One mount robot. Each step method is a generator (one yield per physics step); `tick()` advances the
    current program by one step and holds the last command when none is loaded."""

    def __init__(self, env, label, info, station, prof):
        self.env, self.label, self.station, self.prof = env, label, station, prof
        self.side = info["side"]
        self.prefix = info["prefix"]
        self.av = env.sim_view.create_articulation_view(info["root"])
        meta = self.av.shared_metatype
        self.dofs = list(meta.dof_names)
        self.JR = self.dofs.index("JawRSlide")
        # third finger (scene.BOTTOM): closes with the jaws at f_close, rod lock (f_lock) once gripped, opens with them
        self.JB = self.dofs.index("JawBSlide") if "JawBSlide" in self.dofs else None
        self.jb_v = P.GRIP["stroke"]/P.GRIP["t_open"]              # start open (built at tread contact)
        self.ti = list(meta.link_names).index("Tool")
        self.rcc = [self.dofs.index(n) for n in ("RCCSlideX", "RCCSlideY") if n in self.dofs]
        self.rcc_target = np.zeros(len(self.rcc))
        self.push_i = self.dofs.index("PusherSlide") if "PusherSlide" in self.dofs else None
        self.push_target = 0.
        self.q = np.array(self.av.get_dof_positions()[0], float)
        self.jaw_v = 0.
        self.ik = LulaKinematicsSolver(robot_description_path=str(K_DIR/"rmpflow/rs080n_robot_description.yaml"),
                                       urdf_path=str(K_DIR/"rs080n_onrobot_rg2.urdf"))
        self.yaw_deg = info["yaw"]
        self.set_base(info["base"])
        self.bias = dict(R=np.eye(3), p=np.zeros(3))
        self.rng = np.random.default_rng([env.seed, self.side+2])
        self.phase = "wait_tire"
        self.trace = []
        self.result = "incomplete"
        self.fail_reason = None
        self.results = {}                  # wheel name -> mounted | not_mounted | stopped: ...
        self.mounted_station = None        # station whose wheel this robot left on a hub
        self.R_mount = S.rot((1, 0, 0), -self.side*90.)@S.rot((0, 0, 1), 180. if self.side > 0 else 0.)
        self.IDX0 = np.array([0], dtype=np.int32)
        self._prog = None
        env.units.append(self)

    def shift_world(self, d):
        """The rail carriage moved the robot (and the held wheel) by d (World): the World points the current cycle
        stored (pick: above/clear/up, transfer: pre) move with it."""
        d = np.asarray(d, float)
        for name in ("above", "clear", "up", "pre"):
            if getattr(self, name, None) is not None:
                setattr(self, name, np.asarray(getattr(self, name), float)+d)

    def set_base(self, base):
        """Robot base in World (the rail cell moves it with its carriage; IK and the swing tuck follow)."""
        self.base = np.asarray(base, float)
        self.ik.set_robot_base_pose(robot_position=self.base,
                                    robot_orientation=np.array(S.quat(S.rot((0, 0, 1), self.yaw_deg))))

    @property
    def contact(self):
        return self.env.ROOT+"/CN7/Contact_"+self.station.name

    def pose(self, path):
        return self.env.pose(path)

    # ---- program runner (phase 2 sequencer loads one step at a time)
    def load(self, gen):
        self._prog = gen

    def busy(self):
        return self._prog is not None

    def tick(self):
        if self._prog is None:
            self.command()
            return
        try:
            next(self._prog)
        except StopIteration:
            self._prog = None
            self.command()

    # ---- low level
    def rcc_lock(self, locked):
        """RCC unit: locked (stiff) for transfer, released for insertion. Released, each slide's spring target
        carries the static weight hanging below it (tool, jaws, rim, tire; + the RCC body for the x slide) along
        that slide's axis, so the tool stays centred and only contact forces move it (gravity preload)."""
        if not self.rcc:
            return
        c = getattr(self, "cfg", {})
        kl, ku = S.RCC["k_lock"], c.get("rcc_k", S.RCC["k"])
        k = np.array(self.av.get_dof_stiffnesses(), np.float32)
        if not hasattr(self, "_rcc_mass"):
            def m(path):
                prim = self.env.stage.GetPrimAtPath(path)
                return float(UsdPhysics.MassAPI(prim).GetMassAttr().Get() or 0.) if prim else 0.
            below = m(self.prefix+"/Tool")+m(self.prefix+"/JawR")+m(self.prefix+"/JawL")
            self._rcc_mass = (below, m(self.prefix+"/RCC"))
        below, m_rcc = self._rcc_mass
        if not locked:
            below += float(c.get("rcc_payload_kg", P.RIM_MASS+P.TIRE_MASS))
        Rf, _ = self.pose(self.prefix+"/Arm/link6")
        g = np.array([0., 0., -9.81])
        loads = [(below+m_rcc)*float(g@Rf[:, 0]), below*float(g@Rf[:, 1])]
        free = c.get("rcc_free", "xy")   # which slides float when released
        for n, i in enumerate(self.rcc):
            k[0, i] = kl if (locked or "xy"[n] not in free) else ku
            self.rcc_target[n] = -loads[n]/k[0, i]
        self.av.set_dof_stiffnesses(k, self.IDX0)
        self.event("rcc_locked" if locked else "rcc_released", load_N=[round(v, 1) for v in loads],
                   target_mm=[round(float(v)*1000, 4) for v in self.rcc_target])

    def command(self):
        q = self.av.get_dof_positions().copy()
        q[0, :6] = self.q[:6]
        for n, i in enumerate(self.rcc):
            q[0, i] = self.rcc_target[n]
        if self.push_i is not None:
            q[0, self.push_i] = self.push_target
        self.av.set_dof_position_targets(q.astype(np.float32), self.IDX0)
        v = np.zeros((1, len(self.dofs)), np.float32)
        v[0, self.JR] = self.jaw_v
        if self.JB is not None:
            v[0, self.JB] = self.jb_v
        self.av.set_dof_velocity_targets(v, self.IDX0)

    def event(self, name, **kv):
        rel, tilt = self.seat()
        e = dict(t=round(self.env.t, 3), side=self.label, event=name, gap_mm=round(float(rel[2])*1000, 3),
                 tilt_deg=round(float(tilt), 3), phase_err_deg=round(float(self.phase_error()), 3),
                 wheel=self.station.name, **kv)
        self.env.log_event(e)
        if self.env.stop_after == name:
            raise StopSide(f"stop after {name}", "stop")

    def seat(self):
        Rh, oh = self.pose(self.station.hub_path)
        Rw, ow = self.pose(self.station.wheel)
        return Rh.T@(ow-oh), degrees(np.arccos(np.clip(Rh[:, 2]@Rw[:, 2], -1, 1)))

    def phase_error(self):
        Rh, _ = self.pose(self.station.hub_path)
        Rw, _ = self.pose(self.station.wheel)
        x = Rh.T@Rw[:, 0]
        return (degrees(atan2(x[1], x[0]))+36.) % 72.-36.

    # ---- perception: taught values (no vision) or measured
    def taught(self, key, compute):
        """Value of a taught point. teach mode: the stored value; if missing (or MOUNT_TEACH=1) it is taught now
        from the cell (operator jogging the robot) and stored. vision mode: measured every time, with noise."""
        if PERCEPTION == "vision":
            return compute(True)
        T = self.env.teach
        if key not in T or TEACH_RECORD and key not in getattr(self.env, "_taught_now", set()):
            T[key] = compute(False)
            self.env.__dict__.setdefault("_taught_now", set()).add(key)
            self.env.teach_dirty = True
            self.event("taught", point=key)
        return T[key]

    def hub_pose(self):
        """Hub frame with the car docked at B: the design value (taught once), never re-read from the simulation.
        2026-12-01: 실제 셀처럼 허브 정답을 매번 읽지 않는다. 실제 허브와의 차이(공차·도킹·처짐)는 허브 앞에서 레이저가 잰다
        (laser_align: 그리퍼 안 휠, relative_align: 보어–파일럿 상대)."""
        R, o, _ = self.hub_design()
        return R, o

    def hub_design(self):
        """(R, o, 스터드 각도°) 설계값. 셀 설치 때 B에 선 기준 차에서 한 번 잰 값에 해당한다: 스테이션마다 처음 쓸 때 한 번 정하고
        그 뒤로는 고정한다(도킹 오차를 넣는 시험에서는 오차를 넣기 전 값이어야 한다)."""
        st = self.station
        store = self.env.__dict__.setdefault("hub_design", {})
        if st.name not in store:
            def compute(noise):
                Rh, oh = self.pose(st.hub_path)
                Rk, _ = self.pose(self.contact)
                xh = Rk.T@Rh[:, 0]
                return dict(R=Rh.tolist(), o=oh.tolist(), deg=float(degrees(atan2(xh[1], xh[0]))))
            v = self.taught(f"{st.name}:hub", compute) if PERCEPTION == "teach" else compute(False)
            if "deg" not in v:
                v = dict(v, deg=compute(False)["deg"])
            if PERCEPTION != "teach" and (DOCK_MM or DOCK_YAW):
                # AMR 도킹 오차(2026-12-01 사용자: 주목표): 실제 차 = 기준 차를 셀 바닥에서 yaw만큼 돌리고 x·y·z만큼 옮긴 것.
                # 로봇은 기준(설계)만 안다 → 설계값 = 실제 허브에 그 변환의 역을 씌운 값. 차 한 대 = 한 변환(네 허브 같이)
                T = self.env.__dict__.get("dock_err")
                if T is None:
                    rng = np.random.default_rng([int(self.env.seed), 23])
                    d = rng.uniform(-DOCK_MM, DOCK_MM, 3)/1000
                    yaw = float(rng.uniform(-DOCK_YAW, DOCK_YAW))
                    hubs = [self.pose(s_.hub_path)[1] for f in (True, False) for s_ in self.env.stations(front=f).values()]
                    pivot = np.mean(hubs, 0)                     # 차 가운데(네 허브 평균), 바닥 높이 무관(yaw만)
                    T = self.env.dock_err = dict(d=d, yaw=yaw, pivot=pivot)
                    self.event("dock_error", dx_mm=round(d[0]*1000, 3), dy_mm=round(d[1]*1000, 3), dz_mm=round(d[2]*1000, 3),
                               yaw_deg=round(yaw, 4))
                Rz = S.rot((0, 0, 1), -T["yaw"])
                o = Rz@(np.array(v["o"])-T["pivot"]-T["d"])+T["pivot"]
                v = dict(R=(Rz@np.array(v["R"])).tolist(), o=o.tolist(), deg=v["deg"])
            elif PERCEPTION != "teach" and (HUB_NOM_MM or HUB_NOM_DEG):
                # 허브 설계값만 따로 틀리게(바퀴마다 다름): 위치 ±HUB_NOM_MM(축마다), 축 기울기 ±HUB_NOM_DEG
                rng = np.random.default_rng([int(self.env.seed), sum(map(ord, st.name)), 11])
                R = np.array(v["R"])
                tilt_axis = R@np.r_[rng.normal(0, 1, 2), 0.]
                R = S.rot(tilt_axis/np.linalg.norm(tilt_axis), rng.uniform(-HUB_NOM_DEG, HUB_NOM_DEG))@R
                o = np.array(v["o"])+rng.uniform(-HUB_NOM_MM, HUB_NOM_MM, 3)/1000
                v = dict(R=R.tolist(), o=o.tolist(), deg=v["deg"])
            if PERCEPTION != "teach" and HUB_PHASE:
                # 시험(2026-12-01 사용자): 허브 스터드 각도가 설계값과 다르게(바퀴마다 ±HUB_PHASE 무작위) — 실제 허브를 돌린 것과
                # 로봇 쪽에서는 같다(로봇은 설계 각도로 집고, 허브 앞 D405가 실제 위상을 찾아 돌려야 한다)
                rng = np.random.default_rng([int(self.env.seed), sum(map(ord, st.name)), 31])
                d_phase = float(rng.uniform(-HUB_PHASE, HUB_PHASE))
                v = dict(R=(np.array(v["R"])@S.rot((0, 0, 1), d_phase)).tolist(), o=v["o"], deg=v["deg"]+d_phase)
                self.event("hub_phase_test", design_minus_true_deg=round(d_phase, 3))
            store[st.name] = v
            Rt, ot = self.pose(st.hub_path)                    # 평가용 정답(기록만)
            self.event("hub_design", hub_deg=round(v["deg"], 3),
                       nominal_err_mm=[round(float(x)*1000, 3) for x in np.array(v["o"])-ot],
                       nominal_tilt_deg=round(float(np.degrees(np.arccos(np.clip(np.array(v["R"])[:, 2]@Rt[:, 2], -1, 1)))), 3))
        v = store[st.name]
        return np.array(v["R"]), np.array(v["o"]), float(v["deg"])

    # ---- planning (IK / trajectories): the phase-2 planning node would own these
    def fk(self, q):
        p, R = self.ik.compute_forward_kinematics("link6", q)
        return np.asarray(R), np.asarray(p)

    def refine(self, q, Rt, pt, iters=6):
        """관절각 q를 목표 플랜지 자세(Rt, pt)로 가우스-뉴턴(수치 야코비안)으로 몇 번 다듬는다."""
        q = np.asarray(q, float).copy()

        def err(R, p):
            dR = Rt@R.T
            return np.concatenate([pt-p, np.array([dR[2, 1]-dR[1, 2], dR[0, 2]-dR[2, 0], dR[1, 0]-dR[0, 1]])/2])
        for _ in range(iters):
            e = err(*self.fk(q))
            if np.linalg.norm(e[:3]) < 2e-6 and np.linalg.norm(e[3:]) < 1e-5:
                break
            J = np.zeros((6, 6))
            for i in range(6):
                dq = np.zeros(6)
                dq[i] = 1e-6
                J[:, i] = (e-err(*self.fk(q+dq)))/1e-6
            q = q+np.linalg.solve(J.T@J+1e-9*np.eye(6), J.T@e)
        return q

    def candidates(self, R_G, o_G, warm, n=40):
        """그리퍼 목표 자세 → 플랜지(link6) 목표(로봇 보정 bias 반영) → Lula IK를 여러 초기값(직전 관절각, J1 −170~170° 20° 간격,
        무작위 n개)으로 풀고 refine으로 다듬은 뒤, 순기구학으로 위치 1 mm·자세 0.5° 안인 해만 남긴다(Lula 'ok'만으로는 공구축이
        180° 뒤집힌 해가 섞였다). 반환 (해 목록, (Rf, of))."""
        Rf, of = S.flange_pose(R_G, o_G)
        Rf, of = self.bias["R"].T@Rf, of-self.bias["p"]
        out = []
        sweep = []                                   # warm start with J1 stepped round: every posture family seeded
        for j1 in np.radians(np.arange(-170., 171., 20.)) if n else ():
            s = np.array(warm, float).copy()
            s[0] = j1
            sweep.append(s)
        for s0 in [warm]+sweep+[self.rng.uniform(LO, HI) for _ in range(n)]:
            q, ok = self.ik.compute_inverse_kinematics("link6", of, S.quat(Rf), warm_start=s0,
                                                       position_tolerance=2e-4, orientation_tolerance=2e-3)
            if ok:
                q = np.asarray(q)
                if all(np.max(np.abs(q-c)) > 1e-3 for c in out):
                    out.append(q)
        good = []
        for q in out:
            q = self.refine(q, Rf, of)
            R, pp = self.fk(q)
            ang = np.degrees(np.arccos(np.clip((np.trace(Rf@R.T)-1)/2, -1, 1)))
            if np.linalg.norm(pp-of) < 1e-3 and ang < .5:          # Lula 'ok' alone let a 180 deg flip through
                good.append(q)
            else:
                self.rejected = getattr(self, "rejected", 0)+1
        return good, (Rf, of)

    def solve(self, R_G, o_G, warm, key=None):
        """IK 해 하나: 직전 관절각(warm)에서 푼 해 중 모든 관절 변화가 0.5 rad 미만인 것이 있으면 그것을 쓴다. 없으면 candidates로
        후보를 넓혀 key(없으면 관절 변화 최소, 운반은 swing_key·집기는 pick_key)로 고른다. 해가 없으면 StopSide('ik')."""
        qs, _ = self.candidates(R_G, o_G, warm, n=0)
        close = [q for q in qs if np.max(np.abs(q-warm)) < .5]
        if close and key is None:
            return close[0]
        qs, _ = self.candidates(R_G, o_G, warm)
        if not qs:
            raise StopSide(f"IK failed at {np.round(o_G, 3)} ({self.phase})", "ik")
        return min(qs, key=key or (lambda q: float(np.max(np.abs(q-warm)))))

    def swing_key(self, q0):
        """Prefer the solution whose interpolated flange path has the lowest mean x (swing through -x; J1 hard
        stop straight back, fastening robot on +x), same posture family as at the pick."""
        def key(q):
            family = 0. if (q[2] < 0 and abs(q[1]) < np.radians(60)) else 100.
            xs = [self.fk(q0+(q-q0)*t)[1][0] for t in np.linspace(0, 1, 9)]
            return family+float(np.mean(xs))+.01*float(np.max(np.abs(q-q0)))
        return key

    def pick_key(self, q0, closest=False):
        """Pick postures: same arm family as swing_key and the wrist NOT flipped (J5 < 0, as at the grip). The
        pre-pick pose came out with the flipped wrist (J4 +-180, J5 +74 deg) for some seeds; the joint move to the
        grip pose then turned J4 through 180 deg and swept the jaws over the tire (sw0_s1, sw0_s3 Right: jaws forced
        to 25-55 mm, link6 225 mm off target, wheel left on the belt)."""
        base = self.swing_key(q0)

        def key(q):
            wrist = 0. if q[4] < 0 else 100.
            if closest:
                family = 0. if (q[2] < 0 and abs(q[1]) < np.radians(60)) else 100.
                return wrist+family+float(np.max(np.abs(q-q0)))
            return wrist+base(q)
        return key

    # ---- sensing
    def sample(self):
        """0.1 s trace: wheel and tire in the grip frame, jaw positions and efforts, flange speed."""
        RG, oG = self.grip_frame()
        _, ow = self.pose(self.station.wheel)
        _, ot = self.pose(self.station.tire)
        jq = self.av.get_dof_positions()[0]
        jf = self.av.get_dof_projected_joint_forces()[0] if hasattr(self.av, "get_dof_projected_joint_forces") else [0]*8
        rel, tilt = self.seat()
        self.trace.append(dict(t=round(self.env.t, 2), phase=self.phase, gap_mm=round(float(rel[2])*1000, 3),
                               radial_mm=round(float(np.hypot(rel[0], rel[1]))*1000, 3), tilt=round(float(tilt), 3),
                               wheel_G_mm=[round(float(v)*1000, 1) for v in RG.T@(ow-oG)],
                               tire_G_mm=[round(float(v)*1000, 1) for v in RG.T@(ot-oG)],
                               jaw_mm=[round(float(jq[self.JR])*1000, 2), round(float(jq[self.JR+1])*1000, 2)],
                               jaw_N=round(float(jf[self.JR]), 1),
                               q_deg=[round(float(v), 1) for v in np.degrees(jq[:6])]))

    def ft_world(self):
        w = self.av.get_link_incoming_joint_force()[0, self.ti]
        Rt, _ = self.pose(self.prefix+"/Tool")
        return Rt@np.asarray(w[:3], float)

    def grip_frame(self):
        Rf, of = self.pose(self.prefix+"/Arm/link6")
        RG = Rf@S.R_FG.T
        return RG, of-RG@S.T_GF

    # ---- motion primitives (robot controller side)
    def wait(self, seconds):
        for _ in range(int(seconds/self.env.DT)):
            self.command()
            yield

    def move_joints(self, q_goal, scale=None):
        """관절 공간 이동: 5차 다항식(10s³ − 15s⁴ + 6s⁵)이라 출발·정지에서 속도·가속이 0이다. 시간은 가장 느린 관절이
        VMAX × scale를 넘지 않게(최소 0.4 s) 잡고 다항식 최대 속도비 1.875를 곱한다."""
        scale = scale or self.prof.speed
        q0 = self.q[:6].copy()
        T = max(float(np.max(np.abs(q_goal-q0)/(VMAX*scale))), .4)*1.875
        n = int(T/self.env.DT)
        for i in range(1, n+1):
            s = i/n
            s = 10*s**3-15*s**4+6*s**5
            self.q[:6] = q0+(q_goal-q0)*s
            self.command()
            yield

    def move_line(self, R_G, o0, o1, speed, stop=None):
        """그리퍼를 자세 R_G로 o0 → o1 직선 이동(speed m/s). 60 Hz마다 IK를 풀고 그 사이 물리 스텝은 관절각을 선형 보간한다.
        정속으로 바로 출발·정지한다(가속 제한 없음, 트러블슈팅 TS-24). stop()이 참이면 그 자리에서 멈추고 self.stopped_at에 남긴다."""
        Lm = float(np.linalg.norm(np.asarray(o1)-np.asarray(o0)))
        n = max(int(Lm/speed*60), 1)
        q_prev = self.q[:6].copy()
        sub_n = int(self.env.HZ/60)
        for i in range(1, n+1):
            o = np.asarray(o0)+(np.asarray(o1)-np.asarray(o0))*i/n
            q_next = self.solve(R_G, o, q_prev)
            for j in range(1, sub_n+1):
                self.q[:6] = q_prev+(q_next-q_prev)*j/sub_n
                self.command()
                yield
                if stop and stop():
                    self.stopped_at = o
                    return
            q_prev = q_next
        self.stopped_at = np.asarray(o1)

    def grip(self, close):
        v_close, v_open = P.GRIP["stroke"]/P.GRIP["t_close"], P.GRIP["stroke"]/P.GRIP["t_open"]
        self.jaw_v = -v_close if close else v_open*getattr(self, "cfg", {}).get("open_scale", OPEN_SCALE)
        if self.JB is not None:
            self.jb_v = -v_close if close else v_open
            self._bottom_force(S.BOTTOM["f_close"])

    def _bottom_force(self, f):
        mf = np.array(self.av.get_dof_max_forces(), np.float32)
        mf[0, self.JB] = f
        self.av.set_dof_max_forces(mf, self.IDX0)

    def lock_bottom(self):
        """Third finger on the tread: hold its position (rod lock) so it carries the wheel weight and the inertia."""
        if self.JB is not None:
            self.jb_v = 0.
            self._bottom_force(S.BOTTOM["f_lock"])

    def release_retract(self):
        """놓기와 후퇴: (압입 끝에서 축력은 이미 RELEASE_FORCE로 낮춰 둠) 조를 열되 OPEN_CLEAR(조당 22 mm)에서 멈춘다(끝까지 열면
        휠하우스 라이너에 걸림). 열리는 동안은 힘 유지 제어를 하지 않는다. 그다음 허브 축을 따라 스터드를 벗어날 때까지 천천히,
        그 뒤 450 mm 경유점까지 직선 후퇴한다."""
        FAST = self.prof.fast
        self.phase = "release"
        oh, axis, stop_at, RG_t = self.oh, self.axis, self.stop_at, self.RG_t
        if self.push_i is not None:                      # web pusher on the wheel before the jaws open
            fpush = getattr(self, "cfg", {}).get("push_force")
            if fpush is not None:                         # per robot (bench variants): drive force limit
                mf = np.array(self.av.get_dof_max_forces(), np.float32)
                mf[0, self.push_i] = fpush
                self.av.set_dof_max_forces(mf, self.IDX0)
            self.push_target = S.PUSHER["extend_target"]
            yield from self.wait(.25)
            RG, oG = self.grip_frame()
            _, opu = self.pose(self.prefix+"/Pusher")
            _, ow = self.pose(self.station.wheel)
            self.event("pusher_on", stroke_mm=round(float(self.av.get_dof_positions()[0][self.push_i])*1000, 2),
                       pusher_body_in_G_mm=[round(float(v)*1000, 1) for v in RG.T@(opu-oG)],
                       wheel_in_G_mm=[round(float(v)*1000, 1) for v in RG.T@(ow-oG)])
        ramp = getattr(self, "cfg", {}).get("grip_ramp_s", GRIP_RAMP_S)
        if ramp:
            # proportional pressure valve: grip force 2.3 kN -> ~0 before the jaws move, so the tire's stored
            # compression goes gradually (the jaws keep the closing command, force-limited)
            mf0 = np.array(self.av.get_dof_max_forces(), np.float32)
            f0 = float(mf0[0, self.JR])
            n = int(ramp/self.env.DT)
            for k in range(1, n+1):
                mf = mf0.copy()
                mf[0, self.JR] = max(f0*(1-k/n), 1.)
                self.av.set_dof_max_forces(mf, self.IDX0)
                self.command()
                yield
            self.event("grip_ramped", s=ramp, f_from=round(f0, 0))
            mf0[0, self.JR] = f0                          # full force again for opening
            self.av.set_dof_max_forces(mf0, self.IDX0)
        self.grip(False)
        if RELEASE_PRESS:
            # keep pressing through the outboard shoe lip while the jaws open (wheel tipped 1.6 deg in the first
            # 0.2 s of opening when the press had been relieved to 18 N, sw0_s2 Right)
            yield from self.hold_press(RG_t, stop_at, axis, RELEASE_PRESS, .90 if FAST else P.GRIP["t_open"]+.3)
            stop_at = self.stop_at
            self.event("released_pressing", **self.hold_log)
        else:
            # wait until the jaws are clear of the tread (sensor), not a fixed time: a slow opening lets the tire's
            # stored axial compression go gradually instead of kicking the wheel off the pilot
            t0 = self.env.t
            yield from self.wait(.2)
            while float(self.av.get_dof_positions()[0][self.JR]) < OPEN_CLEAR and self.env.t-t0 < 6.:
                self.command()
                yield
            # stop the jaws there (pneumatic mid-position valve): fully open they ran into the wheelhouse liner at
            # ~29.7 mm and dragged along it (-1.75 kN on retract) while the shoe lip hooked the tire shoulder
            self.jaw_v = 0.
            self.event("jaws_open", s=round(self.env.t-t0, 2))
        self.t_released = self.env.t                       # judge counts its observation from here
        if self.push_i is not None:
            # ramp the pusher force down before its pad leaves the web (proportional pressure regulator)
            f_hi = getattr(self, "cfg", {}).get("push_force", S.PUSHER["force"])
            f_lo = getattr(self, "cfg", {}).get("push_force_end", PUSH_END_N)
            n = int(PUSH_RAMP_S/self.env.DT)
            for k in range(1, n+1):
                mf = np.array(self.av.get_dof_max_forces(), np.float32)
                mf[0, self.push_i] = f_hi+(f_lo-f_hi)*k/n
                self.av.set_dof_max_forces(mf, self.IDX0)
                self.command()
                yield
        self.mounted_station = self.station
        self.rcc_lock(True)
        self.phase = "retract"
        out = oh+axis*.45+(stop_at-oh-axis*((stop_at-oh)@axis))
        off_studs = stop_at+axis*.04                       # slow until the shoes are clear of the tread
        if self.push_i is not None:
            # back off 12 mm with the pusher still holding the web (it follows over its stroke), then retract it
            hold = stop_at+axis*.012
            yield from self.move_line(RG_t, stop_at, hold, .05)
            self.push_target = 0.
            yield from self.wait(.25)
            self.event("pusher_off")
            stop_at = hold
        yield from self.move_line(RG_t, stop_at, off_studs, .10 if FAST else .05)
        yield from self.move_line(RG_t, off_studs, out, .50 if FAST else .10)
        self.event("retracted")

    def go_home(self):
        """Tuck at the hub side, swing back, then over the pick point in one move."""
        self.phase = "return"
        self.bias = dict(R=np.eye(3), p=np.zeros(3))
        q_back = self.q_tuck.copy()
        q_back[0] = self.q[0]
        yield from self.move_joints(q_back, scale=EMPTY_SPEED)
        yield from self.move_joints(self.solve(self.R_pick, self.above, self.q_tuck), scale=EMPTY_SPEED)
        self.event("cycle_end", cycle_s=round(self.env.t-self.t0, 2))

    def judge(self, observe=2.):
        """Wait, then judge the wheel on the hub (MOUNTED limits from params) and log 'final'."""
        st = self.station
        self.phase = "observe"
        # the wheel has been on its own since the jaws opened (retract and home included): wait only for the rest
        # (2026-11-30: a separate 2 s after home held the next pick for 2 s)
        since = self.env.t-getattr(self, "t_released", self.env.t)
        yield from self.wait(max(observe-since, 0.))
        rel, tilt = self.seat()
        ok = rel[2] < P.MOUNTED[0] and tilt < P.MOUNTED[1] and np.hypot(rel[0], rel[1]) < .002
        self.result = "mounted" if ok else "not_mounted"
        self.results[st.name] = self.result
        if not ok and self.fail_reason is None:
            self.fail_reason = "release"
        top = sorted(getattr(self, "last_hang", {}).items(), key=lambda kv: -kv[1][0])[:14]
        Rw, _ = self.pose(st.wheel)
        lean = Rw[:, 2]                                     # wheel axis in the world: z > 0 = outer end up
        self.event("final", result=self.result, car_mm_yaw=self.env.car_offset_mm(), radial_mm=round(float(np.hypot(rel[0], rel[1]))*1000, 3),
                   rel_mm=[round(float(v)*1000, 3) for v in rel], lean_axis=[round(float(v), 4) for v in lean],
                   contacts_N_sepmm=top)
        self.phase = "done"

    def run_cycle(self, judge=True):
        """장착 한 바퀴의 단계 순서: 준비 → 타이어 대기 → 집기 전 손목 D405 측정 → 집기 → 운반(허브 120 mm 앞) →
        레이저 정렬(align) → 탐색 접근·휠–허브 상대 정렬·스터드 위상·순응 압입(insert) → 놓고 후퇴 → 복귀 → 판정.
        단계마다 제너레이터라 tick()이 물리 스텝마다 한 칸씩 진행한다(로봇 제어기의 한 주기)."""
        yield from self.prepare()
        yield from self.wait_tire()
        yield from self.measure_pick()
        yield from self.pick()
        yield from self.transfer()
        yield from self.align()
        yield from self.insert()
        yield from self.release_retract()
        yield from self.go_home()
        if judge:
            yield from self.judge()

    def guarded(self, gen):
        """Run a step program; a StopSide ends the cycle with result 'stopped: ...' and a fail reason, then the
        robot holds its last command."""
        try:
            yield from gen
        except StopSide as exc:
            self.result = f"stopped: {exc}"
            self.fail_reason = exc.reason
            self.results[self.station.name] = self.result
            print("ERROR", self.label, exc, flush=True)
            self.event("failed", reason=exc.reason, message=str(exc))


register(globals())
