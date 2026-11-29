"""A~C 물리 설비 — 장착 로봇 2대(MountSide)·타이어 공급·AMR 위 차체(physics.Cell)와 체결 로봇 2대(FastenController).

standalone 검증(`wheel_mount_sim/mount_control.py --fasten`)과 같은 제어를 OmniGraph 런타임에 붙인다.
제어 로직은 여기 하나다(docs/RUNTIME_STRATEGY.md). 순서는 정하지 않는다: 외부 시퀀서가 로봇 칸 명령으로 정하고,
여기서는 각 단계가 물리적으로 가능한지(정차 위치·완료·적재 유지)만 확인한다.

수명 (Play 한 번):
    schedule_build()   첫 물리 스텝에서 예약 → 다음 앱 업데이트(물리 스텝 밖)에서 build()
    build()            physics.Cell을 session 아래 live 레이어에 만든다(차는 A에 주차, 숨김)
    bind()             PhysX가 몸체를 가진 뒤(물리 몇 스텝 뒤) 텐서 뷰·장착 로봇·체결 컨트롤러 생성
    step(dt)           매 물리 스텝: 이동 → 장착 로봇 → 체결 로봇 → 셀(컨베이어·스테이션)
    Stop               Runtime이 live 레이어를 떼어내면 설비가 사라진다. 다음 Play에 다시 만든다.

레일 셀(config["rail"], 기본): 차는 B에 한 번 도킹하고 움직이지 않는다. 좌우 캐리지 하나에 장착 로봇(캐리지 원점)과
체결 로봇(+2.60 m)이 실려 레일로 움직인다. 너트 매거진은 P0 체결 로봇 옆 레일 바깥쪽에 고정돼 있다(재장전은 P0). 캐리지 위치 P+ = 전륜 장착, P0 = 후륜 장착 ‖ 전륜 체결·재장전,
P- = 후륜 체결. P0의 로봇–허브 배치는 고정 셀 B 정차와 같다(검증된 배치). 캐리지 이동은 rail_move()(로봇 칸 rail_*).
캐리지는 그 쪽 두 로봇이 쉬고 있고 팔이 차 옆을 벗어나 있을 때만 움직인다(can_move_rail).

공정 구간 (고정 셀, rail 없음 — AMR 교대):
    A 도킹    activate(): 보이는 AMR·차를 숨기고 물리 차·AMR을 보인다
    A 대기    전륜 장착 (FL·FR)
    A → B     can_leave("A") 뒤 car_move(+2.720 m) + car_align
    B 대기    후륜 장착 (RL·RR) ‖ 전륜 체결 (FL·FR)
    B → C     can_leave("B") 뒤 후륜 이송 유지 관절 + car_move(+2.720 m) + car_align
    C 대기    재장전(이동 뒤, AGENTS.md) → 후륜 체결 (명령 시 그 후륜 유지 관절 해제)
    언도크    deactivate(): 물리 차를 숨기고 운동학 AMR로 돌아간다
"""
import os
import sys

import carb
import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(_HERE))
BIND_AFTER_STEPS = 3                  # 설비를 만든 뒤 텐서 뷰를 만들기까지 기다리는 물리 스텝
WHEELS = ("FL", "FR", "RL", "RR")
NEXT = {"A": "B", "B": "C"}


def _imports():
    os.environ.setdefault("MOUNT_FIXED", "1")              # 고정 셀(티칭 + 레이저), 검증된 구성
    os.environ.setdefault("CELL_CONFIG", os.path.join(REPO, "wheel_mount_sim", "config", "fixed.json"))
    for sub in ("wheel_mount_sim", "wheel_cell", "wheel_fasten_sim"):
        path = os.path.join(REPO, sub)
        if path not in sys.path:
            sys.path.insert(0, path)
    import mount_control
    import fastening
    return mount_control, fastening


class CellPlant:
    def __init__(self, stage, config):
        self.stage, self.config = stage, config
        self.layer = None
        self.prev_edit_target = None
        self.env = None
        self.units = {}                   # "L"/"R" → MountSide
        self.fasten = {}                  # "L"/"R" → FastenController
        self.state = "new"                # new → scheduled → built → bound
        self.steps_built = 0
        self.active = False
        self.phase = "idle"               # idle → A → move_B → B → move_C → C → done
        self.motion = None                # car_move 생성기
        self.holds = {}                   # 후륜 → 이송 유지 관절 enabled attr
        self.fault = None
        self._sub = None
        self.rail_cfg = config.get("rail")
        self.rail = {}                    # "L"/"R" → {"pos", "x", "gen", "view"}
        self.mount_last = {"L": None, "R": None}   # 장착 로봇이 마지막으로 끝낸 단계
        self.mount_job = {"L": None, "R": None}    # 장착 로봇이 지금 하는 단계 (judge 중에는 캐리지를 옮길 수 있다)
        self.mount_offset = {}            # 캐리지 원점 → 장착 로봇 베이스(World 축)

    # ---- 만들기 (물리 스텝 밖) ----
    def schedule_build(self):
        if self.state != "new":
            return
        import omni.kit.app
        self.state = "scheduled"
        stream = omni.kit.app.get_app().get_update_event_stream()
        self._sub = stream.create_subscription_to_pop(lambda e: self._build_once(), name="cn7_cell_plant_build")

    def _build_once(self):
        self._sub = None
        try:
            self.build()
        except Exception as error:                        # 만들기 실패는 설비 오류로 남긴다
            import traceback
            traceback.print_exc()
            self.fail("build: %s" % error)

    def build(self):
        from pxr import Sdf, Usd, UsdGeom
        MC, _ = _imports()
        import process                                     # wheel_cell (MC.process는 CellEnv 안에서 import된다)
        self.MC, self.UsdGeom = MC, UsdGeom
        session = self.stage.GetSessionLayer()
        self.layer = Sdf.Layer.CreateAnonymous("cn7_cell_plant.usda")
        session.subLayerPaths.insert(0, self.layer.identifier)
        out = os.path.join(self.config.get("out_dir") or "/tmp/cn7_cell_plant", "plant")
        with Usd.EditContext(self.stage, self.layer):
            self.env = MC.CellEnv(None, int(self.config.get("seed", 1)), stage=self.stage, car_dynamic=True,
                                  out=out, dock_x=process.INDEX_X if self.rail_cfg else None)
            if self.rail_cfg:
                self._mount_on_carriages()
                self._drop_unused_stops()
            # physics.Cell(start="gate")가 입고 칸 1의 차를 끈다 — 그 차는 보이는 AMR이 실어 온다
            waiting = self.stage.GetPrimAtPath(self.config["buffer_car"])
            if waiting:
                waiting.SetActive(True)
        with Usd.EditContext(self.stage, session):          # 앱 업데이트 콜백이라 편집 대상이 root일 수 있다
            self._show(False)
        # PhysX는 매 스텝 몸체 자세를 stage의 편집 대상에 쓴다(updateToUsd). 기본 편집 대상(root)은 설비를 만든
        # live 레이어보다 약해서, 써도 live 레이어의 처음 자세에 가려 GUI에서 로봇 팔이 멈춰 보였다(2026-11-29).
        # → 설비가 있는 동안 편집 대상을 live 레이어로 둔다. Runtime.clear_plant()가 되돌린다.
        self.prev_edit_target = self.stage.GetEditTarget()
        self.stage.SetEditTarget(Usd.EditTarget(self.layer))
        self.state = "built"
        carb.log_warn("[CellGraph] 물리 설비 생성 (장착 로봇 %d, 스테이션 %d)"
                      % (len(self.env.cell.mount_arms), len(self.env.cell.stations)))

    def _drop_unused_stops(self):
        """레일 셀은 B에만 도킹한다: A(DockClamp_*)·C(FinalDockClamp_*) 바닥 클램프를 끈다(물리 파싱 전)."""
        live = self.stage.GetPrimAtPath(self.env.ROOT)
        off = [c for c in live.GetChildren() if c.GetName().startswith(("DockClamp_", "FinalDockClamp_"))]
        for prim in off:
            prim.SetActive(False)
        carb.log_warn("[CellGraph] 레일 셀: A·C 도크 클램프 %d개 끔" % len(off))

    def _mount_on_carriages(self):
        """장착 로봇 root_joint(World 고정)를 캐리지에 붙인다. 물리 파싱 전(만든 직후)에 한다.
        관절 World 자세 = local1 · body1 (Gf 행벡터 순서), local0 = 관절 World 자세 · 캐리지⁻¹."""
        from pxr import Gf, UsdGeom, UsdPhysics
        cache = UsdGeom.XformCache()
        for label, info in self.env.cell.mount_arms.items():
            side = "L" if info["side"] > 0 else "R"
            car = self.rail_cfg["carriages"][side]
            joint = UsdPhysics.FixedJoint.Get(self.stage, info["root"] + "/root_joint")
            body1 = self.stage.GetPrimAtPath(joint.GetBody1Rel().GetTargets()[0])
            m1 = Gf.Matrix4d(1.)
            m1.SetRotateOnly(Gf.Quatd(joint.GetLocalRot1Attr().Get() or Gf.Quatf(1.)))
            m1.SetTranslateOnly(Gf.Vec3d(*(joint.GetLocalPos1Attr().Get() or Gf.Vec3f(0.))))
            world = m1 * cache.GetLocalToWorldTransform(body1).RemoveScaleShear()
            carriage = cache.GetLocalToWorldTransform(self.stage.GetPrimAtPath(car)).RemoveScaleShear()
            local0 = world * carriage.GetInverse()
            joint.CreateBody0Rel().SetTargets([car])
            joint.CreateExcludeFromArticulationAttr(True)   # 키네마틱 캐리지 → 관절 묶음 밖 고정 관절
            joint.CreateLocalPos0Attr().Set(Gf.Vec3f(*local0.ExtractTranslation()))
            joint.CreateLocalRot0Attr().Set(Gf.Quatf(local0.ExtractRotationQuat()))
            self.mount_offset[side] = np.array(info["base"], float) - np.array(carriage.ExtractTranslation(), float)
            # 바닥 고정 관절을 묶음에서 빼면 PhysX가 뿌리 링크를 스스로 골라 DOF 순서가 바뀐다(joint3, joint4, joint2…,
            # 2026-11-29). MountSide는 앞 6개가 joint1~6이라고 본다 → 뿌리 표시를 바닥 쪽 'world' 링크로 옮긴다.
            from pxr import PhysxSchema
            top = self.stage.GetPrimAtPath(info["root"])
            keep = {a.GetName(): a.Get() for a in top.GetAttributes()
                    if a.GetName().startswith("physxArticulation:") and a.HasAuthoredValue()}
            top.RemoveAPI(UsdPhysics.ArticulationRootAPI)
            top.RemoveAPI(PhysxSchema.PhysxArticulationAPI)
            UsdPhysics.ArticulationRootAPI.Apply(body1)
            PhysxSchema.PhysxArticulationAPI.Apply(body1)
            for name, value in keep.items():
                attr = body1.GetAttribute(name)
                if attr and value is not None:
                    attr.Set(value)
            info["root"] = str(body1.GetPath())             # MountSide의 articulation view 경로
            carb.log_warn("[CellGraph] 장착 로봇 %s → 캐리지 %s: local0 %s" % (
                label, car, [round(v, 4) for v in local0.ExtractTranslation()]))

    def bind(self):
        import omni.usd
        MC, F = _imports()
        env = self.env
        env.bind(omni.usd.get_context().get_stage_id())
        prof = MC.Profile(False)
        front = env.stations(front=True)
        for label, info in env.cell.mount_arms.items():
            side = "L" if info["side"] > 0 else "R"
            self.units[side] = MC.MountSide(env, label, info, front[info["side"]], prof)
            self.units[side].command()
        for side in ("L", "R"):
            self.fasten[side] = F.FastenController(F.FastenTask(self.stage, "F" + side), autostart=False,
                                                   return_to_park=False)
        self.stations = {s.name: s for s in env.cell.stations}
        for side, u in self.units.items():                 # 베이스가 IK 기준과 맞는지 (캐리지 고정 관절 검사)
            R, p = env.pose(u.prefix + "/Arm/base_link")
            err = float(np.linalg.norm(p - u.base)) * 1000
            yaw = float(np.degrees(np.arctan2(R[1, 0], R[0, 0])))
            # rs080n_onrobot_rg2.usd의 world2base가 -90°라 base_link yaw = 로봇 yaw - 90°
            carb.log_warn("[CellGraph] 장착 로봇 %s 베이스 오차 %.3f mm, base_link yaw %.2f° (기대 %.1f°)"
                          % (side, err, yaw, (u.yaw_deg - 90. + 180.) % 360. - 180.))
            if err > 1.:
                raise RuntimeError("mount base %s off by %.1f mm" % (side, err))
            R6, p6 = env.pose(u.prefix + "/Arm/link6")
            Rk, pk = u.fk(u.q[:6])
            names = list(u.dofs)
            carb.log_warn("[CellGraph] 장착 로봇 %s link6 실측-FK %.1f mm, dof %d개 %s, q %s" % (
                side, float(np.linalg.norm(p6 - pk)) * 1000, len(names), names[:7],
                [round(float(v), 3) for v in u.q[:7]]))
            if np.linalg.norm(p6 - pk) > .005:
                raise RuntimeError("mount %s link6 off its FK by %.0f mm (DOF order?)" % (
                    side, float(np.linalg.norm(p6 - pk)) * 1000))
        if self.rail_cfg:
            for side in ("L", "R"):
                paths = [self.rail_cfg["carriages"][side]]      # 매거진은 레일 바깥 고정
                self.rail[side] = {"pos": "P0", "x": 0., "gen": None,
                                   "view": env.sim_view.create_rigid_body_view(paths)}
        self.state = "bound"
        carb.log_warn("[CellGraph] 물리 설비 준비: 장착 %s, 체결 %s" % (sorted(self.units), sorted(self.fasten)))

    @property
    def ready(self):
        return self.state == "bound" and not self.fault

    # ---- 보이기 ----
    def _show(self, visible):
        token = self.UsdGeom.Tokens.inherited if visible else self.UsdGeom.Tokens.invisible
        root = self.env.ROOT
        for path in (root + "/CN7", root + "/DockedAMR", root + "/DockLift", root + "/HangerLocator"):
            prim = self.stage.GetPrimAtPath(path)
            if prim:
                self.UsdGeom.Imageable(prim).CreateVisibilityAttr().Set(token)

    def _hide_payload(self):
        """언도크 뒤: 물리 차와 그 위의 휠·체결 너트를 숨긴다(보이는 차가 대신 나간다)."""
        self._show(False)
        hide = [self.stations[w].wheel for w in WHEELS] + [self.stations[w].tire for w in WHEELS]
        for f in self.fasten.values():
            hide += list(f.task.nuts)
        for w in ("FL", "FR"):
            hide += [f"/World/{side}FastenRobot/Head/Axis_{i}/Nut" for side in ("Left", "Right") for i in range(5)]
        for path in hide:
            prim = self.stage.GetPrimAtPath(path)
            if prim:
                self.UsdGeom.Imageable(prim).CreateVisibilityAttr().Set(self.UsdGeom.Tokens.invisible)

    @property
    def first_station(self):
        return "B" if self.rail_cfg else "A"

    @property
    def final_station(self):
        return "B" if self.rail_cfg else "C"

    def activate(self):
        self._show(True)
        self.active = True
        self.phase = self.first_station
        carb.log_warn("[CellGraph] A 도킹: 물리 설비로 교대")

    def deactivate(self):
        self._hide_payload()
        self.active = False
        self.phase = "done"

    # ---- 상태 ----
    def deck(self):
        """물리 AMR (x, y, yaw)."""
        R, p = self.env.pose(self.env.ROOT + "/DockedAMR")
        return float(p[0]), float(p[1]), float(np.arctan2(R[1, 0], R[0, 0]))

    @property
    def stationary(self):
        return self.active and self.motion is None and self.phase in ("A", "B", "C")

    def result(self, wheel):
        for u in self.units.values():
            if wheel in u.results:
                return u.results[wheel]
        return None

    def diag(self):
        x, y, _ = self.deck()
        wheels = {w: self.result(w) for w in WHEELS if self.result(w)}
        return "deck=(%.4f, %.4f) phase=%s mount=%s fasten=%s" % (
            x, y, self.phase, wheels, {f.task.corner: f.state for f in self.fasten.values()}) + (
            " rail=%s" % {s: (r["pos"] if r["gen"] is None else "→") for s, r in self.rail.items()} if self.rail else "")

    def fail(self, message):
        self.fault = message
        for f in self.fasten.values():
            f.speed(np.zeros(5))
        carb.log_error("[CellGraph] 물리 설비 오류: " + message)

    def busy_units(self):
        return [s for s, u in self.units.items() if u.busy()]

    # ---- 레일 ----
    def rail_pos(self, side):
        r = self.rail.get(side)
        return None if r is None or r["gen"] is not None else r["pos"]

    def hub_ready(self, kind, wheel, step):
        """그 로봇이 그 바퀴의 허브 쪽 작업을 지금 할 수 있는 위치인가."""
        if not (self.active and self.motion is None):
            return False
        if self.rail_cfg:
            if kind == "mount":
                need = "P+" if wheel.startswith("F") else "P0"
            elif step == "reload":
                need = "P0"
            else:
                need = "P0" if wheel.startswith("F") else "P-"
            return self.phase == "B" and self.rail_pos(wheel[-1]) == need
        if kind == "mount":
            return self.phase == ("A" if wheel.startswith("F") else "B")
        return self.phase == ("C" if (step == "reload" or wheel.startswith("R")) else "B")

    def can_move_rail(self, side):
        """(ok, 사유). 그 쪽 두 로봇이 쉬고, 팔이 차 옆을 벗어난 자세일 때만."""
        if self.fault:
            return False, "fault"
        if not self.ready or side not in self.rail:
            return False, "not_ready"
        if self.rail[side]["gen"] is not None:
            return False, "moving"
        if self.units[side].busy() and self.mount_job[side] != "judge":
            return False, "mount_busy"                 # judge는 놓고 접은 뒤 휠만 지켜보므로 이동과 겹친다
        if self.mount_last[side] not in (None, "prepare", "wait_tire", "pick", "home", "judge"):
            return False, "mount_at_hub"
        f = self.fasten[side]
        if not (f.state == "IDLE" or (f.state == "DONE" and (f.operation == "reload" or f.return_to_park))):
            return False, "fasten_not_clear"
        return True, ""

    def rail_move(self, side, pos):
        r = self.rail[side]
        target = float(self.rail_cfg["positions"][pos])
        r["gen"] = self._rail_gen(side, r["x"], target, pos)
        carb.log_warn("[CellGraph] 캐리지 %s %s → %s" % (side, r["pos"], pos))

    def _lift_clear(self, u):
        """집기 직후(벨트 위 50 mm, 아직 V-stop·가이드 안)면 먼저 transfer 첫 동작처럼 250 mm 위로 올린다.
        그대로 옆으로 움직이면 가이드에 걸려 타이어가 그리퍼에서 빠졌다(2026-11-29, 휠이 컨베이어 끝에 남음)."""
        yield from u.move_line(u.R_pick, u.clear, u.up, .25)
        u.clear = np.array(u.up, float).copy()              # transfer의 clear → up 구간은 제자리

    def _rail_gen(self, side, x0, x1, pos):
        r = self.rail[side]
        u = self.units[side]
        if self.mount_last[side] == "pick" and getattr(u, "up", None) is not None:
            u.load(self._lift_clear(u))
            while u.busy():
                yield
        view = r["view"]
        start = np.array(view.get_transforms(), float)
        idx = np.arange(len(start), dtype=np.int32)
        d = abs(x1 - x0)
        # 타이어를 든 채 움직일 때는 느리게: 1.0 m/s에서 휠이 집게 안에서 이동 방향으로 2 mm 밀려 정렬이 안 됐다
        carrying = self.mount_last[side] == "pick"
        speed = float(self.rail_cfg.get("carry_speed", .5) if carrying else self.rail_cfg["speed"])
        T = max(float(self.rail_cfg.get("accel_s", 1.)), 1.875 * d / speed)
        n = max(1, int(T / self.env.DT))
        for i in range(1, n + 1):
            s = i / n
            s = 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5
            x = start.copy()
            x[:, 0] += (x1 - x0) * s
            view.set_kinematic_targets(x.astype(np.float32), idx)
            yield
        for _ in range(int(.2 / self.env.DT)):           # 정지 후 안정화
            yield
        r["x"], r["pos"] = x1, pos
        self.units[side].shift_world([x1 - x0, 0., 0.])     # 든 휠과 함께 저장된 World 점들도 옮긴다
        car0 = np.array([self.rail_cfg["p0_x"], 2.5 if side == "L" else -2.5, 0.])
        self.units[side].set_base(car0 + np.array([x1, 0., 0.]) + self.mount_offset.get(side, 0.))

    def can_leave(self, station):
        """(ok, 사유). 이동 전 완료·안전·적재 유지 조건 (AGENTS.md)."""
        if self.fault:
            return False, "fault"
        if not self.stationary or self.phase != station:
            return False, "not_docked"
        if self.busy_units():
            return False, "mount_busy"
        if self.rail_cfg:
            if not all(self.result(w) == "mounted" for w in WHEELS):
                return False, "mount"
            if not all(f.state == "DONE" and f.operation == "fasten" and f.task.corner.startswith("R")
                       and f.return_to_park for f in self.fasten.values()):
                return False, "fasten"
            # 캐리지는 P0로 돌아오지 않아도 된다: 두 로봇이 PARK·홈이면 팔이 차 통과 영역(|y| < 1.06 m) 밖이고,
            # 캐리지 줄(y ±2.5)은 전방 출차 경로와 겹치지 않는다. P0 복귀는 출차와 동시에 한다(사이클 단축).
            return True, ""
        if station == "A":
            if not all(self.result(w) == "mounted" for w in ("FL", "FR")):
                return False, "front_mount"
        elif station == "B":
            if not all(self.result(w) == "mounted" for w in ("RL", "RR")):
                return False, "rear_mount"
            if not all(f.state == "DONE" and f.operation == "fasten" and f.task.corner.startswith("F")
                       for f in self.fasten.values()):
                return False, "front_fasten"
        elif station == "C":
            if not all(f.state == "DONE" and f.operation == "fasten" and f.task.corner.startswith("R")
                       for f in self.fasten.values()):
                return False, "rear_fasten"
        if station in ("A", "B"):
            for w in (("FL", "FR") if station == "A" else WHEELS):
                rel, tilt = self._seat(w)
                if rel[2] > HANG_GAP:
                    return False, "wheel_off_" + w
        return True, ""

    def _seat(self, wheel):
        """휠-허브 상대 위치(m, 허브 좌표)와 기울기(deg)."""
        st = self.stations[wheel]
        Rh, oh = self.env.pose(st.hub_path)
        Rw, ow = self.env.pose(st.wheel)
        rel = Rh.T @ (ow - oh)
        tilt = float(np.degrees(np.arccos(np.clip(Rh[:, 2] @ Rw[:, 2], -1., 1.))))
        return rel, tilt

    # ---- 이동 ----
    def begin_move(self, station):
        """station(A/B)을 떠나 다음 정차점으로. B→C는 후륜 이송 유지 관절을 먼저 건다."""
        if station == "B":
            self._transport_holds()
        self.motion = self.env.car_move(self.MC.process.WHEELBASE)
        self.phase = "move_" + NEXT[station]
        carb.log_warn("[CellGraph] %s 출발 → %s (+%.3f m)" % (station, NEXT[station], self.MC.process.WHEELBASE))

    def arrived(self):
        return self.motion is None and self.phase in ("B", "C")

    def _transport_holds(self):
        _, F = _imports()
        reader = self.fasten["L"].task
        from pxr import UsdGeom
        cache = UsdGeom.XformCache()
        root = self.env.ROOT
        for corner in ("RL", "RR"):
            frame, wheel = (reader.get_world_pose(f"{root}/{corner}/{part}", cache) for part in ("Hub", "Wheel"))
            self.holds[corner] = F.FastenController.fixed_joint(
                self.stage, f"/World/TransportHolds/{corner}", f"{root}/{corner}/Hub", f"{root}/{corner}/Wheel",
                frame, wheel)
            if not self.holds[corner].Set(True):
                raise RuntimeError("Could not retain %s for transport" % corner)

    def release_hold(self, corner):
        hold = self.holds.pop(corner, None)
        if hold is not None and not hold.Set(False):
            raise RuntimeError("Could not release rear transport hold " + corner)

    # ---- 매 물리 스텝 ----
    def step(self, dt):
        if self.state == "built":
            self.steps_built += 1
            if self.steps_built >= BIND_AFTER_STEPS:
                try:
                    self.bind()
                except Exception as error:
                    import traceback
                    traceback.print_exc()
                    self.fail("bind: %s" % error)
            return
        if not self.ready:
            return
        try:
            self.env.graph_step([self._motion] + [u.tick for u in self.units.values()] + [self._fasten_tick])
        except Exception as error:
            import traceback
            traceback.print_exc()
            self.fail("step: %s" % error)

    def _motion(self):
        for side, r in self.rail.items():
            if r["gen"] is not None:
                try:
                    next(r["gen"])
                except StopIteration:
                    r["gen"] = None
                    carb.log_warn("[CellGraph] 캐리지 %s %s 도착 (x %+.3f)" % (side, r["pos"], r["x"]))
        if self.motion is None:
            return
        try:
            next(self.motion)
        except StopIteration:
            self.motion = None
            self.phase = self.phase.replace("move_", "")
            carb.log_warn("[CellGraph] %s 도착 x=%.4f" % (self.phase, self.deck()[0]))

    def _fasten_tick(self):
        for f in self.fasten.values():
            before = f.state
            f.update(self.env.DT)
            if f.state != before and f.state in ("DONE", "FAILED"):
                carb.log_warn("[CellGraph] 체결 %s %s %s %s" % (f.task.corner, f.operation, f.state, f.message))


HANG_GAP = .010    # m: 이동해도 되는 휠-허브 간격 (cell_mount_run.py HANG_GAP, 파일럿 12 mm 안)
