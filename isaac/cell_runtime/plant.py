"""레일 셀 물리 설비 — 장착 로봇 2대(MountSide)·타이어 공급·AMR 위 차체(physics.Cell)와 체결 로봇 2대(FastenController).

장착 제어(common/mount)·체결 제어(isaac/cell_runtime/fasten/fastening.py)를 OmniGraph 런타임에 붙인다.
제어 로직은 여기 하나다(docs/RUNTIME_STRATEGY.md). 순서는 정하지 않는다: 외부 시퀀서가 로봇 칸 명령으로 정하고,
여기서는 각 단계가 물리적으로 가능한지(정차 위치·완료·적재 유지)만 확인한다.

수명 (Play 한 번):
    schedule_build()   첫 물리 스텝에서 예약 → 다음 앱 업데이트(물리 스텝 밖)에서 build()
    build()            physics.Cell을 session 아래 live 레이어에 만든다(차는 B에 주차, 숨김)
    bind()             PhysX가 몸체를 가진 뒤(물리 몇 스텝 뒤) 텐서 뷰·장착 로봇·체결 컨트롤러 생성
    step(dt)           매 물리 스텝: 이동 → 장착 로봇 → 체결 로봇 → 셀(컨베이어·스테이션)
    Stop               Runtime이 live 레이어를 떼어내면 설비가 사라진다. 다음 Play에 다시 만든다.

차는 B에 한 번 도킹하고 움직이지 않는다. 한 레일에 장착 캐리지(P+ 전륜 / P0 후륜)와 체결 캐리지(F 전륜 /
R 후륜·재장전)가 따로 있고, 장착이 항상 -x 쪽이며 두 베이스는 2.5 m 이상 떨어진다. 너트 매거진은 R 체결 로봇 옆
레일 바깥에 고정. 장착 캐리지 이동은 rail_move()(로봇 칸 rail_*), 체결 캐리지는 fasten_prepare()가 옮긴다.
인터록 판정(허브 작업 위치, 베이스 간격, 캐리지 이동, 출차)은 interlock.py 순수 함수이고 여기서는 상태만 모은다.

AMR 교대: B 도킹 때 activate()로 보이는 AMR·차를 숨기고 물리 차를 보이고, 언도크 때 deactivate()로 되돌린다.
"""
import json
import os
from collections import deque

import carb
import numpy as np

from . import interlock
from .interlock import CAR_CLEAR_Y  # noqa: F401  (예전 import 경로 호환)

_HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(_HERE))
BIND_AFTER_STEPS = 3                  # 설비를 만든 뒤 텐서 뷰를 만들기까지 기다리는 물리 스텝
from common.amr_topics import AMR_COUNT, amr_topic
from common.contract import WHEELS


def _gui():
    """손목 RGB·레이저 창을 띄울까. run_headless.py는 CN7_GUI를 정하고, Isaac 앱(run.sh --isaac, GUI Play)은 정하지 않아
    창이 안 떴다(2026-12-01). 값이 없으면 Kit 앱 창이 있는지로 정한다."""
    v = os.environ.get("CN7_GUI")
    if v is not None:
        return v == "1"
    try:
        import omni.appwindow
        return omni.appwindow.get_default_app_window() is not None
    except Exception:
        return False


class _ActionWatch:
    """AGV 상태(/amr_<k>/status, k=1~AMR_COUNT)에서 어느 하나라도 stage가 running이 되면 started를 켠다(amr_task action이
    들어와 일을 시작한 때. 주문 공정은 칸 k의 AGV k가 먼저 나갈 수 있다, 2026-12-05).
    ROS가 없으면 감지하지 못하므로 failed를 켜 호출 쪽이 예전처럼 바로 시작하게 한다."""

    def __init__(self):
        self.started = False
        self.failed = False
        try:
            import threading

            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from std_msgs.msg import String

            if not rclpy.ok():
                os.environ.setdefault("ROS_DOMAIN_ID", os.environ.get("CN7_ROS_DOMAIN", "103"))
                rclpy.init()
            self.node = rclpy.create_node("cell_action_watch")
            for topic in ACTION_STATUS_TOPICS:
                self.node.create_subscription(String, topic, self._on_status, 10)
            self.executor = SingleThreadedExecutor()
            self.executor.add_node(self.node)
            threading.Thread(target=self.executor.spin, daemon=True).start()
        except Exception as error:
            carb.log_warn("[CellGraph] action 감지 불가, Play 직후 타이어 배출: %r" % (error,))
            self.failed = True

    def _on_status(self, msg):
        try:
            if json.loads(msg.data).get("stage") == "running":
                self.started = True
        except ValueError:
            pass

    def close(self):
        try:
            self.executor.shutdown()
            self.node.destroy_node()
        except Exception:
            pass


STATION = "B"                         # 차가 도킹하는 유일한 정차점
OUTLET_INSPECT = os.environ.get("CN7_OUTLET_INSPECT", "1") != "0"   # 배출구 카메라 판별(services/vision/tire_judge)
# 배출구 첫 타이어가 결함(흠집·구멍·이질 재질·변형)으로 나올 확률. 0이면 모두 정상. 시드를 주면 같은 결함이 반복된다.
# 첫 차 타이어 배출을 Play 직후가 아니라 AMR 작업(amr_task action)이 시작될 때 한다(2026-12-03 사용자). 0이면 예전처럼 Play 직후.
OUTLET_ON_ACTION = os.environ.get("CN7_OUTLET_ON_ACTION", "1") != "0"
# services/amr/mission.py가 2 Hz로 내는 JSON, stage == "running"이면 action 진행 중(AGV마다)
ACTION_STATUS_TOPICS = tuple(amr_topic(k, "status") for k in range(1, AMR_COUNT + 1))
OUTLET_DEFECT_RATE = float(os.environ.get("CN7_OUTLET_DEFECT_RATE", "0.25"))
OUTLET_DEFECT_SEED = os.environ.get("CN7_OUTLET_DEFECT_SEED") or None
VIS_DIAG = float(os.environ.get("CN7_VIS_DIAG", "0") or 0)   # >0: 그 간격(물리 s)으로 휠·너트 보임/위치 진단 로그
# Fabric 실행기(USD writeback 끔): 실행 중 새로 만든 재장전 너트는 PhysX 자세가 화면(Fabric)에 안 실려 매거진 자리에 남아
# 보였다(2026-12-01: 후륜 체결 뒤 너트가 안 보이다 출차 때 Fitted 사본으로 나타남, CN7_VIS_DIAG USD−PhysX 3.3 m).
# → 재장전 너트만 물리 없는 화면용 사본을 PhysX 자세로 옮긴다(단독 시험 env._make_proxies와 같은 방식, 물리 영향 없음)
FABRIC = os.environ.get("CN7_FABRIC") == "1"


def _imports():
    os.environ.setdefault("CELL_CONFIG", os.path.join(REPO, "isaac", "data", "mount", "config", "fixed.json"))
    from cell_runtime.fasten import fastening as fasten
    from cell_runtime.mount import mount_control
    return mount_control, fasten



def _no_ccd(prim):
    """키네마틱으로 바꿀 몸체의 CCD를 끈다. PhysX는 키네마틱 + CCD를 지원하지 않아 바꿀 때마다 오류를 남기고 CCD를 무시한다
    (2026-12-02 'kinematic bodies with CCD enabled are not supported'). 키네마틱 몸체는 원래 CCD가 쓰이지 않아 동작은 같다."""
    from pxr import PhysxSchema
    if prim.HasAPI(PhysxSchema.PhysxRigidBodyAPI):
        attr = PhysxSchema.PhysxRigidBodyAPI(prim).GetEnableCCDAttr()
        if attr and attr.Get():
            attr.Set(False)
            return True
    return False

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
        self.phase = "idle"               # idle → B → done
        self.fault = None
        self._sub = None
        self.rail_cfg = config["rail"]
        self.rail = {}                    # "L"/"R" → {"pos", "x", "gen", "view"}
        self.mount_last = {"L": None, "R": None}   # 장착 로봇이 마지막으로 끝낸 단계
        self.mount_job = {"L": None, "R": None}    # 장착 로봇이 지금 하는 단계 (judge 중에는 캐리지를 옮길 수 있다)
        self.mount_offset = {}            # 캐리지 원점 → 장착 로봇 베이스(World 축)
        self.premove = {}                 # "L"/"R" → 체결 로봇이 재장전 준비 자세로 미리 움직이는 중
        self.frail = {}                   # "L"/"R" → 체결 캐리지 {"pos" F|R, "x", "gen", "target", "view"}
        self.frozen = False               # 공정 끝난 차 짐을 비활성화했는가(freeze_payload)
        self.freeze_pending = False
        self.inspection = None            # 배출구 판별(LiveOutletInspection), bind 직후(첫 차)나 activate에서 만든다
        self.inspect_car = 0
        self.action_seen = None           # amr_task 시작 감지기(_ActionWatch), 첫 차 배출을 기다리는 동안만 있다
        self.fasten_log = os.environ.get("CN7_FASTEN_LOG")
        self.fasten_log_state = {}
        self.event_out = {"L": deque(), "R": deque()}   # 장착 핵심 이벤트: feedback JSON의 events로 나간다(feedback.py가 비운다)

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
        self.MC, self.UsdGeom = MC, UsdGeom
        session = self.stage.GetSessionLayer()
        self.layer = Sdf.Layer.CreateAnonymous("cn7_cell_plant.usda")
        session.subLayerPaths.insert(0, self.layer.identifier)
        # CN7_OUT_DIR: 여러 프로세스를 함께 돌릴 때(반복 시험) 프로세스마다 다른 출력 폴더
        out = os.path.join(os.environ.get("CN7_OUT_DIR") or self.config.get("out_dir") or "/tmp/cn7_cell_plant", "plant")
        with Usd.EditContext(self.stage, self.layer):
            # 캐리지는 시작 위치(rail.home, 평벨트: P+)에 있다(덧씌움 레이어). 장착 로봇도 처음부터 거기에 만든다.
            home = self.rail_cfg.get("home", "P0")
            # 시드는 Play마다 무작위(2026-12-01): 벨트 위 타이어 회전각(cell.Cell: Random(seed).uniform(-180, 180))과
            # 허브 공차가 매번 달라진다(로그에 남긴다)
            seed = self._sample_seed()
            carb.log_warn("[CellGraph] 설비 시드 %d (타이어 회전각·허브 공차)" % seed)
            self.record_fasten("plant", seed=seed)
            self.env = MC.CellEnv(None, seed, stage=self.stage, car_dynamic=True,
                                  out=out, mount_dx=float(self.rail_cfg["positions"][home]))
            self._mount_on_carriages()
            self.env.listeners.append(self._on_mount_event)
            # physics.Cell(start="gate")가 입고 칸 1의 차를 끈다 — 그 차는 보이는 AMR이 실어 온다
            waiting = self.stage.GetPrimAtPath(self.config["buffer_car"])
            if waiting:
                waiting.SetActive(True)
        if VIS_DIAG:                                         # 진단: 입고 칸 차의 차체(Body)·데칼 상태
            xc = UsdGeom.XformCache()
            for k in range(3):
                for part in ("Body", "Decal"):
                    prim = self.stage.GetPrimAtPath("/World/Factory/LeftVehicleBuffer/Vehicle_%d/%s" % (k, part))
                    if prim:
                        carb.log_warn("[VISDIAG] buffer Vehicle_%d/%s active=%s vis=%s instance=%s proto=%s pos=%s" % (
                            k, part, prim.IsActive(), UsdGeom.Imageable(prim).ComputeVisibility(), prim.IsInstance(),
                            prim.GetPrototype().GetPath() if prim.IsInstance() else None,
                            [round(v, 2) for v in xc.GetLocalToWorldTransform(prim).ExtractTranslation()]))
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

    @staticmethod
    def _sample_seed():
        import secrets

        # 비교 시험의 재현용 시드. 일반 Play는 계속 새 시드를 사용한다.
        fixed = os.environ.get("CN7_TEST_CELL_SEED")
        return secrets.randbits(31) if fixed is None else int(fixed)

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
        # 타이어를 든 이동 속도(관절 최대 속도 비율 0.45). 세 번째 손가락으로 무게를 받친다
        prof = MC.Profile(False, transfer_speed=.45)
        front = env.stations(front=True)
        for label, info in env.cell.mount_arms.items():
            side = "L" if info["side"] > 0 else "R"
            self.units[side] = MC.MountSide(env, label, info, front[info["side"]], prof)
            self.units[side].command()
        for side in ("L", "R"):
            # 전륜 체결 뒤에도 PARK로 돌아간다: 그 다음이 캐리지 이동(P+ → P0)이라 팔이 차 옆에 남으면 안 된다
            controller = F.FastenController(F.FastenTask(self.stage, "F" + side), autostart=False,
                                            return_to_park=True)
            self.fasten[side] = controller
            if self.fasten_log:
                controller.run_down_evidence = self._spindle_recorder(side, controller)
        from .fasten.vision_fasten import VisionFasten           # 손목 D455 비전 체결
        gui = _gui()
        self.vision = {side: VisionFasten(f, self.env.DT, gui=gui) for side, f in self.fasten.items()}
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
        for side in ("L", "R"):
            paths = [self.rail_cfg["carriages"][side]]          # 매거진은 레일 바깥 고정
            home = self.rail_cfg.get("home", "P0")
            self.rail[side] = {"pos": home, "x": float(self.rail_cfg["positions"][home]), "gen": None, "target": None,
                               "view": env.sim_view.create_rigid_body_view(paths)}
            fhome = self.rail_cfg["fasten_home"]                  # 체결 로봇 캐리지(같은 레일, 따로 움직임)
            self.frail[side] = {"pos": fhome, "x": float(self.rail_cfg["fasten_positions"][fhome]), "gen": None,
                                "target": None, "view": env.sim_view.create_rigid_body_view(
                                    [self.rail_cfg["fasten_carriages"][side]])}
        self.state = "bound"
        if os.environ.get("CN7_CELL_ONLY_PHYSICS", "0") == "1":   # Fabric 실행기 기본 켬
            self.hold_car()
        carb.log_warn("[CellGraph] 물리 설비 준비: 장착 %s, 체결 %s" % (sorted(self.units), sorted(self.fasten)))
        try:                                                # 장착 센서 외형·손목 RGB 창(보이기만, 측정·물리 영향 없음)
            from .mount.sensors import MountSensors
            with self.edit():
                self.sensors = MountSensors(self.stage, self.units, gui)
        except Exception as error:
            carb.log_warn("[CellGraph] 장착 센서 외형 실패: %s" % error)
            self.sensors = None

    def edit(self):
        """설비가 USD에 쓰는 값은 모두 설비 레이어에 쓴다(Stop 때 함께 지워짐). 편집 대상이 session이면 session의 값이
        설비 레이어의 명령·PhysX 자세를 가린다(2026-11-30: 재장전 너트가 매거진에 보임, 체결 스핀들이 안 돎)."""
        from pxr import Usd
        return Usd.EditContext(self.stage, self.layer)

    @property
    def ready(self):
        return self.state == "bound" and not self.fault

    # ---- 보이기 ----
    def _show(self, visible):
        token = self.UsdGeom.Tokens.inherited if visible else self.UsdGeom.Tokens.invisible
        root = self.env.ROOT
        for path in (root + "/CN7", root + "/DockedAMR", root + "/DockLift", root + "/HangerLocator", root + "/NutVisuals"):
            prim = self.stage.GetPrimAtPath(path)
            if prim:
                self.UsdGeom.Imageable(prim).CreateVisibilityAttr().Set(token)

    def _sync_nut_proxies(self):
        """재장전 너트(…/ReloadedNuts/…)마다 화면용 사본(물리 없음)을 만들고 PhysX 자세로 옮긴다. 원래 너트 Visual은 숨긴다."""
        from pxr import Gf, Sdf, UsdGeom
        proxies = self.__dict__.setdefault("_nut_proxies", {})
        for f in self.fasten.values():
            for path in f.task.nuts:
                if "/ReloadedNuts/" not in path or path in proxies:
                    continue
                nut = self.stage.GetPrimAtPath(path)
                refs = nut.GetMetadata("references") if nut else None
                items = list(refs.GetAddedOrExplicitItems()) if refs else []
                if not items:
                    continue
                name = path.rsplit("/ReloadedNuts/", 1)[-1].replace("/", "_")
                proxy = UsdGeom.Xform.Define(self.stage, "%s/NutVisuals/%s" % (self.env.ROOT, name))
                visual = self.stage.DefinePrim(proxy.GetPath().AppendChild("Visual"))   # 자기 자세 연산을 그대로 둔다
                visual.GetReferences().AddReference(items[0].assetPath, Sdf.Path("/Nut/Visual"))
                for part, material in (("Hex", "Zinc"), ("Cone", "MachinedAlloy")):
                    mesh = self.stage.GetPrimAtPath(visual.GetPath().AppendChild(part))
                    if mesh:
                        mesh.CreateRelationship("material:binding").SetTargets([Sdf.Path("/Looks/" + material)])
                vis = self.stage.GetPrimAtPath(path + "/Visual")
                if vis:
                    UsdGeom.Imageable(vis).MakeInvisible()
                proxies[path] = (proxy.AddTranslateOp(), proxy.AddOrientOp())
        api = self.env.cell.api
        for path, (op_t, op_q) in proxies.items():
            r = api.get_rigidbody_transformation(path)
            if r.get("ret_val"):
                x, y, z, w = r["rotation"]
                op_t.Set(Gf.Vec3d(*r["position"]))
                op_q.Set(Gf.Quatf(float(w), float(x), float(y), float(z)))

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

    def _car_bodies(self):
        """도킹 전 키네마틱으로 둘 몸체: 차체와 각 코너의 너클·허브(벨트 위 바퀴·타이어는 셀 안 일이라 제외)."""
        from pxr import Usd, UsdPhysics
        root = self.env.ROOT
        out = []
        car = self.stage.GetPrimAtPath(root + "/CN7")
        if car and car.HasAPI(UsdPhysics.RigidBodyAPI):
            out.append(car)
        for w in WHEELS:
            top = self.stage.GetPrimAtPath(root + "/" + w)
            for prim in (Usd.PrimRange(top) if top else []):
                if prim.GetName() in ("Wheel", "Tire"):
                    continue
                if prim.HasAPI(UsdPhysics.RigidBodyAPI) and "/Wheel/" not in str(prim.GetPath()) \
                        and "/Tire/" not in str(prim.GetPath()):
                    out.append(prim)
        return out

    def hold_car(self):
        """셀 입구 전: 물리 차·허브를 키네마틱으로(물리는 셀 안에서만, 2026-11-30). AMR이 셀 입구(게이트 단계)에 오면
        amr.Amr가 release_car로 원래 값을 되돌린다(도킹 때도 한 번 더 확인)."""
        from pxr import UsdPhysics
        self.car_kinematic, self.car_ccd = {}, []
        self.car_seated = None                              # 다음 차: 셀 입구에서 그 차 어긋남으로 다시 놓는다
        with self.edit():
            for prim in self._car_bodies():
                attr = UsdPhysics.RigidBodyAPI(prim).GetKinematicEnabledAttr()
                self.car_kinematic[str(prim.GetPath())] = bool(attr.Get()) if attr else False
                if _no_ccd(prim):
                    self.car_ccd.append(str(prim.GetPath()))
                UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr(True)
        carb.log_warn("[CellGraph] 도킹 전: 물리 차·허브 %d개 키네마틱" % len(self.car_kinematic))

    def seat_car(self, dx, dy, dyaw):
        """키네마틱일 때(셀 입구 전): 물리 차·너클·허브를 B 공칭 자리에서 AMR 기준 (dx, dy, dyaw)만큼 강체로 옮긴다.
        모두 같은 변환이라 서스펜션·베어링 조인트는 그대로 맞는다. 벨트 위 바퀴·타이어는 옮기지 않는다."""
        import math

        from pxr import Gf, UsdGeom
        if getattr(self, "car_seated", None) is not None or not getattr(self, "car_kinematic", None):
            return
        nominal = self.__dict__.setdefault("_car_nominal", {})    # 처음 본 B 공칭 자세(다음 차도 여기서 옮긴다)
        x0, y0, yaw0 = self.deck()
        wx = math.cos(yaw0) * dx - math.sin(yaw0) * dy
        wy = math.sin(yaw0) * dx + math.cos(yaw0) * dy
        rot = Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(dyaw))
        pivot = Gf.Vec3d(x0, y0, 0.)
        with self.edit():
            for prim in self._car_bodies():
                ops = {op.GetOpName(): op for op in UsdGeom.Xformable(prim).GetOrderedXformOps()}
                t, q = ops.get("xformOp:translate"), ops.get("xformOp:orient")
                if t is None or q is None:
                    continue
                t0, qv = nominal.setdefault(str(prim.GetPath()), (t.Get(), q.Get()))
                p = rot.TransformDir(Gf.Vec3d(t0) - pivot) + pivot + Gf.Vec3d(wx, wy, 0.)
                t.Set(type(t0)(p))
                new = rot.GetQuat() * Gf.Quatd(qv.GetReal(), Gf.Vec3d(qv.GetImaginary()))
                q.Set(type(qv)(new.GetReal(), type(qv.GetImaginary())(*new.GetImaginary())))
        self.car_seated = (dx, dy, dyaw)
        carb.log_warn("[CellGraph] 물리 차 자리: B 기준 x %+.1f mm, y %+.1f mm, yaw %+.2f° (AMR 위 실제 어긋남)"
                      % (dx * 1e3, dy * 1e3, math.degrees(dyaw)))

    def release_car(self):
        from pxr import UsdPhysics
        with self.edit():
            for path, value in getattr(self, "car_kinematic", {}).items():
                prim = self.stage.GetPrimAtPath(path)
                if prim:
                    UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr(value)
            from pxr import PhysxSchema
            for path in getattr(self, "car_ccd", []):          # hold_car가 끈 CCD를 되돌린다(다시 동적 몸체)
                prim = self.stage.GetPrimAtPath(path)
                if prim:
                    PhysxSchema.PhysxRigidBodyAPI(prim).GetEnableCCDAttr().Set(True)
        self.car_kinematic, self.car_ccd = {}, []

    def activate(self):
        self.release_car()                                  # 셀 안: 차·허브 물리 다시 켬
        self._show(True)
        self.active = True
        self.phase = STATION
        self.record_fasten("cell_phase", phase=STATION)
        carb.log_warn("[CellGraph] B 도킹: 물리 설비로 교대")
        if self.action_seen is not None:                    # action 감지를 못 한 채 B에 닿았다: 감지기를 닫고 바로 시작
            self.action_seen.close()
            self.action_seen = None
        if self.inspection is None:                         # 첫 차는 action 시작 때 이미 시작했다
            self._start_inspection()

    # ---- 배출구 판별 (isaac/tire_station/live.py) ----
    def _now(self):
        import omni.timeline
        return omni.timeline.get_timeline_interface().get_current_time()

    def _start_inspection(self):
        if not OUTLET_INSPECT:
            return
        try:
            # 판별 창: 편집 화면과 녹화(CN7_RECORD=1) 때 띄운다. 녹화 재생 화면 맞춤만 쓸 때는 끈다(2026-12-03 사용자)
            from tire_station.live import LiveOutletInspection
            self.inspect_car += 1
            if self.inspection is not None:
                self.inspection.close()
            seed = None if OUTLET_DEFECT_SEED is None else "%s/%d" % (OUTLET_DEFECT_SEED, self.inspect_car)
            self.inspection = LiveOutletInspection(self.stage, self.stations, self.inspect_car, start=self._now(),
                                                   defect_rate=OUTLET_DEFECT_RATE, seed=seed,
                                                   monitor=_gui() and (os.environ.get("CN7_CAPTURE_VIEW") != "1"
                                                                     or os.environ.get("CN7_RECORD") == "1"))
            bad = {t: d for t, d in self.inspection.truth.items() if d}
            carb.log_warn("[CellGraph] 배출구 판별 시작: 차 %d, 결함 타이어 %s" % (self.inspect_car, bad or "없음"))
        except Exception as error:      # 판별이 안 돼도 공정은 돈다
            carb.log_error("[CellGraph] 배출구 판별 끔: %s" % error)
            self.inspection = None
            self._show_b1_tires(True)   # action 전에 숨긴 타이어를 돌려놓아 장착이 빈 벨트를 찍지 않게 한다

    def _show_b1_tires(self, on):
        """B1 자리 실제 타이어(+휠) 보이기. 물리는 그대로 둔다(live.py _set_real과 같은 방식)."""
        for w in WHEELS:
            for path in (self.stations[w].tire, self.stations[w].wheel):
                prim = self.stage.GetPrimAtPath(path)
                if prim:
                    img = self.UsdGeom.Imageable(prim)
                    img.MakeVisible() if on else img.MakeInvisible()

    def _inspection_tick(self):
        watch = self.action_seen
        if watch is not None and self.inspection is None and (watch.started or watch.failed):
            self.action_seen = None
            watch.close()
            carb.log_warn("[CellGraph] amr_task 시작 감지: 타이어 4개 배출 시작" if watch.started else
                          "[CellGraph] action 감지 실패: 타이어 배출 시작")
            self._start_inspection()
        if self.inspection is None:
            return
        try:
            for kind, tid in self.inspection.step(self._now()):
                truth = self.inspection.truth.get(tid)
                if kind in ("reject", "timeout") or (kind == "pass" and truth):
                    carb.log_warn("[CellGraph] 배출구 판별 %s: %s (정답 %s)" % (kind, tid, truth or "정상"))
        except Exception as error:
            carb.log_error("[CellGraph] 배출구 판별 오류, 끔: %s" % error)
            self.inspection.abort()             # 숨긴 B1 타이어를 다시 보인다(안 하면 장착 집기 비전이 빈 벨트를 찍음)
            self.inspection = None

    def _schedule_release(self):
        """_release_next_car를 물리 스텝 밖(다음 앱 업데이트)에서 한 번 부른다."""
        import omni.kit.app

        def once(_):
            self._release_sub = None
            try:
                self._release_next_car()
            except Exception as error:
                import traceback
                traceback.print_exc()
                self.fail("next car: %s" % error)
        self._release_sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(once)

    def _schedule_freeze(self):
        """물리 스텝 밖(다음 앱 업데이트)에서 freeze_payload를 한 번 부른다(스텝 안에서 prim을 지우면 위험)."""
        import omni.kit.app

        def once(_):
            self._freeze_sub = None
            try:
                self.freeze_payload()
            except Exception as error:
                carb.log_error("[CellGraph] 차 짐 멈춤 실패: %s" % error)
        self._freeze_sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(once)

    def freeze_payload(self):
        """AMR이 떠나고 체결이 모두 끝난 뒤(공정 결과 확정): 숨긴 물리 차·허브·바퀴·타이어·너트와 B의 물리 AMR을
        키네마틱으로 바꿔 PhysX가 더 계산하지 않게 한다. 보이는 차(Fitted 사본)는 AMR이 싣고 간다. 설비 레이어에 쓰므로 Stop 때
        되돌아간다(2026-11-30 결정 A: 공정이 끝난 물체만 멈춤, 결과 영향 없음 — 정지 상태에서도 0.15배였다)."""
        from pxr import Usd, UsdPhysics
        root = self.env.ROOT
        paths = [root + "/CN7", root + "/DockedAMR", root + "/DockLift", "/World/ReloadedNuts"]
        paths += [root + "/" + w for w in WHEELS]
        paths += [f"/World/{side}FastenRobot/Head/Axis_{i}/Nut" for side in ("Left", "Right") for i in range(5)]
        # prim을 지우면(비활성) 텐서 뷰(캐리지 이동)가 무효가 될 수 있어, 키네마틱으로만 바꾼다(속성 변경, 구조 변화 없음):
        # 키네마틱끼리·정적과는 접촉을 계산하지 않고 동역학도 풀지 않는다
        # 다음 차 전륜용으로 장전한 너트(R 재장전, 로봇 헤드에 관절로 붙어 캐리지와 함께 움직인다)는 멈추지 않는다
        loaded = {n for f in self.fasten.values() if f.load for n in f.load[0]}
        self._frozen_prev = {}                            # path → (원래 키네마틱, CCD를 껐는가): next_car가 되돌린다
        n = 0
        with Usd.EditContext(self.stage, self.layer):
            for path in paths:
                top = self.stage.GetPrimAtPath(path)
                if not top:
                    continue
                for prim in Usd.PrimRange(top):
                    if prim.HasAPI(UsdPhysics.RigidBodyAPI) and str(prim.GetPath()) not in loaded:
                        attr = UsdPhysics.RigidBodyAPI(prim).GetKinematicEnabledAttr()
                        kin = bool(attr.Get()) if attr else False
                        ccd = _no_ccd(prim)               # 키네마틱 + CCD는 PhysX가 거부(오류 로그)한다
                        self._frozen_prev.setdefault(str(prim.GetPath()), (kin, ccd))
                        UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr(True)
                        n += 1
        self.frozen = True
        carb.log_warn("[CellGraph] 공정 끝난 차 짐 몸체 %d개를 키네마틱으로(물리 계산 제외)" % n)

    def deactivate(self):
        if VIS_DIAG:
            self.__dict__["_diag_wheels"] = {w: self.env.pose(self.stations[w].wheel)[1] for w in WHEELS}
        self._hide_payload()
        self.active = False
        self.phase = "done"
        if self.inspection is not None:
            self.inspection.close()
            self.inspection = None

    # ---- 차 교대 (2026-12-05 차 여러 대: B의 물리 몸체 한 벌을 차마다 되돌려 다시 쓴다) ----
    # 설비 레이어를 떼고 다시 만들면 PhysX가 장면 전체를 다시 읽어 크래시했다(spike8). 여기서는 prim을 지우거나
    # 끄지 않고 속성만 바꾼다: 키네마틱, xformOp 자세, 가시성, jointEnabled.
    NEXT_CAR_SETTLE_S = .5            # 되돌린 키네마틱 몸체가 멈춘 뒤(속도 0) 동적으로 되돌리기까지 기다리는 시간

    def _snapshot_car(self):
        """bind 직후 차·너클·허브·바퀴·타이어의 xformOp 값(B 공칭 자리·벨트 대기 자리)을 기억한다."""
        from pxr import UsdGeom
        bodies = [str(p.GetPath()) for p in self._car_bodies()]
        bodies += [self.stations[w].wheel for w in WHEELS] + [self.stations[w].tire for w in WHEELS]
        snap = {}
        for path in bodies:
            prim = self.stage.GetPrimAtPath(path)
            if prim:
                snap[path] = {op.GetOpName(): op.Get() for op in UsdGeom.Xformable(prim).GetOrderedXformOps()}
        self._car_snapshot = snap
        self.car_no = 1

    def _author(self, attr, value):
        """값을 가장 강한 의견이 있는 쪽에 쓴다: session에 있으면 session, 아니면 설비 레이어(session 값이 설비 레이어를
        가리면 되돌린 자세가 보이지 않는다, 2026-11-30 재장전 너트)."""
        from pxr import Usd
        stack = attr.GetPropertyStack(Usd.TimeCode.Default())
        session = self.stage.GetSessionLayer()
        layer = session if stack and stack[0].layer == session else self.layer
        with Usd.EditContext(self.stage, layer):
            attr.Set(value)

    def next_car(self, seed=None):
        """1단계(앱 틱, 물리 스텝 밖): 끝난 차의 체결 관절을 끄고, 쓴 너트를 치우고, 차·허브·바퀴·타이어를 처음
        자리로 되돌리고(키네마틱 그대로), 장착·체결 상태를 다음 차용으로 비운다. 2단계(_release_next_car)는
        NEXT_CAR_SETTLE_S 뒤 물리를 다시 켜고 배출구 판별을 시작한다."""
        import random

        from pxr import Gf, Usd, UsdGeom, UsdPhysics
        k = getattr(self, "car_no", 1)
        rng = random.Random("%s-car%d" % (self.env.seed if seed is None else seed, k + 1))
        used = set()
        with self.edit():
            # 1. 끝난 차의 체결 관절(허브-너트·허브-림)을 끈다. 그 너트들은 '쓴 너트'
            roots = {f.task.joints for f in self.fasten.values()}
            for root in roots:
                top = self.stage.GetPrimAtPath(root)
                it = iter(Usd.PrimRange(top)) if top else iter(())
                for prim in it:
                    if prim.GetName().startswith("Car") and str(prim.GetPath()) != root:
                        it.PruneChildren()                   # 다른 차의 관절 묶음(이미 꺼짐)
                        continue
                    if prim.IsA(UsdPhysics.Joint):
                        self._author(UsdPhysics.Joint(prim).GetJointEnabledAttr(), False)
                        if prim.GetName().startswith("Nut_"):
                            used.update(str(t) for t in UsdPhysics.Joint(prim).GetBody1Rel().GetTargets())
            # 2. 쓴 너트: 키네마틱 그대로 바닥 아래 각자 다른 자리로(다음 차 허브 스터드에 닿지 않게), 숨김
            for i, path in enumerate(sorted(used)):
                prim = self.stage.GetPrimAtPath(path)
                if not prim:
                    continue
                UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr(True)
                ops = {op.GetOpName(): op for op in UsdGeom.Xformable(prim).GetOrderedXformOps()}
                t = ops.get("xformOp:translate")
                if t is not None:
                    v = t.Get()
                    self._author(t.GetAttr(), type(v)(Gf.Vec3d(-8. + .15 * (i % 40), -4. - .15 * (i // 40), -3. - k)))
                UsdGeom.Imageable(prim).MakeInvisible()
                self._frozen_prev.pop(path, None)
            # 3. 차·너클·허브·바퀴·타이어를 처음 자리로. 타이어(바퀴+링)는 벨트 위 회전각만 새로 뽑는다
            tires = {self.stations[w].wheel: w for w in WHEELS}
            tires.update({self.stations[w].tire: w for w in WHEELS})
            yaw = {w: rng.uniform(-180., 180.) for w in WHEELS}
            for path, ops0 in self._car_snapshot.items():
                prim = self.stage.GetPrimAtPath(path)
                if not prim:
                    continue
                ops = {op.GetOpName(): op for op in UsdGeom.Xformable(prim).GetOrderedXformOps()}
                for name, value in ops0.items():
                    op = ops.get(name)
                    if op is None or value is None:
                        continue
                    if path in tires and name == "xformOp:orient":
                        r = Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw[tires[path]]).GetQuat()
                        q = r * Gf.Quatd(value.GetReal(), Gf.Vec3d(value.GetImaginary()))
                        value = type(value)(q.GetReal(), type(value.GetImaginary())(*q.GetImaginary()))
                    self._author(op.GetAttr(), value)
            # 3b. 언도크 때 숨긴 휠·타이어: 숨김 값이 session에 쓰였으면 판별이 설비 레이어에 쓰는 '보임'을 가린다
            #     (spike9: 차 2 타이어가 계속 안 보여 집기 비전 '구멍 후보 0개'). session 값을 지우고 설비 레이어가 정한다
            session = self.stage.GetSessionLayer()
            for path in tires:
                prim = self.stage.GetPrimAtPath(path)
                attr = UsdGeom.Imageable(prim).GetVisibilityAttr() if prim else None
                if attr:
                    with Usd.EditContext(self.stage, session):
                        attr.Clear()
            # 4. 다음 차 체결 관절 묶음
            for f in self.fasten.values():
                f.task.joints = "/World/FastenedJoints/Car%d" % (k + 1)
                f.metrics, f.locked = {}, []
        # 5. 벨트 대기열·스테이션·집기 존
        from cell_runtime.mount import cell_layout
        with self.edit():
            for side in {s.side for s in self.stations.values()}:
                end = cell_layout._SIDES.get(side)
                if end is not None:
                    end.picked = set()
                    end.run(True)
        for s in self.stations.values():
            s.phase, s.timer, s.now = "queued", 0., 0.
            s.error = s.error_true = s.gap = s.center_error = 0.
            s.face_contact = s.face_contact_now = s.belt_contact = s.stop_contact = s.guide_contact = False
            s.conveyed_distance = s.max_lateral_travel = 0.
            s.interlocked = False
            z = s.zone
            z.state, z.timer, z.still, z._last = "queued", 0., 0., None
        # 6. 장착 로봇: 결과·단계를 비우고 앞바퀴로
        front = self.env.stations(front=True)
        for u in self.units.values():
            u.results, u.result, u.fail_reason, u.mounted_station = {}, "incomplete", None, None
            u.phase, u._prog, u.trace = "wait_tire", None, []
            u.station = front[u.side]
            for name in ("above", "clear", "up", "pre", "base_goal"):
                if hasattr(u, name):
                    setattr(u, name, None)
            u.lifted = False
        for name in ("hub_design", "dock_err", "_car0"):
            self.env.__dict__.pop(name, None)
        self.env._local = {}
        self.mount_last = {"L": None, "R": None}
        self.mount_job = {"L": None, "R": None}
        self.premove = {}
        self.car_no = k + 1
        self.renewing = True
        self._settle_left = self.NEXT_CAR_SETTLE_S
        carb.log_warn("[CellGraph] 차 %d → %d: B 물리 몸체 되돌림(쓴 너트 %d개 치움, 키네마틱 유지 %.1f s)"
                      % (k, k + 1, len(used), self.NEXT_CAR_SETTLE_S))

    def _release_next_car(self):
        """2단계(앱 틱): 얼릴 때 바꾼 키네마틱·CCD를 되돌리고(쓴 너트 제외) 다음 차를 받을 준비를 한다."""
        from pxr import PhysxSchema, UsdPhysics
        with self.edit():
            for path, (kin, ccd) in self._frozen_prev.items():
                prim = self.stage.GetPrimAtPath(path)
                if not prim:
                    continue
                UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr(kin)
                if ccd:
                    PhysxSchema.PhysxRigidBodyAPI(prim).GetEnableCCDAttr().Set(True)
            self._frozen_prev = {}
            self.frozen = False
            self.freeze_pending = False
            self.phase = "idle"
            self.renewing = False
            if OUTLET_INSPECT:
                self._show_b1_tires(False)      # 판별을 시작하면 live.py가 숨긴 채 이어받고 통과한 타이어부터 보인다
                self._start_inspection()
            else:
                self._show_b1_tires(True)
        carb.log_warn("[CellGraph] 차 %d: B 물리 몸체 다시 켬, 다음 차를 받을 준비" % self.car_no)

    # ---- 상태 ----
    def deck(self):
        """물리 AMR (x, y, yaw)."""
        R, p = self.env.pose(self.env.ROOT + "/DockedAMR")
        return float(p[0]), float(p[1]), float(np.arctan2(R[1, 0], R[0, 0]))

    @property
    def stationary(self):
        return self.active and self.phase == STATION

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

    def base_at(self, side, pos):
        """그 쪽 장착 로봇 베이스(World)가 캐리지 위치 pos에서 있을 자리."""
        car0 = np.array([self.rail_cfg["p0_x"], 2.5 if side == "L" else -2.5, 0.])
        return car0 + np.array([float(self.rail_cfg["positions"][pos]), 0., 0.]) + self.mount_offset.get(side, 0.)

    def rail_target(self, side):
        """이동 중이면 가는 위치, 아니면 None."""
        r = self.rail.get(side)
        return None if r is None or r["gen"] is None else r["target"]

    def pick_ready(self, side):
        """장착 로봇이 벨트 정지점에서 집을 수 있는 캐리지 위치인가(평벨트: P+). 배출구 판별을 켰으면 그 쪽 타이어가
        모두 통과(불량은 교체 통과)해야 집는다."""
        if self.inspection is not None and not self.inspection.cleared(side):
            return False
        if self.inspection is None and self.action_seen is not None:
            # 첫 차 배출을 기다리는 동안(amr_task 시작 전)은 B1 타이어가 숨겨져 있다: 집으면 빈 벨트를 찍어
            # '구멍 후보 0'으로 실패한다(2026-12-04 Isaac PC 실행, sim 6 s에 좌우 모두)
            return False
        return self.rail_pos(side) == self.rail_cfg.get("pick", "P0")

    def hub_ready(self, kind, wheel, step):
        """그 로봇이 그 바퀴의 허브 쪽 작업을 지금 할 수 있는 위치인가."""
        side = wheel[-1]
        return interlock.hub_ready(kind, wheel, step, self.stationary, self.rail_pos(side), self.frail_pos(side),
                                   lambda: self.wheel_released(wheel))

    # ---- 체결 캐리지 ----
    fasten_need = staticmethod(interlock.fasten_need)

    def frail_pos(self, side):
        r = self.frail.get(side)
        return None if r is None or r["gen"] is not None else r["pos"]

    def wheel_released(self, wheel):
        """장착 로봇이 그 바퀴를 놓았고(놓기 끝·홈·판정 또는 판정 결과 있음) 팔이 차 통과 영역 밖인가."""
        side = wheel[-1]
        u = self.units[side]
        return interlock.wheel_released(u.results.get(wheel), getattr(u.station, "name", None), wheel,
                                        self.mount_last[side], lambda: self.arm_clear_y(side, "mount"))

    def gap_ok(self, side, mount_to=None, fasten_to=None):
        """같은 레일의 두 베이스가 이동 전후 모두 min_gap 이상 떨어지고 장착이 -x 쪽인가(가는 중인 목표도 포함)."""
        r, f = self.rail[side], self.frail[side]
        return interlock.gap_ok(self.rail_cfg, r["x"], f["x"], self.rail_target(side),
                                f["target"] if f["gen"] is not None else None, mount_to, fasten_to)

    def fasten_prepare(self, side, wheel, step):
        """체결 명령이 기다리는 동안 부른다: 체결 캐리지를 그 바퀴 위치로 옮긴다(로봇이 PARK·대기, 간격이 되면)."""
        if self.fault:
            return
        need = self.fasten_need(wheel, step)
        r = self.frail[side]
        if r["gen"] is not None or r["pos"] == need:
            return
        f = self.fasten[side]
        if not interlock.fasten_idle(f.state, f.operation, f.return_to_park):
            return
        if not self.gap_ok(side, fasten_to=need):
            return
        self.frail_move(side, need)

    def frail_move(self, side, pos):
        r = self.frail[side]
        target = float(self.rail_cfg["fasten_positions"][pos])
        r["gen"] = self._frail_gen(side, r["x"], target, pos)
        r["target"] = pos
        if pos == "R":
            self._fasten_premove(side, target - r["x"], "P0")   # 재장전 위치(예전 P0 배치)로 가는 동안 매거진 위로
        carb.log_warn("[CellGraph] 체결 캐리지 %s %s → %s" % (side, r["pos"], pos))

    def _frail_gen(self, side, x0, x1, pos):
        r = self.frail[side]
        view = r["view"]
        start = np.array(view.get_transforms(), float)
        idx = np.arange(len(start), dtype=np.int32)
        T = max(float(self.rail_cfg.get("accel_s", 1.)), 1.875 * abs(x1 - x0) / float(self.rail_cfg["speed"]))
        n = max(1, int(T / self.env.DT))
        for i in range(1, n + 1):
            s = i / n
            s = 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5
            x = start.copy()
            x[:, 0] += (x1 - x0) * s
            view.set_kinematic_targets(x.astype(np.float32), idx)
            yield
        for _ in range(int(.2 / self.env.DT)):
            yield
        r["x"], r["pos"] = x1, pos

    def arm_clear_y(self, side, kind):
        """그 쪽 로봇(kind "mount"|"fasten") 팔·툴의 차 쪽 끝 |y| (PhysX 자세). 작을수록 차에 가깝다."""
        if kind == "mount":
            u = self.units[side]
            paths = [u.prefix + "/Arm/link%d" % i for i in (3, 4, 5, 6)] + [u.prefix + p for p in ("/Tool", "/JawR", "/JawL", "/JawB")]
        else:
            robot = self.fasten[side].task.robot
            paths = [robot + "/link_%d" % i for i in (3, 4, 5, 6)] + [self.fasten[side].task.tcp]
        ys = []
        for path in paths:
            r = self.env.cell.api.get_rigidbody_transformation(path)
            if r.get("ret_val"):
                ys.append(abs(float(r["position"][1])))
        return min(ys) if ys else 9.

    def can_move_rail(self, side):
        """(ok, 사유). 그 쪽 두 로봇이 쉬거나, 장착 로봇이 놓고 후퇴한 뒤 홈으로 가는 중(관절 이동만)이고 팔이 차 통과 영역
        밖일 때. 홈 복귀와 캐리지 이동을 겹친다(2026-11-30)."""
        ready = self.ready and side in self.rail
        u = self.units.get(side) if ready else None
        return interlock.can_move_rail(
            self.fault, ready, ready and self.rail[side]["gen"] is not None, bool(u and u.busy()),
            self.mount_job.get(side), self.mount_last.get(side), bool(getattr(u, "lifted", False)),
            lambda: self.arm_clear_y(side, "mount"))

    def rail_move(self, side, pos):
        r = self.rail[side]
        target = float(self.rail_cfg["positions"][pos])
        r["gen"] = self._rail_gen(side, r["x"], target, pos)
        r["target"] = pos
        carb.log_warn("[CellGraph] 캐리지 %s %s → %s" % (side, r["pos"], pos))

    def _fasten_premove(self, side, dx, pos):
        """캐리지가 P0(재장전 위치)로 가는 동안 체결 로봇이 매거진 위 준비 자세로 미리 간다. 자세는 도착할 베이스
        기준으로 풀고, 경로는 체결 컨트롤러의 계획기로 만든다(관절 이동, 매거진은 레일 바깥이라 차 쪽으로 가지 않음).
        재장전 명령이 오면 RELOAD_PLAN이 이 자세(self.q)에서 시작한다."""
        import dataclasses
        f = self.fasten[side]
        if pos != "P0" or f.state != "DONE" or f.operation != "fasten":
            return
        try:
            _, F = _imports()
            obs = f.task.observe()
            base = F.Pose(obs.base.xyz + np.array([dx, 0., 0.]), obs.base.rotation)
            dest = dataclasses.replace(obs, base=base)
            label = "Left" if f.task.side > 0 else "Right"
            cache = self.UsdGeom.XformCache()
            tops = []
            for i in range(5):
                outlet = self.UsdGeom.Cylinder.Get(self.stage, f"/World/{label}NutMagazine/Outlet_{i}")
                tops.append(f.task.get_world_pose(str(outlet.GetPath()), cache).point(
                    [0., 0., outlet.GetHeightAttr().Get() / 2]))
            tcp = np.mean(tops, axis=0) + np.array([0., 0., .015])
            rotation = np.diag([1., -1., -1.])
            reach = np.linalg.norm(obs.tcp.xyz - obs.flange.xyz)
            pre = tcp - rotation[:, 2] * reach + np.array([0., 0., .12])
            q_pre = f.solve(dest, pre, rotation, fallback=True)
            f.queue_motion(f.plan_motion(dest, q_pre, transit=True))
            self.premove[side] = True
            carb.log_warn("[CellGraph] 체결 %s 재장전 준비 자세로 미리 이동(캐리지 → %s)" % (side, pos))
        except Exception as error:                        # 미리 움직이기는 선택: 실패하면 원래대로 도착 뒤 계획
            carb.log_warn("[CellGraph] 체결 %s 미리 이동 생략: %s" % (side, error))

    def _lift_clear(self, u):
        """집기 직후(벨트 위 50 mm, 아직 V-stop·가이드 안)면 먼저 transfer 첫 동작처럼 250 mm 위로 올린다.
        그대로 옆으로 움직이면 가이드에 걸려 타이어가 그리퍼에서 빠졌다(2026-11-29, 휠이 컨베이어 끝에 남음)."""
        yield from u.move_line(u.R_pick, u.clear, u.up, .25)
        u.clear = np.array(u.up, float).copy()              # transfer의 clear → up 구간은 제자리

    def _rail_gen(self, side, x0, x1, pos):
        r = self.rail[side]
        u = self.units[side]
        if self.mount_last[side] == "pick" and getattr(u, "up", None) is not None and self.mount_job[side] != "stage":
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
        self.units[side].base_goal = None

    def can_leave(self, station):
        """(ok, 사유). 이동 전 완료·안전·적재 유지 조건 (AGENTS.md).
        캐리지는 시작 위치로 돌아오지 않아도 된다: 두 로봇이 PARK·홈이면 팔이 차 통과 영역(|y| < 1.06 m) 밖이고,
        캐리지 줄(y ±2.5)은 전방 출차 경로와 겹치지 않는다. 복귀는 출차와 동시에 한다(사이클 단축)."""
        arm_ys = [lambda s=side, k=kind: self.arm_clear_y(s, k) for side in self.fasten for kind in ("fasten", "mount")]
        return interlock.can_leave(
            self.fault, self.stationary and self.phase == station, bool(self.busy_units()),
            lambda: [self.result(w) for w in WHEELS],
            lambda: [(f.state, f.operation, f.task.corner) for f in self.fasten.values()], arm_ys)

    # ---- 매 물리 스텝 ----
    def step(self, dt):
        if self.state == "built":
            self.steps_built += 1
            if self.steps_built >= BIND_AFTER_STEPS:
                from pxr import Usd
                try:
                    # bind가 만드는 값(체결 스핀들 TargetVelocity 등)도 step과 같은 설비 레이어에 써야 한다. session에
                    # 쓰면 step(설비 레이어)의 명령이 가려져 스핀들이 돌지 않았다(2026-11-30 RUN_DOWN timeout).
                    with Usd.EditContext(self.stage, self.layer):
                        self.bind()
                        self._snapshot_car()
                        if self.inspection is None and self.phase != "done":
                            # 첫 차 타이어는 amr_task action이 시작되면 1F 배출구에서 나와 판별을 거쳐 B1 자리로 간다
                            # (2026-12-01 Play 직후 → 2026-12-03 action 시작 때, CN7_OUTLET_ON_ACTION=0이면 Play 직후)
                            if OUTLET_ON_ACTION and OUTLET_INSPECT:
                                self.action_seen = _ActionWatch()
                                # action 전에는 B1 자리에 타이어가 없어야 한다(2026-12-03 사용자): 판별을 시작하면
                                # live.py가 숨긴 채 이어받고, 통과한 타이어부터 다시 보인다
                                self._show_b1_tires(False)
                            else:
                                self._start_inspection()
                except Exception as error:
                    import traceback
                    traceback.print_exc()
                    self.fail("bind: %s" % error)
            return
        if not self.ready:
            return
        from pxr import Usd
        if self.frozen:
            # 차 짐을 멈춘 뒤: 캐리지 복귀만(차·바퀴·허브·너트는 비활성, 장착·체결 로봇은 쉼)
            with Usd.EditContext(self.stage, self.layer):
                self._motion()
            if getattr(self, "renewing", False) and self._settle_left is not None:
                self._settle_left -= dt
                if self._settle_left <= 0.:
                    self._settle_left = None
                    self._schedule_release()
            return
        if (self.phase == "done" and not self.freeze_pending and all(
                f.state in ("DONE", "IDLE", "FAILED") for f in self.fasten.values())
                and not self.busy_units()):
            self.freeze_pending = True
            self._schedule_freeze()
        try:
            # 제어가 만드는 prim(재장전 너트·체결 관절 등)은 설비 레이어에 쓴다. 편집 대상이 session이면 재장전 너트의
            # 처음 자세가 session(가장 강함)에 남아, PhysX가 설비 레이어에 쓰는 자세를 가려 GUI에서 너트가 매거진에
            # 머물렀다(2026-11-30 CN7_VIS_DIAG: USD−PhysX 3.3 m). Stop 때 설비 레이어와 함께 지워진다.
            with Usd.EditContext(self.stage, self.layer):
                self.env.graph_step([self._motion] + [u.tick for u in self.units.values()] + [self._fasten_tick])
                self._inspection_tick()
                if FABRIC:
                    self._sync_nut_proxies()
                if getattr(self, "sensors", None) is not None:
                    self.sensors.step()
        except Exception as error:
            import traceback
            traceback.print_exc()
            self.fail("step: %s" % error)
        if VIS_DIAG:
            self._vis_diag()

    def _vis_diag(self):
        """진단 전용(CN7_VIS_DIAG=1, 제어 영향 없음): 휠·너트가 GUI에 보이는지와 USD(렌더) 위치 − PhysX 위치."""
        t = self.env.t
        nuts = self.__dict__.setdefault("_diag_nuts", {})
        for f in self.fasten.values():
            for i, n in enumerate(f.task.nuts):
                nuts.setdefault(n, "%s_%d" % (f.task.corner, i))
        if t < self.__dict__.get("_diag_next", 0.):
            return
        self._diag_next = t + VIS_DIAG
        from pxr import Usd
        xc = self.UsdGeom.XformCache(Usd.TimeCode.Default())
        out = []
        items = [(w, self.stations[w].wheel) for w in WHEELS] + [(v, k) for k, v in nuts.items()]
        for name, path in items:
            prim = self.stage.GetPrimAtPath(path)
            if not prim:
                out.append("%s:없음" % name)
                continue
            shown = self.stage.GetPrimAtPath(path + "/Visual") or prim      # 휠은 Visual 자식이 그려진다
            vis = self.UsdGeom.Imageable(shown).ComputeVisibility()
            pu = np.array(xc.GetLocalToWorldTransform(prim).ExtractTranslation())
            r = self.env.cell.api.get_rigidbody_transformation(path)
            d = (float(np.linalg.norm(pu - np.array(r["position"]))) * 1000) if r.get("ret_val") else -1.
            out.append("%s:%s%s,d%.0f" % (name, "V" if vis == "inherited" else "H", "" if prim.IsActive() else "(off)", d))
        for k, v in nuts.items():                          # 재장전 너트: 위치 값이 어느 레이어에 있는지 한 번
            if v.startswith("R") and not self.__dict__.setdefault("_diag_stack", {}).get(k):
                attr = self.stage.GetPrimAtPath(k).GetAttribute("xformOp:translate")
                if attr:
                    self._diag_stack[k] = True
                    carb.log_warn("[VISDIAG] session=%s plant=%s" % (
                        self.stage.GetSessionLayer().identifier, self.layer.identifier))
                    carb.log_warn("[VISDIAG] stack %s order=%s t=%s layers=%s edit=%s" % (
                        k, self.UsdGeom.Xformable(self.stage.GetPrimAtPath(k)).GetXformOpOrderAttr().Get(), attr.Get(),
                        [sp.layer.identifier.rsplit("/", 1)[-1] for sp in attr.GetPropertyStack()],
                        self.stage.GetEditTarget().GetLayer().identifier.rsplit("/", 1)[-1]))
        fs = {s: f.state for s, f in self.fasten.items()}
        carb.log_warn("[VISDIAG] t=%.1f fasten=%s %s" % (t, fs, " ".join(out)))
        # 펜스 진단: 캐리지 위치, 체결 헤드·장착 툴의 World 위치(x 범위가 펜스 x 6.62 / -4.55를 넘는지)
        arms = []
        for side in self.fasten:
            f, u = self.fasten[side], self.units[side]
            heads = {}
            for name, path in (("head", f.task.robot + "/Head"), ("f_l6", f.task.robot + "/link_6"),
                               ("tool", u.prefix + "/Tool"), ("m_l6", u.prefix + "/Arm/link6")):
                r = self.env.cell.api.get_rigidbody_transformation(path)
                if r.get("ret_val"):
                    heads[name] = [round(float(v), 2) for v in r["position"]]
            fr = self.frail.get(side, {})
            arms.append("%s rail=%s frail=%s %s" % (side, self.rail[side]["pos"] if self.rail[side]["gen"] is None else "->",
                                                     fr.get("pos") if fr.get("gen") is None else "->", heads))
        carb.log_warn("[VISDIAG] arms t=%.1f %s" % (t, " | ".join(arms)))

    def _motion(self):
        for side, r in self.rail.items():
            if r["gen"] is not None:
                try:
                    next(r["gen"])
                except StopIteration:
                    r["gen"] = None
                    carb.log_warn("[CellGraph] 캐리지 %s %s 도착 (x %+.3f)" % (side, r["pos"], r["x"]))
        for side, r in self.frail.items():
            if r["gen"] is not None:
                try:
                    next(r["gen"])
                except StopIteration:
                    r["gen"] = None
                    carb.log_warn("[CellGraph] 체결 캐리지 %s %s 도착 (x %+.3f)" % (side, r["pos"], r["x"]))
            # 후륜 체결 뒤 R에서 다음 차 전륜용 재장전까지 끝나 쉬면 시작 위치 F로 돌아간다(다음 차 전륜, 장착 캐리지가
            # P+로 돌아올 자리). 후륜 체결만 끝났을 때 돌아가면 재장전 명령이 다시 R로 불러야 하므로 재장전 뒤에만(2026-12-05)
            f = self.fasten[side]
            home = self.rail_cfg.get("fasten_home", "F")
            if (r["gen"] is None and r["pos"] != home and f.state == "DONE" and f.operation == "reload"
                    and f.task.corner.startswith("R") and self.gap_ok(side, fasten_to=home)):
                self.frail_move(side, home)

    def _fasten_tick(self):
        for side, f in self.fasten.items():
            if self.premove.get(side):
                if f.state == "DONE":
                    if f.move(self.env.DT):                 # 큐의 관절 경로를 끝까지
                        self.premove[side] = False
                else:
                    self.premove[side] = False              # 재장전이 시작되면 컨트롤러가 이어받는다
        for side, f in self.fasten.items():
            v = self.vision.get(side) if hasattr(self, "vision") else None
            if v is not None and v.view is not None:
                v.view.tick(self.env.DT)
            if self.fasten_log:
                self._record_fasten_state(side, f)
            if v is not None and (v.active or v.wants(f)):
                # 접근 직전: 비전 칸이 관측·합의 뒤 vision_target을 넣고 APPROACH로 돌려준다
                if v.active:
                    v.step(self.env.DT)
                else:
                    try:
                        v.begin()
                    except Exception as error:
                        v.fail(str(error))
                if self.fasten_log:
                    self._record_fasten_state(side, f)
                    if not v.active and v.trace.get("status") in ("agreed", "failed"):
                        self.record_fasten("vision", side=side, corner=f.task.corner, trace=v.trace)
                continue
            before = f.state
            f.update(self.env.DT)
            if self.fasten_log:
                self._record_fasten_state(side, f)
            if f.state != before and f.state in ("DONE", "FAILED"):
                carb.log_warn("[CellGraph] 체결 %s %s %s %s" % (f.task.corner, f.operation, f.state, f.message))

    def _record_fasten_state(self, side, controller):
        key = (controller.task.corner, controller.operation, controller.state)
        previous = self.fasten_log_state.get(side)
        if key != previous:
            self.fasten_log_state[side] = key
            self.record_fasten("controller_state", side=side,
                               previous_state=previous[2] if previous else None,
                               controller=controller.result())

    def _spindle_recorder(self, side, controller):
        def record(phase_s, command, turns, feed_error):
            self.record_fasten(
                "spindle_sample", side=side, corner=controller.task.corner, phase_s=phase_s,
                command_deg_s=command.tolist(), turns=turns.tolist(),
                axial_feed_error_mm=(feed_error * 1000).tolist(),
            )
        return record

    # 장착 로봇 이벤트 중 ROS(장착 feedback의 events)로 내보낼 핵심만(걸림·스터드 위상·실패·삽입 완료). laser_rel_* 같은
    # 측정 흔적은 초당 여러 개라 뺀다. 값: 같이 보낼 필드(2026-12-04).
    EVENT_FIELDS = {"pick_ready": (), "vision_failed": ("reason",), "stud_search": ("found", "searched_deg", "shots"),
                    "stud_phase": ("found", "shots", "first_deg", "final_deg"), "stud_unconfirmed": ("undo_deg", "after_deg"),
                    "jam_retry": ("attempt",), "jam_backed": ("backed_mm", "gap_back_mm"), "inserted": (),
                    "failed": ("reason", "message", "step")}

    def _on_mount_event(self, e):
        keys = self.EVENT_FIELDS.get(e.get("event"))
        if keys is None:
            return
        out = {"code": e["event"], "t": e.get("t"), "wheel": e.get("wheel")}
        out.update({k: e[k] for k in keys if k in e})
        # 새 그래프 노드(/wheel_cell/events)를 만들면 Replicator Orchestrator가 깨져 손목 카메라 촬영이 위험했다(2026-12-04
        # A/B: 노드 추가 시 OgnReadFabricTime 오류 4,800건, 뺀 실행은 0건) → 기존 feedback 토픽에 싣는다
        q = self.event_out["L" if e.get("side") == "Left" else "R"]
        q.append(out)
        while len(q) > 50:
            q.popleft()

    def record_fasten(self, event, **fields):
        """Write optional evidence outside the control path's decisions."""
        if not self.fasten_log:
            return
        try:
            row = {"event": event, "sim_s": self.env.t if self.env is not None else None,
                   "timeline_s": self._now(), **fields}
            with open(self.fasten_log, "a", encoding="utf-8") as log:
                log.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n")
        except (OSError, TypeError, ValueError) as error:
            carb.log_warn(f"[CellGraph] 체결 계측 기록 중단: {error}")
            self.fasten_log = None

