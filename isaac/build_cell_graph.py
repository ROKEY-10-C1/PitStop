"""셀 공정용 OmniGraph를 만든다 — 얇은 그래프 + 저장소 패키지 isaac/cell_runtime.

Isaac PC의 저장소 복제본에서 한 번 실행한다.

만드는 파일 (scene/ 아래, wheel_cell.usda는 그대로):
    cell_overlay.usda   덧씌움 레이어: AMR·행거·Fitted 휠/너트·그래프 /World/CellGraph,
                        체결 로봇 2대·너트 매거진(isaac/data/fasten/wheel_fasten_compact.usda 소형 헤드 참조), 물리 장면 /World/Live/Physics
    cell_scene.usda     여는 파일: subLayers = [cell_overlay.usda, wheel_cell.usda]
    장착 셀·차·AMR 물리 설비(physics.Cell)는 장면에 저장하지 않는다. Play 뒤 런타임이 만든다(cell_runtime/plant.py).
    cell_runtime.json   Runtime 설정: 경로(ROUTE)·로봇 칸·발행 노드 목록
    안전 라이다: /World/RosAmr/LidarFL·LidarRR(PhysX Lidar)

그래프 /World/CellGraph (Play하면 물리 스텝마다 돈다):
    Tick(OnPhysicsStep, 없으면 OnPlaybackTick) → Clock, 구독 노드들, Runtime
    구독 노드 X의 execOut → Rx_X (ScriptNode): 받은 메시지를 cell_runtime.receive()로 넘김
    Runtime (ScriptNode): cell_runtime.tick() — AMR 차량 제어(/amr_1/cmd_vel) + 물리 설비 + 로봇 칸(장착 2대·체결 2대, 실제 로봇)
        execOut      → Truth, Odom, Tf (매 스텝)
        tx_<발행 노드>(bool) → Gate_<노드>(Branch) → State_<로봇>, SafetyPub(/amr_1/safety),
                                                    HoldPub(/cell/hold_state), LiftPub(/amr_1/lift) (바뀔 때만)
        tx_ScanFL/RR(12.5 Hz) → Gate → ScanFL/RR(IsaacReadLidarBeams) → LaserFL/RR(/amr_1/scan_front_left·rear_right)
    구독 Hold(/cell/hold, std_msgs/Bool): true 일시정지, false 이어서 진행(cell_runtime/runtime.py)
    ScriptNode 본문은 scripts/node.py 하나이고, 로직은 저장소의 cell_runtime 패키지에 있다.
    코드를 고치면 Isaac PC 복제본에 올린 뒤 이 빌더를 다시 실행한다(VERSION이 바뀌어 모듈을 새로 읽음).
"""
import json
import math
import os
import sys
import time

import carb
import carb.settings
import omni.graph.core as og
import omni.kit.app
import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

HERE = os.path.dirname(os.path.abspath(__file__))   # isaac/ (cell_runtime·scripts가 있는 곳)

REPO = os.path.dirname(HERE)
if REPO not in sys.path:
    sys.path.insert(0, REPO)
from common.contract import WHEELS, robot_slots  # noqa: E402  (순수 모듈)
from common.amr_topics import amr_node, amr_prim, amr_topic  # noqa: E402  (AMR별 토픽·노드·prim, 2026-12-02)
SCENE_DIR = os.environ.get("CN7_SCENE_DIR") or os.path.join(REPO, "isaac", "scene")
BASE = "wheel_cell.usda"
OVERLAY = "cell_overlay.usda"
WRAPPER = "cell_scene.usda"
CONFIG = "cell_runtime.json"
GRAPH = "/World/CellGraph"
# 같은 LAN(FastDDS 허용 10.10.0.x)에 다른 PC의 셀이 domain 177로 떠 있으면 /clock·상태 토픽이 섞인다(2026-11-29).
# 혼자 시험할 때는 CN7_ROS_DOMAIN으로 다른 domain을 쓴다(시퀀서도 같은 값: tools/cell_sequencer.sh).
DOMAIN_ID = int(os.environ.get("CN7_ROS_DOMAIN", "103"))   # 기본 103(2026-12-03, 102는 다른 팀이 사용)
END_TIME_S = 1e6
EXTENSIONS = ("isaacsim.ros2.bridge", "isaacsim.ros2.nodes", "omni.graph.scriptnode", "isaacsim.sensors.physx")
VERSION = str(time.time())                      # 그래프 재생성 시 cell_runtime 모듈 다시 읽기
PHYSICS_TICK = "isaacsim.core.nodes.OnPhysicsStep"
PLAYBACK_TICK = "omni.graph.action.OnPlaybackTick"
SIM_TIME = "isaacsim.core.nodes.IsaacReadSimulationTime"
# 로봇 칸: 이름 → (cmd 토픽, state 토픽). 이름·명령 형식은 common/contract.py.
# 레일 셀: 차는 B에 한 번 도킹하고, 좌우 레일마다 장착 캐리지(P+/P0)와 체결 캐리지(F/R)가 따로 움직인다.
ROBOTS = robot_slots()                          # 장착·체결 좌우 + 레일 좌우 (common/contract.py)
RAIL_Y = 2.50                                   # process.ROBOT_BASE_Y (로봇 베이스 줄)
RAIL_X = (-4.2, 6.4)                            # 레일 길이(보이기)
CARRIAGE_P0_X = -0.33                           # 캐리지 원점 = P0의 장착 로봇 베이스(process.MOUNT_BASE_X)
CARRIAGES = {"L": "/World/RailLeft/Carriage", "R": "/World/RailRight/Carriage"}          # 장착 로봇 캐리지
# 체결 로봇은 같은 레일의 별도 캐리지(2026-11-30): 장착 로봇이 체결을 기다리지 않고 움직인다
FASTEN_CARRIAGES = {"L": "/World/RailLeft/FastenCarriage", "R": "/World/RailRight/FastenCarriage"}
FASTEN_P0_X = CARRIAGE_P0_X + 2.60                # 체결 캐리지 원점 = R 위치의 체결 로봇 베이스(예전 P0 배치)
MAGAZINE_OUT_Y = .75                            # 매거진을 레일 바깥쪽으로 옮기는 거리(m)
# 연속 신호 발행(cell_runtime/feedback.py): 장착·체결 팔 4대 joint_states, 6칸 feedback(JSON). 0이면 끈다
ARM_SLOTS = tuple(name for name in ROBOTS if not name.startswith("rail"))
JOINT_HZ = 50.
FEEDBACK_HZ = 10.


def feedback_topic(state_topic):
    return state_topic.rsplit("/", 1)[0] + "/feedback"         # mount_robot/left/state → …/feedback
# 체결 장면: 소형 5축 헤드(TCP 144 mm, jsy0605 2026-11-29 기본값). wheel_fasten.usda 위의 덧씌우기 레이어다.
FASTEN_SCENE = os.path.join(REPO, "isaac", "data", "fasten", "wheel_fasten_compact.usda")
FASTEN_PARTS = [f"/World/{side}{kind}" for side in ("Left", "Right") for kind in ("FastenRobot", "NutMagazine")]
# 공장 장면의 보이기용 체결 로봇·매거진 (참조한 물리 로봇으로 대신함)
FACTORY_FASTEN = [f"/World/Factory/{side}{kind}" for side in ("Left", "Right")
                  for kind in ("FastenRobot", "NutMagazine")]
CELL_PHYSICS = "/World/Live/Physics"            # physics.Cell이 쓰는 물리 장면 경로(같은 값으로 미리 만든다)
AMR = amr_prim(1)                               # AMR 1 prim(공정 기준 AMR). AMR k는 amr_prim(k)
AMR_SOURCE = "/World/Orders/CN7_001/Carrier/AMR"
CARS = [f"/World/Factory/LeftVehicleBuffer/Vehicle_{i}" for i in range(3)]
CORNERS = WHEELS
# 안전 라이다: Gazebo AMR과 같은 SICK S300 × 2 (isaac/scene_build/assets/kmp1500.urdf laser_front_left·
# laser_rear_right 장착 자세, Gazebo AMR 사양 270°·0.5°·0.1~30 m)
# 장면에 만드는 AMR 번호(1대 공정 (1,), 주문 공정 --agvs 3이면 AGVS_ORDER_MODE). AMR k의 토픽은 /amr_<k>/…, 그래프 노드는 amr_node(이름, k),
# prim은 amr_prim(k) (AMR 1은 예전 이름 그대로: common/amr_topics.py)
AGVS_ORDER_MODE = (1, 2, 3)                     # 주문 공정(2026-12-05): AGV 1~3이 충전 칸 1~3에서 대기
AGV_COUNT = int(globals().get("AGVS_ARG", 1))   # run_headless.py --agvs {1,3}. 1이면 지금 1대 공정 그대로
SCENE_AMRS = AGVS_ORDER_MODE if AGV_COUNT == 3 else (1,)
CAR_COUNT = int(globals().get("CARS_ARG", 1))   # 한 Play에서 처리할 차 수(run_headless.py --cars, 2026-12-05)


def amr_t(k, name):
    """그래프 노드 topicName: 앞 / 없는 /amr_<k>/<name>."""
    return amr_topic(k, name).lstrip("/")


LIDARS = [("LidarFL", "scan_front_left", (.92, .32, .20), 45.), ("LidarRR", "scan_rear_right", (-.92, -.32, .20), -135.)]
LIDAR_FOV, LIDAR_RES, LIDAR_RANGE = 270., .5, (.1, 30.)
AMR_FOOTPRINT = (-1.80, 1.80, -.44, .44)        # AMR 몸(2.0 × 0.8, physical_data.AMR_SIZE)과 행거(3.60 × 0.88)를 감싼 외형

# generic ROS2 노드의 QoS 문자열 (latched publisher/subscriber와 맞춤)
LATCHED_QOS = '{"history":"keepLast","depth":10,"reliability":"reliable","durability":"transientLocal","deadline":0.0,"lifespan":0.0,"liveliness":"systemDefault","leaseDuration":0.0}'


def load_route_config():
    """common.cell.process 값을 그래프 ScriptNode에 그대로 주입한다."""
    from common.cell import process as cell_process
    from common.cell.physical_data import AMR_ACCELERATION, AMR_LIFT_SPEED, AMR_SPEED_X, AMR_SPEED_Y

    offset = -cell_process.AMR_LIFT_ENTRY       # URDF lift_joint = 행거 높이 - entry
    route = {
        "gate_x": cell_process.AMR_GATE_X,
        "bay_y": cell_process.AMR_BAY_Y,
        "slot_x": list(cell_process.BUFFER_SLOT_X),
        "stops": {"B": cell_process.CELL_DOCK_X},       # 레일 셀: B에 한 번 도킹
        "exit_x": cell_process.EXIT_X,
        "return_x": cell_process.RETURN_X,
        # 공정 끝 주차: 서쪽 통로(-bay_y)에 가장 가까운 충전 칸
        "charge": (cell_process.CHARGE_BAY_X,
                   min(cell_process.CHARGE_BAY_YS, key=lambda y: abs(y + cell_process.AMR_BAY_Y))),
        "lift": {"entry": 0., "carry": cell_process.AMR_LIFT_CARRY + offset,
                 "work": offset, "stand": cell_process.BUFFER_CAR_Z + offset},
        "yaw": {"in": -math.pi / 2, "out": math.pi / 2},
        # 직진 1.0·옆 0.56 m/s·리프트 50 mm/s는 KUKA KMP 1500 카탈로그 최대값. 제자리 회전 0.2 rad/s는 카탈로그에 없어 추정
        "speed": {"x": AMR_SPEED_X, "y": AMR_SPEED_Y, "yaw": .20, "lift": AMR_LIFT_SPEED, "accel": AMR_ACCELERATION},
        "tol": {"pos": .005, "yaw": math.radians(.2)},
        "release_flags": ["work_complete", "robots_clear", "load_retained", "route_clear"],
    }
    route["start"] = (route["gate_x"], route["bay_y"], route["yaw"]["in"])
    route["safety"] = {
        "body": AMR_FOOTPRINT,
        "sensors": [{"path": f"{AMR}/{name}", "x": xyz[0], "y": xyz[1], "yaw": math.radians(yaw),
                     "fov": math.radians(LIDAR_FOV), "min": LIDAR_RANGE[0], "max": LIDAR_RANGE[1]}
                    for name, _, xyz, yaw in LIDARS],
    }
    return route


ROUTE = load_route_config()
ROUTE_WHEELBASE = 2.72                          # fitment.WHEELBASE (캐리지 P± 이동량)


def node_script(role):
    """ScriptNode 본문(scripts/node.py)에 저장소 경로·VERSION·설정 경로·역할을 채운다."""
    with open(os.path.join(HERE, "scripts", "node.py"), encoding="utf-8") as handle:
        text = handle.read()
    for key, value in (("@OMNIGRAPH_DIR@", HERE), ("@VERSION@", VERSION),
                       ("@CONFIG@", os.path.join(SCENE_DIR, CONFIG)), ("@ROLE@", role)):
        text = text.replace(key, value)
    return text


def write_config(tx_nodes):
    config = {
        "version": VERSION,
        "route": ROUTE,
        "robots": {name: {"cmd_node": "Cmd_" + name, "state_node": "State_" + name,
                          "cmd_topic": cmd, "state_topic": state, "real": True,
                          "fb_node": "Fb_" + name if FEEDBACK_HZ > 0 else None,
                          "joint_node": "JS_" + name if JOINT_HZ > 0 and name in ARM_SLOTS else None}
                   for name, (cmd, state) in ROBOTS.items()},
        "amrs": list(SCENE_AMRS),
        "cars": CAR_COUNT,
        "feedback": {"hz": FEEDBACK_HZ, "joint_hz": JOINT_HZ, "amr_node": "Fb_amr" if FEEDBACK_HZ > 0 else None},
        "tx_nodes": list(tx_nodes),
        "plant": {"buffer_car": CARS[0],
                  "out_dir": os.environ.get("CN7_OUT_DIR") or os.path.join(REPO, "isaac", "output"),
                  "rail": rail_config()},
    }
    path = os.path.join(SCENE_DIR, CONFIG)
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(config, handle, ensure_ascii=False, indent=1)
    return path


def ensure_physics_scene(stage):
    """물리 스텝 틱은 PhysicsScene이 있어야 돈다. physics.Cell과 같은 경로·값으로 미리 만든다(하나만 있게)."""
    from pxr import PhysxSchema
    for prim in stage.Traverse():
        if prim.GetTypeName() == "PhysicsScene" and str(prim.GetPath()) != CELL_PHYSICS:
            raise RuntimeError("다른 PhysicsScene이 있음: %s" % prim.GetPath())
    scene = UsdPhysics.Scene.Define(stage, CELL_PHYSICS)
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    options = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    options.CreateEnableGPUDynamicsAttr(False)
    options.CreateBroadphaseTypeAttr("MBP")
    options.CreateTimeStepsPerSecondAttr(240)
    options.CreateEnableCCDAttr(True)
    return CELL_PHYSICS


def fresh_layer(path):
    layer = Sdf.Layer.FindOrOpen(path) if os.path.exists(path) else None
    if layer:
        layer.Clear()
        return layer
    return Sdf.Layer.CreateNew(path)


def make_layers():
    base = os.path.join(SCENE_DIR, BASE)
    if not os.path.exists(base):
        raise RuntimeError("main 장면이 없음: " + base)
    meta = Sdf.Layer.FindOrOpen(base)
    overlay, wrapper = (fresh_layer(os.path.join(SCENE_DIR, name)) for name in (OVERLAY, WRAPPER))
    if not os.path.exists(FASTEN_SCENE):
        raise RuntimeError("체결 장면이 없음: " + FASTEN_SCENE)
    fps = meta.timeCodesPerSecond or 24.
    wrapper.subLayerPaths = ["./" + OVERLAY, "./" + BASE]
    wrapper.defaultPrim = "World"
    # fastening.py는 최상위 레이어의 fastenNutAsset으로 재장전 너트를 고른다(소형 헤드는 CompactFastenNut)
    nut = Sdf.Layer.FindOrOpen(FASTEN_SCENE).customLayerData.get("fastenNutAsset")
    if nut:
        wrapper.customLayerData = dict(wrapper.customLayerData, fastenNutAsset=nut)
    wrapper.timeCodesPerSecond = wrapper.framesPerSecond = fps
    wrapper.startTimeCode, wrapper.endTimeCode = 0., END_TIME_S * fps
    root = wrapper.pseudoRoot
    root.SetInfo("upAxis", "Z")
    root.SetInfo("metersPerUnit", 1.)
    wrapper.Save()
    overlay.Save()
    return wrapper, overlay


def box(stage, path, center, size, color):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    xform = UsdGeom.Xformable(cube)
    xform.AddTranslateOp().Set(Gf.Vec3d(*center))
    xform.AddScaleOp().Set(Gf.Vec3f(*size))
    cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])


def author(stage):
    """AMR·행거와 버퍼 칸 차의 Fitted 사본을 덧씌움 레이어에 만든다."""
    missing = [p for p in ("/World/Factory/LeftVehicleBuffer", *CARS) if not stage.GetPrimAtPath(p)]
    if missing:
        raise RuntimeError("장면에 없는 prim: " + ", ".join(missing))
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    bay_y = round(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(CARS[0])).ExtractTranslation()[1], 4)
    ROUTE["bay_y"] = bay_y
    ROUTE["start"] = (ROUTE["gate_x"], bay_y, ROUTE["yaw"]["in"])
    if len(SCENE_AMRS) > 1:
        # 주문 공정: AGV k의 충전 칸 = 칸 k(CHARGE_BAY_YS 순서), 돌아올 때 옆 칸 AGV를 비키는 차선(plan.make_plan)
        from common.cell import process as cell_process
        ROUTE["charges"] = [(cell_process.CHARGE_BAY_X, y) for y in cell_process.CHARGE_BAY_YS]
        ROUTE["charge_lane_x"] = cell_process.CHARGE_LANE_X
        ROUTE["gate_wait"] = True                  # 입고 통로 끝에서 /cell/gate_clear를 기다린다(plan.make_plan)
    from common.cell.plan import agv_starts
    ROUTE["starts"] = agv_starts(len(SCENE_AMRS), ROUTE["start"], ROUTE.get("charges", []))

    orders = stage.GetPrimAtPath("/World/Orders")
    if orders:
        UsdGeom.Imageable(orders).CreateVisibilityAttr().Set(UsdGeom.Tokens.invisible)

    for k in SCENE_AMRS:
        author_amr(stage, amr_prim(k), ROUTE["starts"][k - 1])

    author_fasten(stage)
    author_rail(stage)
    author_flat_belt(stage)
    for k in SCENE_AMRS:
        author_safety(stage, k)
    author_lighting(stage)

    end = UsdGeom.XformCache(Usd.TimeCode(stage.GetEndTimeCode()))
    fitted = 0
    for index, path in enumerate(CARS, 1):
        car = stage.GetPrimAtPath(path)
        UsdGeom.Imageable(car).CreateVisibilityAttr().Set(UsdGeom.Tokens.inherited)
        ops = [op.GetOpName() for op in UsdGeom.Xformable(car).GetOrderedXformOps()]
        if ops != ["xformOp:translate", "xformOp:rotateZ"]:
            raise RuntimeError(f"{path} xformOp 순서가 다름: {ops}")
        vehicle = f"/World/Orders/CN7_{index:03}/Vehicle"
        if not stage.GetPrimAtPath(vehicle):
            continue
        base = end.GetLocalToWorldTransform(stage.GetPrimAtPath(vehicle)).GetInverse()
        UsdGeom.Xform.Define(stage, path + "/Fitted")
        for corner in CORNERS:
            sources = [(f"Wheel_{corner}", f"{vehicle}/Wheel_{corner}")]
            sources += [(f"Nut_{corner}_{k}", f"{vehicle}/{corner}/Nut_{k}") for k in range(5)]
            for name, source in sources:
                src = stage.GetPrimAtPath(source)
                if not src:
                    continue
                prim = stage.DefinePrim(f"{path}/Fitted/{name}", "Xform")
                prim.GetReferences().AddInternalReference(source)
                UsdGeom.Xformable(prim).MakeMatrixXform().Set(end.GetLocalToWorldTransform(src) * base)
                UsdGeom.Imageable(prim).CreateVisibilityAttr().Set(UsdGeom.Tokens.invisible)
                # 원본(Orders 휠·너트)이 인스턴스라 사본도 인스턴스였다. 처음에 숨긴 인스턴스를 실행 중에 보이게 하면
                # 렌더러가 그리지 않아, 언도크 뒤 USD로는 보임·제자리인데 화면에서 바퀴가 사라졌다(2026-11-30) → 일반 prim
                prim.SetInstanceable(False)
                fitted += 1
    return bay_y, fitted


def author_safety(stage, k=1):
    """AMR 안전 라이다 2개(PhysX Lidar). 라이다는 AMR을 따라 움직이고 충돌체만 본다(받침대·끝벽은 실행 중 충돌체가
    붙어 보인다: 받침대 기둥·B 물리 쌍둥이는 판정에서 빼고, 목표 앞에서는 구역을 줄인다 — cell_runtime/amr_sim/safety.py).
    시험용 사람 모델(노란 원기둥 3개)은 2026-12-01에 지웠다. 시험할 때는 GUI에서 충돌체가 있는 물체를 통로에 놓는다."""
    import omni.kit.commands
    amr = amr_prim(k)
    for name, _, (x, y, z), yaw in LIDARS:
        path = f"{amr}/{name}"
        made = False
        try:
            made, _ = omni.kit.commands.execute(
                "RangeSensorCreateLidar", path="/" + name, parent=amr, min_range=LIDAR_RANGE[0],
                max_range=LIDAR_RANGE[1], draw_points=False, draw_lines=False, horizontal_fov=LIDAR_FOV,
                vertical_fov=1., horizontal_resolution=LIDAR_RES, vertical_resolution=1., rotation_rate=0.,
                high_lod=False, yaw_offset=0., enable_semantics=False)
        except Exception as error:
            carb.log_warn("[CellGraph] RangeSensorCreateLidar 실패(%s) → Lidar prim을 직접 만든다" % error)
        prim = stage.GetPrimAtPath(path)
        if not made or not prim:
            prim = stage.DefinePrim(path, "Lidar")
            for attr, kind, value in (("minRange", "Float", LIDAR_RANGE[0]), ("maxRange", "Float", LIDAR_RANGE[1]),
                                      ("horizontalFov", "Float", LIDAR_FOV), ("verticalFov", "Float", 1.),
                                      ("horizontalResolution", "Float", LIDAR_RES),
                                      ("verticalResolution", "Float", 1.), ("rotationRate", "Float", 0.),
                                      ("yawOffset", "Float", 0.), ("drawPoints", "Bool", False),
                                      ("drawLines", "Bool", False), ("highLod", "Bool", False),
                                      ("enableSemantics", "Bool", False)):
                prim.CreateAttribute(attr, getattr(Sdf.ValueTypeNames, kind)).Set(value)
        UsdGeom.Xformable(prim).ClearXformOpOrder()          # 명령이 만든 자세 연산(orient 등) 대신 translate·rotate
        api = UsdGeom.XformCommonAPI(prim)
        api.SetTranslate(Gf.Vec3d(x, y, z))
        api.SetRotate(Gf.Vec3f(0., 0., yaw))


def rail_config():
    """장착 캐리지 위치는 P0 기준 x 이동량. P+ = 전륜 장착, P0 = 타이어 집기·후륜 장착."""
    return {"carriages": CARRIAGES, "p0_x": CARRIAGE_P0_X,
            "positions": {"P0": 0., "P+": ROUTE_WHEELBASE},
            # 최고 속도(m/s). 2.72 m에 약 5 s(1.0) — 타이어를 든 이동도 최대 가속 약 0.6 m/s²
            "speed": 1.0, "accel_s": 1.0,
            # 타이어를 든 채 이동할 때 최고 속도(m/s). 두 집게만으로는 1.0에서 휠이 집게 안에서 2 mm 밀려 0.5였다.
            # 세 번째 손가락(아래 받침, 잠금)으로 무게를 받쳐 1.0으로 올린다(2026-11-30, at_hub transfer_slip_mm로 확인)
            "carry_speed": 1.0,
            # 평벨트 정지점은 P+ 장착 로봇 앞(cell_layout.RAIL_PICK_X): 캐리지는 P+에서 시작해 두 타이어를 다 거기서 집는다
            "home": "P+", "pick": "P+",
            # 체결 캐리지: F = 전륜 체결(베이스 4.99, -x로 뻗음), R = 후륜 체결·재장전(베이스 2.27). 시작은 F
            "fasten_carriages": FASTEN_CARRIAGES, "fasten_p0_x": FASTEN_P0_X,
            "fasten_positions": {"F": ROUTE_WHEELBASE, "R": 0.}, "fasten_home": "F",
            "min_gap": 2.5}                       # 같은 레일의 두 베이스 사이 최소 간격(m), 장착이 항상 -x 쪽


def author_amr(stage, path, start):
    """보이는 AMR(운동학) 한 대: 몸체(주문 장면 AMR 참조)와 행거."""
    amr = UsdGeom.Xform.Define(stage, path)
    amr.AddTranslateOp().Set(Gf.Vec3d(*start[:2], 0.))
    amr.AddRotateZOp().Set(math.degrees(start[2]))
    body = UsdGeom.Xform.Define(stage, path + "/Body").GetPrim()
    if stage.GetPrimAtPath(AMR_SOURCE):
        body.GetReferences().AddInternalReference(AMR_SOURCE)
        body.SetInstanceable(True)
    else:
        box(stage, path + "/Body/Box", (0, 0, .18), (2.0, .8, .36), (.03, .43, .76))
    hanger = UsdGeom.Xform.Define(stage, path + "/Hanger")
    hanger.AddTranslateOp().Set(Gf.Vec3d(0., 0., -0.16))
    for side in (-1, 1):
        box(stage, path + f"/Hanger/SaddleRail_{side + 1}", (0, side * .29, .44),
            (3.60, .13, .14), (.6, .6, .62))
    for i, x in enumerate((-1.65, 1.65)):
        box(stage, path + f"/Hanger/Support_{i}", (x, 0, .51), (.25, .41, .62), (.6, .6, .62))
        box(stage, path + f"/Hanger/Crossmember_{i}", (x, 0, .83), (.31, .88, .072), (.85, .55, .1))


def author_lighting(stage):
    """공장 조명(보이기만, 2026-11-30): 해 같은 평행광을 끄고 천장 형광 스트립(5000 K)·채움광을 밝혀 그림자 없이 고르게.
    그림자를 모두 끄면 바퀴 아래 그림자가 없어지고 그림자 계산도 빠져 FPS가 내려가지 않는다."""
    from pxr import UsdLux
    sun = stage.GetPrimAtPath("/World/Ambient")
    if sun:
        sun.SetActive(False)                                   # 야외 느낌의 단단한 해 그림자
    fill = stage.GetPrimAtPath("/World/Fill")
    if fill:
        UsdLux.DomeLight(fill).GetIntensityAttr().Set(700.)
        UsdLux.ShadowAPI.Apply(fill).CreateShadowEnableAttr(False)
    lighting = stage.GetPrimAtPath("/World/Lighting")
    for prim in (lighting.GetChildren() if lighting else []):
        if not prim.GetName().startswith("Strip_"):
            continue
        light = UsdLux.RectLight(prim)
        light.GetIntensityAttr().Set(float(light.GetIntensityAttr().Get() or 500.) * 2.5)   # 더 밝게(2026-11-30)
        light.CreateEnableColorTemperatureAttr(True)
        light.CreateColorTemperatureAttr(5000.)
        UsdLux.ShadowAPI.Apply(prim).CreateShadowEnableAttr(False)


def author_flat_belt(stage):
    """레일 셀 공급 벨트: 롤러·V 정지판 대신 일체형 평벨트. 정지점은 P+ 장착 로봇 앞(cell_layout.RAIL_PICK_X).
    만드는 코드는 공용 cell_layout.author_flat_belt(단독 장착 벤치도 같은 평벨트를 쓴다, 2026-11-30)."""
    sys.path.insert(0, REPO)
    from cell_runtime.mount import cell_layout as L
    L.author_flat_belt(stage, L.RAIL_PICK_X)


def author_rail(stage):
    """좌우 레일(보이기)과 캐리지(키네마틱 강체). 체결 로봇의 root_joint를 캐리지에 붙이고 매거진도 캐리지와 함께 움직인다.
    장착 로봇은 런타임에 physics.Cell이 만들므로 그때 붙인다(cell_runtime/plant.py).
    공장 장면의 보이기용 레일(리플레이용, /World/Factory/<side>Rail)은 끈다."""
    from pxr import PhysxSchema
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    for label in ("Left", "Right"):
        rail = stage.GetPrimAtPath(f"/World/Factory/{label}Rail")
        if rail:
            rail.SetActive(False)
    for side, label in ((1, "Left"), (-1, "Right")):
        y = side * RAIL_Y
        root = f"/World/Rail{label}"
        UsdGeom.Xform.Define(stage, root)
        for k, dy in enumerate((-.32, .32)):
            box(stage, f"{root}/Beam_{k}", ((RAIL_X[0] + RAIL_X[1]) / 2, y + dy, .03),
                (RAIL_X[1] - RAIL_X[0], .12, .06), (.35, .36, .38))
        car = CARRIAGES["L" if side > 0 else "R"]
        xf = UsdGeom.Xform.Define(stage, car)
        # 캐리지·체결 로봇은 시작 위치(rail.home, P+)에 둔다: 시뮬레이션을 켤 때부터 바퀴 다는 자리에 있다
        home_dx = rail_config()["positions"][rail_config()["home"]]
        xf.AddTranslateOp().Set(Gf.Vec3d(CARRIAGE_P0_X + home_dx, y, 0.))
        rigid = UsdPhysics.RigidBodyAPI.Apply(xf.GetPrim())
        rigid.CreateKinematicEnabledAttr(True)
        # 캐리지는 보이지 않는 키네마틱 몸체만 둔다(보이기용 판은 뺐다, 2026-11-29). 로봇 베이스가 레일 위를 움직인다.
        robot = f"/World/{label}FastenRobot"
        fcar = FASTEN_CARRIAGES["L" if side > 0 else "R"]
        fxf = UsdGeom.Xform.Define(stage, fcar)
        f_home = rail_config()["fasten_positions"][rail_config()["fasten_home"]]
        fxf.AddTranslateOp().Set(Gf.Vec3d(FASTEN_P0_X + f_home, y, 0.))
        UsdPhysics.RigidBodyAPI.Apply(fxf.GetPrim()).CreateKinematicEnabledAttr(True)
        joint = UsdPhysics.FixedJoint.Get(stage, robot + "/Joints/root_joint")
        pos0 = joint.GetLocalPos0Attr().Get()
        joint.CreateBody0Rel().SetTargets([fcar])
        joint.CreateExcludeFromArticulationAttr(True)       # 키네마틱 캐리지 → 관절 묶음 밖 고정 관절(PhysX 제약)
        joint.GetLocalPos0Attr().Set(Gf.Vec3f(pos0[0] - FASTEN_P0_X, pos0[1] - y, pos0[2]))
        top = stage.GetPrimAtPath(robot)                    # 체결 로봇 전체를 캐리지와 같이 시작 위치로
        t = top.GetAttribute("xformOp:translate").Get()
        top.GetAttribute("xformOp:translate").Set(Gf.Vec3d(t[0] + f_home, t[1], t[2]))
        # 너트 매거진: 레일 위(체결 로봇 앞 x+0.9)에 있으면 캐리지가 지나갈 수 없다 → 레일 바깥쪽에 고정한다.
        # P0의 체결 로봇 기준 앞 0.9 m·바깥 0.75 m(검증된 거리 0.9 m와 비슷). 재장전은 P0에서 한다.
        mag = stage.GetPrimAtPath(f"/World/{label}NutMagazine")
        stage.OverridePrim(mag.GetPath()).SetTypeName("Xform")
        mx = UsdGeom.Xformable(mag)
        if not mx.GetOrderedXformOps():
            mx.AddTranslateOp()
        mx.GetOrderedXformOps()[0].Set(Gf.Vec3d(0., side * MAGAZINE_OUT_Y, 0.))
    return list(CARRIAGES.values())


def author_fasten(stage):
    """체결 로봇 2대·너트 매거진을 체결 장면(B 정차 배치)에서 같은 /World 경로로 참조한다(FastenTask가 찾는 경로).
    공장 장면의 보이기용 사본은 숨긴다. 차·허브·휠은 런타임의 physics.Cell이 만든다."""
    rel = os.path.relpath(FASTEN_SCENE, SCENE_DIR)
    for path in FASTEN_PARTS:
        stage.DefinePrim(path).GetReferences().AddReference(rel, path)
        if not stage.GetPrimAtPath(path + ("/link_6" if "Robot" in path else "")):
            raise RuntimeError("체결 장면 참조 실패: " + path)
    from cell_runtime.fasten.fastening import author_phase_zero_home
    for side, label in ((1, "Left"), (-1, "Right")):
        author_phase_zero_home(stage, f"/World/{label}FastenRobot", side)
    # 손목 D455(통합 비전 체결, 2026-12-01): 단독 비전 체결과 같은 배치. 물리 전에 달아야 link_6 충돌체로 함께 읽힌다
    from cell_runtime.fasten.vision_fasten import author_wrist_camera
    for side, label in ((1, "Left"), (-1, "Right")):
        author_wrist_camera(stage, f"/World/{label}FastenRobot", side, SCENE_DIR)
    for path in FACTORY_FASTEN:
        prim = stage.GetPrimAtPath(path)
        if prim:
            # 공장 쪽은 보이기용 사본이다. 매거진은 타입 없는 prim이라 visibility가 듣지 않아 레일 위에 그대로
            # 보였다(2026-11-29) → 비활성화한다.
            prim.SetActive(False)


def tick_ports(physics):
    """틱 노드의 exec 출력·dt 출력 이름과 시간 출력 경로를 실제 노드에서 읽는다."""
    node = og.get_node_by_path(GRAPH + "/Tick")
    outputs = [a for a in node.get_attributes() if a.get_name().startswith("outputs:")]
    exec_out = next(a.get_name() for a in outputs
                    if a.get_resolved_type().role == og.AttributeRole.EXECUTION)
    names = [a.get_name() for a in outputs]
    delta = next(n for n in names if n in ("outputs:deltaSimulationTime", "outputs:deltaSeconds"))
    # 앞 단계 edit에서 만든 노드라 다음 edit에서는 전체 경로로 연결해야 한다
    time_out = GRAPH + ("/SimTime.outputs:simulationTime" if physics else "/Tick.outputs:time")
    return GRAPH + "/Tick." + exec_out, GRAPH + "/Tick." + delta, time_out


def graph():
    keys = og.Controller.Keys
    node_type = og.get_node_type(PHYSICS_TICK)
    physics = bool(node_type) and node_type.is_valid()
    if not physics:
        carb.log_warn("[CellGraph] %s 없음 → %s로 대체(렌더 프레임 틱)" % (PHYSICS_TICK, PLAYBACK_TICK))
    spec = {"graph_path": GRAPH, "evaluator_name": "execution"}
    if physics:                                  # OnPhysicsStep은 물리 스텝이 그래프를 직접 평가해야 돈다
        spec["pipeline_stage"] = og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND
    og.Controller.edit(
        spec,
        {keys.CREATE_NODES: [("Tick", PHYSICS_TICK if physics else PLAYBACK_TICK),
                             *([("SimTime", SIM_TIME)] if physics else [])]},
    )
    tick, delta, time_out = tick_ports(physics)

    # 구독: (노드, 토픽, 메시지). CmdVel은 Twist 전용 노드.
    string_subs = [*[(amr_node("LiftCmd", k), amr_t(k, "lift_cmd"), "Float64") for k in SCENE_AMRS],
                   ("Hold", "cell/hold", "Bool"),
                   # mission.py가 내는 AMR 상태(docked·undocked → 물리 설비 교대)와 안전 구역 세트
                   *[(amr_node("AmrState", k), amr_t(k, "state"), "String") for k in SCENE_AMRS],
                   *[(amr_node("SafetyField", k), amr_t(k, "safety_field"), "String") for k in SCENE_AMRS],
                   # 주문 시작 순간이동(JSON {"x","y","yaw"}, services/amr/teleport.py, 2026-12-05)
                   *[(amr_node("Teleport", k), amr_t(k, "teleport"), "String") for k in SCENE_AMRS],
                   *[("Cmd_" + name, cmd, "String") for name, (cmd, _) in ROBOTS.items()]]
    cmd_vels = [amr_node("CmdVel", k) for k in SCENE_AMRS]
    subscribers = [*cmd_vels, *[name for name, _, _ in string_subs]]
    # 바뀔 때만 발행하는 String 노드
    string_pubs = [*[(amr_node("SafetyPub", k), amr_t(k, "safety")) for k in SCENE_AMRS], ("HoldPub", "cell/hold_state"),
                   # 리프트 lift_joint 값(바뀔 때만): ROS 구동 mission이 도착 확인
                   *[(amr_node("LiftPub", k), amr_t(k, "lift")) for k in SCENE_AMRS],
                   *[("State_" + name, state) for name, (_, state) in ROBOTS.items()],
                   *[("Fb_" + name, feedback_topic(state)) for name, (_, state) in ROBOTS.items()
                     if FEEDBACK_HZ > 0],
                   *([("Fb_amr", amr_t(1, "feedback"))] if FEEDBACK_HZ > 0 else [])]    # 피드백 JSON 하나에 AMR 전부
    # 바뀔 때만 발행하는 Bool 노드: 다음 AGV가 게이트를 지나도 되는가(latched, cell_runtime/interlock.gate_clear, 2026-12-05)
    bool_pubs = [("GateClearPub", "cell/gate_clear")]
    tx_nodes = [name for name, _ in (*string_pubs, *bool_pubs)]
    pose_pubs = tuple(amr_node(n, k) for k in SCENE_AMRS for n in ("Truth", "Odom", "Tf"))
    # 자세·odom·TF도 Branch로 막아 둔다(2026-12-05 AGV 3대): 움직이는 AGV는 매 스텝 발행(전과 같음), 충전 칸에 서 있는
    # AGV는 1 s에 한 번(amr.Amr 쉼). 예전에는 AGV마다 3개가 물리 스텝마다 무조건 실행됐다
    gated = [*tx_nodes, *pose_pubs]
    ros_nodes = ("Clock", *subscribers, *pose_pubs, *tx_nodes)
    latched = {"HoldPub", "GateClearPub", *[amr_node(n, k) for k in SCENE_AMRS
                            for n in ("SafetyPub", "AmrState", "SafetyField", "LiftPub")]}

    def message(name, package, folder, msg, topic):
        return [(f"{name}.inputs:messagePackage", package), (f"{name}.inputs:messageSubfolder", folder),
                (f"{name}.inputs:messageName", msg), (f"{name}.inputs:topicName", topic)]

    values = [
        ("Runtime.inputs:script", node_script("tick")),
        *[(f"Rx_{name}.inputs:script", node_script(name)) for name in subscribers],
        ("Context.inputs:useDomainIDEnvVar", False),
        ("Context.inputs:domain_id", DOMAIN_ID),
        ("Clock.inputs:topicName", "clock"),
        *[(f"{amr_node('CmdVel', k)}.inputs:topicName", amr_t(k, "cmd_vel")) for k in SCENE_AMRS],
        *[v for name, topic, msg in string_subs for v in message(name, "std_msgs", "msg", msg, topic)],
        *[v for name, topic in string_pubs for v in message(name, "std_msgs", "msg", "String", topic)],
        *[v for name, topic in bool_pubs for v in message(name, "std_msgs", "msg", "Bool", topic)],
        *[(f"{name}.inputs:qosProfile", LATCHED_QOS) for name in sorted(latched)],
        *[v for k in SCENE_AMRS for v in (
            (f"{amr_node('Truth', k)}.inputs:topicName", amr_t(k, "ground_truth")),
            (f"{amr_node('Truth', k)}.inputs:odomFrameId", "map"),
            (f"{amr_node('Truth', k)}.inputs:chassisFrameId", "base_link"),
            (f"{amr_node('Truth', k)}.inputs:publishRawVelocities", True),
            (f"{amr_node('Odom', k)}.inputs:topicName", amr_t(k, "odom")),
            (f"{amr_node('Odom', k)}.inputs:odomFrameId", "odom"),
            (f"{amr_node('Odom', k)}.inputs:chassisFrameId", "base_link"),
            (f"{amr_node('Odom', k)}.inputs:publishRawVelocities", True),
            (f"{amr_node('Tf', k)}.inputs:topicName", amr_t(k, "tf")),
            (f"{amr_node('Tf', k)}.inputs:parentFrameId", "odom"),
            (f"{amr_node('Tf', k)}.inputs:childFrameId", "base_link"))],
    ]
    og.Controller.edit(
        GRAPH,
        {
            keys.CREATE_NODES: [
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("Clock", "isaacsim.ros2.bridge.ROS2PublishClock"),
                *[(name, "isaacsim.ros2.bridge.ROS2SubscribeTwist") for name in cmd_vels],
                *[(name, "isaacsim.ros2.bridge.ROS2Subscriber") for name, _, _ in string_subs],
                *[("Rx_" + name, "omni.graph.scriptnode.ScriptNode") for name in subscribers],
                ("Runtime", "omni.graph.scriptnode.ScriptNode"),
                *[(amr_node(n, k), t) for k in SCENE_AMRS for n, t in (
                    ("Truth", "isaacsim.ros2.bridge.ROS2PublishOdometry"),
                    ("Odom", "isaacsim.ros2.bridge.ROS2PublishOdometry"),
                    ("Tf", "isaacsim.ros2.bridge.ROS2PublishRawTransformTree"))],
                *[(name, "isaacsim.ros2.bridge.ROS2Publisher") for name in tx_nodes],
                *[("Gate_" + name, "omni.graph.action.Branch") for name in gated],
            ],
            keys.CREATE_ATTRIBUTES: [
                ("Runtime.inputs:deltaSeconds", "double"),
                *[(f"Runtime.outputs:tx_{name}", "bool") for name in gated],
            ],
            keys.SET_VALUES: values,
            keys.CONNECT: [
                *[(tick, n + ".inputs:execIn") for n in ("Clock", *subscribers, "Runtime")],
                *[(n + ".outputs:execOut", f"Rx_{n}.inputs:execIn") for n in subscribers],
                (delta, "Runtime.inputs:deltaSeconds"),
                # ScriptNode는 한 번에 실행 출력 1개만 켤 수 있다 → bool 출력 + Branch로 발행 여부 결정
                *[("Runtime.outputs:execOut", f"Gate_{n}.inputs:execIn") for n in gated],
                *[(f"Runtime.outputs:tx_{n}", f"Gate_{n}.inputs:condition") for n in gated],
                *[(f"Gate_{n}.outputs:execTrue", n + ".inputs:execIn") for n in gated],
                *[("Context.outputs:context", n + ".inputs:context") for n in ros_nodes],
                *[(time_out, n + ".inputs:timeStamp") for n in ("Clock", *pose_pubs)],
            ],
        },
    )
    return physics, gated + scan_graph(time_out) + joint_graph(time_out)


def joint_graph(time_out):
    """장착·체결 팔 4대의 관절 상태를 <kind>_robot/<side>/joint_states(sensor_msgs/JointState)로 발행한다.
    대상 로봇(targetPrim)은 설비가 만들어진 뒤 런타임이 건다(cell_runtime/feedback.py). 주기는 Runtime이 정한다.
    실패하면 발행만 빼고 경고한다(공정은 그대로)."""
    if JOINT_HZ <= 0:
        return []
    keys = og.Controller.Keys
    nodes = ["JS_" + name for name in ARM_SLOTS]
    try:
        og.Controller.edit(GRAPH, {
            keys.CREATE_NODES: [*[(n, "isaacsim.ros2.bridge.ROS2PublishJointState") for n in nodes],
                                *[("Gate_" + n, "omni.graph.action.Branch") for n in nodes]],
            keys.CREATE_ATTRIBUTES: [(f"{GRAPH}/Runtime.outputs:tx_{n}", "bool") for n in nodes],   # 앞 edit의 노드는 전체 경로
        })
        connect, values = [], []
        for name, n in zip(ARM_SLOTS, nodes):
            topic = ROBOTS[name][1].rsplit("/", 1)[0] + "/joint_states"
            values.append((f"{GRAPH}/{n}.inputs:topicName", topic))
            connect += [(f"{GRAPH}/Runtime.outputs:execOut", f"{GRAPH}/Gate_{n}.inputs:execIn"),
                        (f"{GRAPH}/Runtime.outputs:tx_{n}", f"{GRAPH}/Gate_{n}.inputs:condition"),
                        (f"{GRAPH}/Gate_{n}.outputs:execTrue", f"{GRAPH}/{n}.inputs:execIn"),
                        (f"{GRAPH}/Context.outputs:context", f"{GRAPH}/{n}.inputs:context"),
                        (time_out, f"{GRAPH}/{n}.inputs:timeStamp")]
        og.Controller.edit(GRAPH, {keys.CONNECT: connect, keys.SET_VALUES: values})
        print("joint states", ", ".join(ROBOTS[name][1].rsplit("/", 1)[0] + "/joint_states" for name in ARM_SLOTS),
              "%.0f Hz" % JOINT_HZ)
        return nodes
    except Exception as error:
        carb.log_warn("[CellGraph] JointState 발행 노드 실패(공정은 그대로): %s" % error)
        return []


def scan_graph(time_out):
    """라이다 점을 ROS LaserScan(/amr_1/scan_front_left·/amr_1/scan_rear_right)으로 발행한다(Runtime이 12.5 Hz로 켬).
    판정(cell_runtime/amr_sim/lidar.py)은 이 노드와 상관없이 라이다를 직접 읽는다. 실패하면 발행만 빼고 경고한다."""
    keys = og.Controller.Keys
    # (AMR 번호, 읽기 노드, 발행 노드, 라이다 정의): AMR 1은 예전 이름 ScanFL·LaserFL … 그대로
    plan = [(k, amr_node("Scan" + name[-2:], k), amr_node("Laser" + name[-2:], k), lidar)
            for k in SCENE_AMRS for lidar in LIDARS for name in (lidar[0],)]
    reads = [r for _, r, _, _ in plan]
    try:
        og.Controller.edit(GRAPH, {
            keys.CREATE_NODES: [*[(r, "isaacsim.sensors.physx.IsaacReadLidarBeams") for r in reads],
                                *[(pub, "isaacsim.ros2.bridge.ROS2PublishLaserScan") for _, _, pub, _ in plan],
                                *[("Gate_" + r, "omni.graph.action.Branch") for r in reads]],
            keys.CREATE_ATTRIBUTES: [(f"{GRAPH}/Runtime.outputs:tx_{r}", "bool") for r in reads],   # 앞 edit의 노드는 전체 경로
        })
        connect, values = [], []
        for k, r, pub, (name, topic, _, _) in plan:
            outs = {a.get_name()[8:] for a in og.get_node_by_path(f"{GRAPH}/{r}").get_attributes()
                    if a.get_name().startswith("outputs:") and a.get_name() != "outputs:execOut"}
            ins = {a.get_name()[7:] for a in og.get_node_by_path(f"{GRAPH}/{pub}").get_attributes()
                   if a.get_name().startswith("inputs:")}
            connect += [(f"{GRAPH}/{r}.outputs:{n}", f"{GRAPH}/{pub}.inputs:{n}") for n in sorted(outs & ins)]
            connect += [(f"{GRAPH}/Runtime.outputs:execOut", f"{GRAPH}/Gate_{r}.inputs:execIn"),
                        (f"{GRAPH}/Runtime.outputs:tx_{r}", f"{GRAPH}/Gate_{r}.inputs:condition"),
                        (f"{GRAPH}/Gate_{r}.outputs:execTrue", f"{GRAPH}/{r}.inputs:execIn"),
                        (f"{GRAPH}/{r}.outputs:execOut", f"{GRAPH}/{pub}.inputs:execIn"),
                        (f"{GRAPH}/Context.outputs:context", f"{GRAPH}/{pub}.inputs:context"),
                        (time_out, f"{GRAPH}/{pub}.inputs:timeStamp")]
            values += [(f"{GRAPH}/{pub}.inputs:topicName", amr_t(k, topic)), (f"{GRAPH}/{pub}.inputs:frameId", name)]
        og.Controller.edit(GRAPH, {keys.CONNECT: connect, keys.SET_VALUES: values})
        stage = omni.usd.get_context().get_stage()
        for k, r, _, (name, _, _, _) in plan:
            rel = stage.GetPrimAtPath(f"{GRAPH}/{r}").GetRelationship("inputs:lidarPrim")
            if not rel:
                rel = stage.GetPrimAtPath(f"{GRAPH}/{r}").CreateRelationship("inputs:lidarPrim")
            rel.SetTargets([Sdf.Path(f"{amr_prim(k)}/{name}")])
        print("laser scan", ", ".join("/" + amr_t(k, t) for k, _, _, (_, t, _, _) in plan))
        return reads
    except Exception as error:
        carb.log_warn("[CellGraph] LaserScan 발행 노드 실패(판정은 그대로): %s" % error)
        return []


def main():
    # Isaac을 ROS 환경 없이 띄웠어도 브리지 내장 라이브러리를 올려 켠다 (ros_env.py)
    sys.path.insert(0, HERE)
    sys.modules.pop("ros_env", None)
    sys.dont_write_bytecode = True               # Isaac 파이썬이 예전 pyc를 그대로 읽는 문제 방지
    import ros_env
    print("ros2 bridge", ros_env.ensure_bridge())
    ext = omni.kit.app.get_app().get_extension_manager()
    for name in EXTENSIONS:
        ext.set_extension_enabled_immediate(name, True)
    carb.settings.get_settings().set("/app/omni.graph.scriptnode/opt_in", True)

    ctx = omni.usd.get_context()
    opened = ctx.get_stage()
    if opened and opened.GetRootLayer().identifier.endswith(WRAPPER):
        ctx.new_stage()                          # 열린 채로 레이어를 다시 만들지 않게
    wrapper, overlay = make_layers()
    ctx.open_stage(wrapper.identifier)
    stage = ctx.get_stage()
    with Usd.EditContext(stage, overlay):
        bay_y, fitted = author(stage)
        scene = ensure_physics_scene(stage)
        physics, tx_nodes = graph()
    config = write_config(tx_nodes)              # author()가 ROUTE의 bay_y·start를 채운 뒤
    overlay.Save()
    # 열린 장면에서 조명 묶음 타입(Scope)을 바꾸면 RTX가 다음 프레임에 죽을 수 있다 → 저장한 장면을 다시 연다
    ctx.new_stage()
    ctx.open_stage(wrapper.identifier)
    print("saved", wrapper.identifier, overlay.identifier, config)
    print("graph", GRAPH, "domain", DOMAIN_ID, "bay_y", bay_y, "fitted parts", fitted)
    if "CN7_ROS_DOMAIN" not in os.environ:
        # 2026-11-29: 같은 LAN의 다른 셀·비전 시험과 /clock·로봇 명령이 섞여 시퀀서가 멈추고 설비가 오류로 섰다
        carb.log_warn("[CellGraph] ROS domain %d(기본값): 같은 LAN(10.10.0.x)에 다른 셀이 같은 domain으로 떠 있으면 "
                      "/clock·로봇 명령이 섞인다. 혼자 시험하면 CN7_ROS_DOMAIN으로 빈 domain을 쓴다(시퀀서도 같은 값)" % DOMAIN_ID)
    print("tick", PHYSICS_TICK if physics else PLAYBACK_TICK, "physics scene", scene)
    print("robots", ", ".join(ROBOTS), "version", VERSION)


main()
