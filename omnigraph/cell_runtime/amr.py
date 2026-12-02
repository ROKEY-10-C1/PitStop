"""AMR 경로 상태머신 — 입고 칸 → B 도킹(셀 허가 대기) → 전방 출차 → 동쪽 복귀 → 출고 칸 → 빈 차 복귀.

운동학 이동이다(PhysX 힘 없음). 자세·차 위치는 session 레이어에만 쓰므로 Stop하면 되돌릴 수 있다.
물리 설비(plant, plant.CellPlant)가 붙어 있으면 B 도킹~언도크 구간은 물리 설비로 교대한다:
B에서 보이는 AMR·차를 숨기고 물리 차를 보이며, 언도크 때 다시 운동학 AMR로 돌아온다.
B 출발은 외부 허가(또는 자동 허가)에 더해 설비 인터록(can_leave)도 만족해야 한다.
안전 라이다(lidar.Lidars → safety.judge): 진행 방향 경고 구역에 사람이 있으면 감속, 보호 구역이면 정지, 1 s 비면 다시 출발.
외부 일시정지(hold, /cell/hold): 같은 감속으로 서고 다음 단계로 넘어가지 않는다. 풀리면 그 자리에서 이어 간다.
한 스텝의 xformOp 쓰기는 SessionXforms에 모았다가 write() 끝에서 한 번에 쓴다.
발행 노드 입력은 GraphIO로 채우고, 이번 스텝에 바뀐 String/PoseStamped 발행 노드 이름을 `dirty`에 모은다.
"""
import json
import math
import time

import carb
from pxr import Sdf, Usd, UsdGeom

from . import safety
from .drive import CmdDrive
from .plan import clamp, make_plan, wrap
from .session_xform import SessionXforms

AMR = "/World/RosAmr"
CARS = [f"/World/Factory/LeftVehicleBuffer/Vehicle_{i}" for i in range(3)]
from cn7_common.contract import WHEELS as CORNERS
LIFT_OFFSET = .16
# 행거 핀(로케이터 블록) 안쪽 면과 차 하부 커버 사이 틈: 앞뒤·좌우 각 5 mm(cn7_common/cell/cell.py 로케이터 ±0.585 m,
# 커버 ±0.580 m, 끝 0.415/4.125 m vs 0.420/4.120 m, 2026-12-02 측정). 들어 올리면 핀 모따기가 차를 이 틈 안으로 밀어 넣는다
PIN_GAP = .005
LOG_PERIOD = 2.
SCAN_NODES = ("ScanFL", "ScanRR")         # 그래프 LaserScan 읽기 노드 (build_cell_graph.scan_graph)
DIAG_PERIOD = 2.                           # 설비 진단 로그 주기(물리 시간 s)


def _json(text):
    try:
        data = json.loads(text or "{}")
    except (TypeError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


class Amr:
    def __init__(self, stage, route, io):
        self.stage, self.route, self.io = stage, route, io
        self.plan = make_plan(route)
        self.home = {}
        cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        for path in CARS:
            prim = self.stage.GetPrimAtPath(path)
            if not prim:
                continue
            matrix = cache.GetLocalToWorldTransform(prim)
            t = matrix.ExtractTranslation()
            self.home[path] = [t[0], t[1], t[2], math.atan2(matrix[0][1], matrix[0][0])]
        self.dirty = set()
        self.plant = None                      # Runtime이 붙인다 (체결 설비가 없으면 None)
        self.hold = False                      # 외부 일시정지 (Runtime이 정한다)
        self.safety = safety.SafetyMonitor()
        self.lidars = None
        self.body_rect = self.car_rects = None
        self._twin = None                      # B 물리 쌍둥이 외형(twin_rects, 처음 판정 때 한 번 잰다)
        cfg = route.get("safety")
        if cfg:
            from .lidar import Lidars
            self.lidars = Lidars(cfg["sensors"])
            self.body_rect = tuple(cfg["body"])
            self.car_rects = {path: _local_rect(stage, path) for path in CARS}
            carb.log_warn("[CellGraph] 안전 라이다 %d개, 몸 %s" % (len(cfg["sensors"]), self.body_rect))
        self.ros = route.get("drive") == "ros"     # True: /cmd_vel·/amr/lift_cmd로 움직임(mission.py가 경로를 몬다)
        self.drive = CmdDrive(route["speed"])
        self.xf = SessionXforms(stage)
        self.clear_session()
        self.reset()

    # ---- 장면 ----
    def clear_session(self):
        layer = self.stage.GetSessionLayer()
        edit, count = Sdf.BatchNamespaceEdit(), 0
        for path in (AMR, *CARS):
            if layer.GetPrimAtPath(path):
                edit.Add(path, Sdf.Path.emptyPath)
                count += 1
        if count:
            layer.Apply(edit)

    def place(self, path, value):
        x, y, z, yaw = value
        self.xf.set(path, "xformOp:translate", (x, y, z))
        self.xf.set(path, "xformOp:rotateZ", math.degrees(yaw))

    def reset(self):
        self._twin = None                      # 새 Play: 물리 설비를 다시 만든다
        self._stands = None
        self.pose = list(self.route["start"])
        self.lift = 0.
        self.vel = (0., 0., 0.)
        self.index = 0
        self.elapsed = 0.
        self.carried = self.active_order = None
        self.reported = set()
        self.work, self.release = {}, {}
        self.log_at = 0.
        self.physical = False                  # True: B 작업 구간(물리 설비가 보임)
        self.hold_note = None                  # 인터록 대기 사유 (바뀔 때만 로그)
        self.auto_noted = False
        self.diag_t = 0.
        self.faulted = False
        self.safety.reset()
        self.drive.reset()
        self.lift_target = None                # ros: 마지막 /amr/lift_cmd
        self.gate_passed = False               # ros: 셀 입구를 지나 물리 차를 켰는가
        self.want_plant = False                # ros: docked를 받았는데 설비가 아직 준비 전
        self.lift_pub = None                   # ros: 마지막으로 발행한 리프트 값
        self.safety_pub = None                 # 마지막으로 발행한 (state, field, hold). 첫 진행 스텝에 발행한다
        self.cars = {path: list(value) for path, value in self.home.items()}
        self.io.set("StationPub", "inputs:data", "")
        self.io.set("StatePub", "inputs:data", "")
        self.io.set("SafetyPub", "inputs:data", "")
        self.dirty.clear()
        start_at = self.route.get("start_at")
        if start_at == "GATE" and CARS[0] in self.cars:
            # 셀 입구 앞에서 입고 칸 1의 차를 실은 채 시작(이송 높이, 셀 쪽 +x 방향)
            self.pose = [self.route["gate_x"], 0., 0.]
            self.lift = self.route["lift"]["carry"]
            self.carried = (CARS[0], 0., 0., 0.)
            self.carry()
        if start_at == "B" and CARS[0] in self.cars:
            # 시험용: 입고 칸 1의 차를 실은 채 B 도킹 자리에서 시작 (작업 높이, AMR과 같은 방향)
            x = self.route["stops"]["B"]
            self.pose = [x, 0., 0.]
            self.lift = self.route["lift"]["work"]
            self.carried = (CARS[0], 0., 0., 0.)
            self.carry()
        for path, value in self.cars.items():
            self.place(path, value)
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            for path in (AMR, *self.cars):
                prim = self.stage.GetPrimAtPath(path)
                if prim:
                    UsdGeom.Imageable(prim).CreateVisibilityAttr().Set(UsdGeom.Tokens.inherited)
            for path in self.cars:
                fitted = self.stage.GetPrimAtPath(path + "/Fitted")
                for part in (fitted.GetChildren() if fitted else []):
                    UsdGeom.Imageable(part).GetVisibilityAttr().Set(UsdGeom.Tokens.invisible)
        self.write()

    # ---- 발행 ----
    def publish(self, node, value):
        if self.io.set(node, "inputs:data", value):
            self.dirty.add(node)

    def key(self, station):
        work = self.work
        return {"amr": work.get("amr", "amr_1"), "order": work.get("order", "SIM-1"),
                "cycle": work.get("cycle", "1"), "station": station}

    def report(self, code):
        self.reported.add(code)                # 두 번째 AMR이 'undocked'(셀 비움 시작)를 본다
        self.publish("StatePub", code)
        carb.log_warn("[CellGraph] AMR %s @ %s" % (code, self.plan[self.index]["name"]))

    def publish_station(self, station):
        x, y, yaw = self.pose
        self.publish("StationPub", json.dumps({**self.key(station), "pose": [x, y, yaw]}))
        now = time.time()
        fields = {
            "header:stamp:sec": int(now), "header:stamp:nanosec": int((now % 1) * 1e9),
            "header:frame_id": "map",
            "pose:position:x": x, "pose:position:y": y, "pose:position:z": 0.,
            "pose:orientation:x": 0., "pose:orientation:y": 0.,
            "pose:orientation:z": math.sin(yaw / 2.), "pose:orientation:w": math.cos(yaw / 2.),
        }
        if all([self.io.set("DockPosePub", "inputs:" + name, value) for name, value in fields.items()]):
            self.dirty.add("DockPosePub")

    def publish_safety(self, field):
        """/amr/safety: 상태·구역 세트·외부 정지가 바뀔 때만."""
        key = (self.safety.state, field, self.hold)
        if key == self.safety_pub:
            return
        self.safety_pub = key
        near = self.safety.nearest
        self.publish("SafetyPub", json.dumps({
            "amr": self.work.get("amr", "amr_1"), "state": self.safety.state, "field": field, "hold": self.hold,
            "nearest_m": None if near is None else round(near, 3), "stopped_s": round(self.safety.stopped_s, 2)}))

    def footprint(self):
        """AMR 기준 외형(몸·행거 + 실은 차)."""
        rect = self.body_rect
        if self.carried and self.car_rects and self.car_rects.get(self.carried[0]):
            path, dx, dy, dyaw = self.carried
            rect = safety.rect_union(rect, safety.transform_rect(self.car_rects[path], dx, dy, dyaw))
        return rect

    def twin_rects(self):
        """B에 서 있는 숨은 물리 AMR·차·리프트의 World 축 정렬 외형(라이다 판정에서 뺀다). 물리 설비가 없으면 없음."""
        env = getattr(self.plant, "env", None)
        if env is None:                                 # 설비를 아직 만들기 전(Play 직후 몇 스텝)
            return []
        if self._twin is None:
            cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render,
                                                                UsdGeom.Tokens.proxy, UsdGeom.Tokens.guide])
            self._twin = []
            for name in ("DockedAMR", "CN7", "DockLift"):
                prim = self.stage.GetPrimAtPath(env.ROOT + "/" + name)
                if not prim:
                    continue
                r = cache.ComputeWorldBound(prim).ComputeAlignedRange()
                if not r.IsEmpty():
                    lo, hi = r.GetMin(), r.GetMax()
                    self._twin.append((lo[0], hi[0], lo[1], hi[1]))
            carb.log_warn("[CellGraph] 라이다 판정에서 뺄 B 물리 쌍둥이 %s" % [[round(v, 2) for v in r] for r in self._twin])
        return self._twin

    def structure_rects(self):
        """받침대 기둥(…VehicleBuffer…/Stand_*, 실행 중 충돌체가 붙음)과 셀 출입구 라이트 커튼 기둥의 World 외형. 차를 실은 채 그 위·사이로 지나가도록 설계된
        고정 구조물이라 라이다 판정에서 뺀다(2026-12-01: 출고 칸 진입에서 앞 0.25 m 기둥을 보고 멈춤). 기둥 자리에는 사람이
        설 수 없다. Play 뒤 한 번 잰다(받침대는 움직이지 않는다)."""
        if self._stands is None:
            cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render,
                                                                UsdGeom.Tokens.proxy, UsdGeom.Tokens.guide])
            self._stands = []
            for prim in self.stage.Traverse():
                path = str(prim.GetPath())
                stand = prim.GetName().startswith("Stand_") and "VehicleBuffer" in path
                # 셀 입·출구 라이트 커튼 기둥(…InfeedGuard_*/LightCurtainPost, Panel_*/Stile_*): AMR가 차를 실은 채 그
                # 사이(y ±1.13 m)로 지나가도록 놓인 고정 기둥(2026-12-02: 전방 출차에서 0.15 m 옆 기둥을 보고 멈춤)
                post = "InfeedGuard" in path and (prim.GetName() == "LightCurtainPost" or prim.GetName().startswith("Stile_"))
                if stand or post:
                    r = cache.ComputeWorldBound(prim).ComputeAlignedRange()
                    if not r.IsEmpty():
                        lo, hi = r.GetMin(), r.GetMax()
                        self._stands.append((lo[0], hi[0], lo[1], hi[1]))
            carb.log_warn("[CellGraph] 라이다 판정에서 뺄 받침대·출입구 기둥 %d개" % len(self._stands))
        return self._stands

    def guard(self, dt, step, want):
        """안전 라이다·외부 정지로 이번 스텝 속도 배율을 정한다. want: 가려는 속도 (vx, vy) World."""
        field = step.get("field", "full")
        accel = self.route["speed"].get("accel", .25)
        nominal = max(abs(want[0]) and self.route["speed"]["x"], abs(want[1]) and self.route["speed"]["y"], .05)
        scan = self.lidars is not None and self.safety.due(dt)
        if scan:
            self.dirty.update(SCAN_NODES)               # /scan_* LaserScan 발행(12.5 Hz, 판정을 쉬어도)
        if self.lidars is None:
            pass
        elif field == "idle" or self.physical:
            if self.safety.idle():
                carb.log_warn("[CellGraph] 안전 %s (판정 쉼: %s)" % (self.safety.state, step["name"]))
        elif scan:
            x, y, yaw = self.pose
            c, s = math.cos(-yaw), math.sin(-yaw)
            body_v = (c * want[0] - s * want[1], s * want[0] + c * want[1])
            target = step["target"]
            body_v = safety.brake_speed(body_v, math.hypot(target[0] - x, target[1] - y), accel)
            pts = safety.drop_inside_world(self.lidars.read(), self.pose, self.twin_rects() + self.structure_rects())
            raw, near = safety.judge(pts, self.footprint(), body_v, accel, field)
            raw = safety.fail_safe(raw, self.lidars.healthy)   # 센서 이상이면 보호 정지
            if self.safety.observe(raw, near):
                carb.log_warn("[CellGraph] 안전 %s @ %s (구역 %s, 가장 가까운 점 %s m, 정지 누적 %.1f s, 판정 속도 %.3f, %.3f)"
                              % (self.safety.state, step["name"], field,
                                 "-" if near is None else "%.2f" % near, self.safety.stopped_s, body_v[0], body_v[1]))
        scale = self.safety.ramp(dt, nominal, accel, hold=self.hold)
        self.publish_safety(field)
        return scale

    def write(self):
        x, y, yaw = self.pose
        self.xf.set(AMR, "xformOp:translate", (x, y, 0.))
        self.xf.set(AMR, "xformOp:rotateZ", math.degrees(yaw))
        self.xf.set(AMR + "/Hanger", "xformOp:translate", (0., 0., self.lift - LIFT_OFFSET))
        self.xf.flush()
        q = [0., 0., math.sin(yaw / 2.), math.cos(yaw / 2.)]
        vx, vy, wz = self.vel
        for node in ("Truth", "Odom"):
            self.io.set(node, "inputs:position", [x, y, 0.])
            self.io.set(node, "inputs:orientation", q)
            self.io.set(node, "inputs:linearVelocity", [vx, vy, 0.])
            self.io.set(node, "inputs:angularVelocity", [0., 0., wz])
        self.io.set("Tf", "inputs:translation", [x, y, 0.])
        self.io.set("Tf", "inputs:rotation", q)

    # ---- 셀 신호 ----
    def release_ok(self, station):
        data = self.release
        if any(data.get(name) != value for name, value in self.key(station).items()):
            return False
        return all(data.get(flag) is True for flag in self.route["release_flags"])

    def cell_event(self, value):
        event = _json(value)
        if event.get("code") == "docked":
            self.active_order = event.get("order")
            return
        if not self.carried or not self.active_order or event.get("order") != self.active_order:
            return
        corner = event.get("corner")
        if corner not in CORNERS or event.get("code") not in ("seated", "complete"):
            return
        names = ["Wheel_" + corner]
        if event.get("code") == "complete":
            names += ["Nut_%s_%d" % (corner, k) for k in range(5)]
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            for name in names:
                prim = self.stage.GetPrimAtPath(self.carried[0] + "/Fitted/" + name)
                if prim:
                    UsdGeom.Imageable(prim).GetVisibilityAttr().Set(UsdGeom.Tokens.inherited)

    def carry(self):
        x, y, yaw = self.pose
        lift = self.route["lift"]
        if self.carried is None and self.lift >= lift["stand"]:
            for path, (cx, cy, cz, cyaw) in self.cars.items():
                if math.hypot(cx - x, cy - y) < .10 and abs(wrap(cyaw - yaw)) < math.radians(2.):
                    cs, sn = math.cos(-yaw), math.sin(-yaw)
                    # AMR 위 차 어긋남(AMR 기준)은 핀 틈 안으로 제한된다(2026-12-02 사용자: 핀으로 덜 틀어지게). 회전은 핀이
                    # 거의 막지 않아(앞뒤 핀 폭 0.2 m) 그대로 둔다
                    dx = clamp(cs * (cx - x) - sn * (cy - y), PIN_GAP)
                    dy = clamp(sn * (cx - x) + cs * (cy - y), PIN_GAP)
                    self.carried = (path, dx, dy, wrap(cyaw - yaw))
                    carb.log_warn("[CellGraph] 차 들어 올림: AMR 위 어긋남 x %+.1f mm, y %+.1f mm, yaw %+.2f° (핀 틈 ±%.0f mm)"
                                  % (dx * 1e3, dy * 1e3, math.degrees(self.carried[3]), PIN_GAP * 1e3))
                    break
        if self.carried is None:
            return
        path, dx, dy, dyaw = self.carried
        cs, sn = math.cos(yaw), math.sin(yaw)
        z = -.09 if self.lift < lift["stand"] - 1e-4 else max(self.lift - LIFT_OFFSET, -.09)
        self.cars[path] = [x + cs * dx - sn * dy, y + sn * dx + cs * dy, z, yaw + dyaw]
        self.place(path, self.cars[path])
        if self.lift < lift["stand"] - 1e-4:
            self.carried = self.active_order = None

    # ---- 체결 설비 교대 ----
    def _visible(self, paths, visible):
        token = UsdGeom.Tokens.inherited if visible else UsdGeom.Tokens.invisible
        for path in paths:
            prim = self.stage.GetPrimAtPath(path)
            if prim:
                UsdGeom.Imageable(prim).CreateVisibilityAttr().Set(token)

    def release_car(self):
        """셀 입구: 물리 차·허브를 AMR 위 실제 차 자리(B 기준 + 실린 어긋남)로 옮긴 뒤 물리를 켠다. 도킹 전후로 차가
        같은 자리에 보이고, 장착·체결 로봇은 그 어긋남을 측정해 맞춘다(2026-12-02 사용자: 도킹 뒤에도 틀어지게)."""
        if self.carried:
            self.plant.seat_car(*self.carried[1:])
        self.plant.release_car()

    def enter_plant(self):
        """B 도킹: 보이는 AMR·차 → 물리 설비."""
        self.plant.activate()
        self.physical = True
        self._visible([AMR] + ([self.carried[0]] if self.carried else []), False)

    def leave_plant(self):
        """언도크: 물리 AMR 자세에서 운동학 AMR로. 실린 차의 휠·너트 4개 코너를 모두 보인다."""
        x, y, yaw = self.plant.deck()
        self.plant.deactivate()
        self.physical = False
        self.pose = [x, y, yaw]
        self._visible([AMR] + ([self.carried[0]] if self.carried else []), True)
        if self.carried:
            names = [n for c in CORNERS for n in ["Wheel_" + c] + ["Nut_%s_%d" % (c, k) for k in range(5)]]
            paths = [self.carried[0] + "/Fitted/" + n for n in names]
            self._visible(paths, True)
            found = [p for p in paths if self.stage.GetPrimAtPath(p)]
            shown = [p for p in found
                     if UsdGeom.Imageable(self.stage.GetPrimAtPath(p)).ComputeVisibility() == UsdGeom.Tokens.inherited]
            car = UsdGeom.Imageable(self.stage.GetPrimAtPath(self.carried[0])).ComputeVisibility()
            phys = getattr(self.plant, "_diag_wheels", None)
            if phys:                                          # 진단(CN7_VIS_DIAG): 보이는 휠 사본 − 물리 휠 위치
                import omni.timeline
                now = Usd.TimeCode(omni.timeline.get_timeline_interface().get_current_time()
                                   * self.stage.GetTimeCodesPerSecond())
                xc = UsdGeom.XformCache(now)
                for c in CORNERS:
                    prim = self.stage.GetPrimAtPath(self.carried[0] + "/Fitted/Wheel_" + c)
                    if prim:
                        p = xc.GetLocalToWorldTransform(prim).ExtractTranslation()
                        hidden = [str(q.GetPath()).rsplit("/Fitted/", 1)[-1] for q in Usd.PrimRange(prim)
                                  if q.IsA(UsdGeom.Imageable) and UsdGeom.Imageable(q).ComputeVisibility(now) == "invisible"][:3]
                        carb.log_warn("[VISDIAG] 언도크 Fitted Wheel_%s t=%s 위치 %s, 물리 %s, 차이 %.0f mm, 보임(now) %s, 숨은 것 %s" % (
                            c, now.GetValue(), [round(v, 3) for v in p], [round(float(v), 3) for v in phys[c]],
                            1000 * math.dist(p, phys[c]), UsdGeom.Imageable(prim).ComputeVisibility(now), hidden))
            carb.log_warn("[CellGraph] 언도크: %s Fitted %d/%d개 찾음, 보임 %d개, 차 %s, 편집 대상 %s"
                          % (self.carried[0], len(found), len(paths), len(shown), car,
                             self.stage.GetEditTarget().GetLayer().identifier.rsplit("/", 1)[-1]))
        else:
            carb.log_warn("[CellGraph] 언도크: 실은 차 없음(carried=None) — Fitted 휠을 보일 대상이 없다")

    def gate(self, station):
        """설비 인터록. (ok, 사유)."""
        if self.plant is None:
            return True, ""
        if not self.physical:
            return False, "plant_not_ready"
        return self.plant.can_leave(station)

    def note(self, text):
        if text != self.hold_note:
            self.hold_note = text
            if text:
                carb.log_warn("[CellGraph] " + text)

    # ---- 매 물리 스텝 ----
    def step_ros(self, dt, lift_cmd=None, states=(), field=None):
        """ROS 구동: 차량 제어기 역할만 한다. 경로는 mission.py가 /cmd_vel·/amr/lift_cmd로 몬다.
        속도는 drive(CmdDrive)가 사양 한계로 따르고, 안전 라이다 배율·외부 정지·B 인터록이 0까지 줄인다."""
        if lift_cmd is not None:
            self.lift_target = float(lift_cmd)
        for state in states:
            self.reported.add(state)               # run_headless 끝 판정(charging) 등이 본다
            if state == "docked":
                self.want_plant = True
            elif state == "undocked":
                self.want_plant = False            # 설비 인터록이 되면 물리 설비 → 운동학 AMR (아래)
        if not 0. < dt <= .1:
            return
        if self.physical and self.plant.fault:
            if not self.faulted:
                self.faulted = True
                carb.log_warn("[CellGraph] 설비 고장: AMR 정지")
            self.drive.reset()
            self.vel = (0., 0., 0.)
            self.write()
            return
        if self.want_plant and not self.physical and self.plant is not None and self.plant.ready:
            self.enter_plant()
        if self.want_plant and self.plant is None:
            self.want_plant = False
        if (not self.gate_passed and self.pose[0] >= self.route["gate_x"] - .05 and abs(self.pose[1]) < .2
                and self.plant is not None and getattr(self.plant, "car_kinematic", None)):
            self.gate_passed = True
            self.release_car()
            carb.log_warn("[CellGraph] 셀 입구: 물리 차·허브 물리 켬")
        x, y, yaw = self.pose
        cx, cy, _ = self.drive.cmd
        want = (math.cos(yaw) * cx - math.sin(yaw) * cy, math.sin(yaw) * cx + math.cos(yaw) * cy)
        far = (x + 1e3 * math.cos(math.atan2(want[1], want[0])), y + 1e3 * math.sin(math.atan2(want[1], want[0])))
        scale = self.guard(dt, {"name": "ros", "field": field or "full", "target": far}, want)
        if self.physical and not self.want_plant:
            ok, why = self.gate("B")               # 차량 쪽 인터록: mission이 undocked를 일찍 보내도 기다린다
            if ok:
                self.leave_plant()
                self.note(None)
            else:
                self.note("B 출발 대기: %s" % why)
        if self.physical:
            scale = 0.                             # 물리 설비가 잡고 있다: 언도크 전에는 움직이지 않는다
        self.vel = self.drive.step(self.pose, dt, scale)
        if self.lift_target is not None:
            self.lift += clamp(self.lift_target - self.lift, self.route["speed"]["lift"] * dt * scale)
        self.carry()
        self.write()
        at_target = self.lift_target is not None and abs(self.lift - self.lift_target) < 1e-6
        if self.lift_pub is None or abs(self.lift - self.lift_pub) > 5e-4 or (at_target and self.lift != self.lift_pub):
            self.lift_pub = self.lift              # /amr/lift: mission이 리프트 도착을 확인한다
            self.publish("LiftPub", "%.4f" % self.lift)

    def step(self, dt, work=None, release=None, events=()):
        """work·release는 최신 문자열(없으면 그대로), events는 이번 스텝에 들어온 목록."""
        if work is not None:
            self.work = _json(work)            # 받을 때 한 번만 해석
        if release is not None:
            self.release = _json(release)
        for value in events:
            self.cell_event(value)
        if not 0. < dt <= .1:
            return
        if self.physical and self.plant.fault:
            if not self.faulted:
                self.faulted = True
                self.report("fault")
            self.vel = (0., 0., 0.)
            self.write()
            return
        if self.index >= len(self.plan):
            self.vel = (0., 0., 0.)
            self.write()
            return
        if self.physical:
            self.diag_t += dt
            if self.diag_t >= DIAG_PERIOD:
                self.diag_t = 0.
                carb.log_warn("[CellGraph] 설비 " + self.plant.diag())
        step = self.plan[self.index]
        target = step["target"]
        lift = self.route["lift"][step["lift"]]
        self.elapsed += dt
        if step["name"] == "게이트" and self.plant is not None and getattr(self.plant, "car_kinematic", None):
            # 셀 입구에 오면 물리 차·허브 물리를 켠다(물리는 셀 안에서만, 2026-11-30): 도킹 전에 차가 패드에 자리 잡는다
            self.release_car()
            carb.log_warn("[CellGraph] 셀 입구: 물리 차·허브 물리 켬")

        if step.get("wait"):
            scale = self.guard(dt, step, (0., 0.))
            station = step["wait"]
            done = self.release_ok(station)
            timeout = self.route["auto_release_s"]
            if not done and timeout is not None and self.elapsed >= timeout:
                if not self.auto_noted:
                    carb.log_warn("[CellGraph] %s 자동 허가 (%.1f s) — 셀 미연결 시험용" % (station, timeout))
                    self.auto_noted = True
                done = True
            if self.plant is not None and not self.physical and self.plant.ready and self.plant.phase == "idle":
                self.enter_plant()                 # 설비가 AMR 도착 뒤에 준비된 경우
            if done:
                ok, why = self.gate(station)
                if not ok:
                    self.note("%s 출발 대기: %s" % (station, why))
                done = ok
            if done and self.hold:
                self.note("%s 출발 대기: hold" % station)
                done = False
            self.vel = (0., 0., 0.)
        else:
            x, y, yaw = self.pose
            speed, tol = self.route["speed"], self.route["tol"]
            dx, dy = target[0] - x, target[1] - y
            d_yaw = wrap(target[2] - yaw)
            # 속도 한계는 차체 방향 기준(KMP 1500: 앞뒤 1.0, 옆·대각 0.56 m/s, 2026-11-30). 예전에는 월드 x·y 축에 걸어서
            # 옆으로 가면서 1.0을 쓰는 구간이 있었다. 직선 경로를 지키게 두 성분을 같은 비율로 줄인다.
            c, s = math.cos(yaw), math.sin(yaw)
            bx, by = c * dx + s * dy, -s * dx + c * dy
            f = max(abs(bx) / (speed["x"] * dt), abs(by) / (speed["y"] * dt), 1.)
            mx_w, my_w = dx / f, dy / f
            mz = speed["yaw"] * dt
            scale = self.guard(dt, step, (mx_w / dt, my_w / dt))   # 1 / 0.3 / 0 사이(감속·가속은 accel로)
            mx_w, my_w, mz = mx_w * scale, my_w * scale, mz * scale
            self.pose[0] += mx_w
            self.pose[1] += my_w
            self.pose[2] = wrap(yaw + clamp(d_yaw, mz))
            self.vel = (mx_w / dt, my_w / dt, clamp(d_yaw, mz) / dt)
            done = (math.hypot(dx, dy) <= tol["pos"] and abs(d_yaw) <= tol["yaw"]
                    and abs(lift - self.lift) <= step.get("lift_tol", 1e-3) and scale > 0.)

        self.lift += clamp(lift - self.lift, self.route["speed"]["lift"] * dt * scale)
        if step.get("wait"):
            done = done and abs(lift - self.lift) <= 1e-3
        self.carry()
        if done:
            report = step.get("report")
            if report == "docked" and self.plant is not None and self.plant.ready:
                self.enter_plant()
            if step.get("wait") and self.physical:
                self.leave_plant()                 # 작업 끝: 물리 설비 → 운동학 AMR
            if report == "docked":
                nxt = self.plan[self.index + 1] if self.index + 1 < len(self.plan) else {}
                self.publish_station(nxt.get("wait", "B"))   # /amr/dock_pose를 /amr/state보다 먼저
            if report == "charging" and self.lidars is not None:
                carb.log_warn("[CellGraph] 안전 정지 누적 %.1f s (사람 감지·외부 정지)" % self.safety.stopped_s)
            if report:
                self.report(report)
            self.index += 1
            self.elapsed = 0.
            self.hold_note = None
            self.auto_noted = False
            if self.index < len(self.plan) and self.plan[self.index].get("wait"):
                self.publish_station(self.plan[self.index]["wait"])
        self.write()
        if time.monotonic() - self.log_at >= LOG_PERIOD:
            self.log_at = time.monotonic()
            carb.log_info("[CellGraph] %s pose=(%.3f, %.3f, %.1f deg) lift=%.3f carried=%s"
                          % (step["name"], self.pose[0], self.pose[1],
                             math.degrees(self.pose[2]), self.lift, bool(self.carried)))


def _local_rect(stage, path):
    """차 prim 자기 좌표의 바닥 외형 (x0, x1, y0, y1). 없으면 None."""
    prim = stage.GetPrimAtPath(path)
    if not prim:
        return None
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    box = cache.ComputeUntransformedBound(prim).ComputeAlignedRange()
    if box.IsEmpty():
        return None
    lo, hi = box.GetMin(), box.GetMax()
    return (float(lo[0]), float(hi[0]), float(lo[1]), float(hi[1]))
