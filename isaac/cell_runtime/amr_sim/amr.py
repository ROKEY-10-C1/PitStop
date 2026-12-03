"""AMR 차량 제어기 — 경로는 services/amr/mission.py가 /amr_1/cmd_vel·lift_cmd·state로 몬다(2026-12-01부터 유일한 구동).

운동학 이동이다(PhysX 힘 없음). 자세·차 위치는 session 레이어에만 쓰므로 Stop하면 되돌릴 수 있다.
물리 설비(plant, plant.CellPlant)가 붙어 있으면 B 도킹~언도크 구간은 물리 설비로 교대한다:
B에서 보이는 AMR·차를 숨기고 물리 차를 보이며, 언도크 때 다시 운동학 AMR로 돌아온다.
B 출발은 mission의 undocked에 더해 설비 인터록(can_leave)도 만족해야 한다.
안전 라이다(lidar.Lidars → safety.judge): 진행 방향 경고 구역에 사람이 있으면 감속, 보호 구역이면 정지, 1 s 비면 다시 출발.
외부 일시정지(hold, /cell/hold): 같은 감속으로 선다. 풀리면 그 자리에서 이어 간다.
한 스텝의 xformOp 쓰기는 SessionXforms에 모았다가 write() 끝에서 한 번에 쓴다.
발행 노드 입력은 GraphIO로 채우고, 이번 스텝에 바뀐 String/PoseStamped 발행 노드 이름을 `dirty`에 모은다.
"""
import json
import math

import carb
from pxr import Sdf, Usd, UsdGeom

from . import safety
from .drive import CmdDrive
from common.cell.plan import clamp, make_plan, wrap
from .session_xform import SessionXforms

CARS = [f"/World/Factory/LeftVehicleBuffer/Vehicle_{i}" for i in range(3)]
from common.contract import WHEELS as CORNERS
from common.amr_topics import amr_name, amr_node, amr_prim, parked_prim
AMR = amr_prim(1)                          # AMR 1의 prim(예전 상수). 클래스 안에서는 self.path
LIFT_OFFSET = .16
# 행거 핀(로케이터 블록) 안쪽 면과 차 하부 커버 사이 틈: 앞뒤·좌우 각 5 mm(isaac/cell_runtime/physics/cell.py 로케이터 ±0.585 m,
# 커버 ±0.580 m, 끝 0.415/4.125 m vs 0.420/4.120 m, 2026-12-02 측정). 들어 올리면 핀 모따기가 차를 이 틈 안으로 밀어 넣는다
PIN_GAP = .005
SCAN_NODES = ("ScanFL", "ScanRR")         # 그래프 LaserScan 읽기 노드 (build_cell_graph.scan_graph), AMR k는 amr_node(이름, k)


class Amr:
    def __init__(self, stage, route, io, k=1):
        self.stage, self.route, self.io = stage, route, io
        self.k, self.amr_id, self.path = int(k), amr_name(k), amr_prim(k)   # AMR 번호·상태 JSON의 amr 값·장면 prim
        self.scan_nodes = tuple(amr_node(n, k) for n in SCAN_NODES)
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
        self._map = None                       # 맵 고정 구조물 외형(map_rects, 처음 판정 때 한 번 잰다)
        cfg = route.get("safety")
        if cfg:
            from .lidar import Lidars
            # 라이다 prim 경로는 AMR 1 기준으로 저장돼 있다 → 이 AMR의 prim 아래로 바꾼다
            self.lidars = Lidars([{**s, "path": self.path + s["path"][len(AMR):]} for s in cfg["sensors"]])
            self.body_rect = tuple(cfg["body"])
            self.car_rects = {path: _local_rect(stage, path) for path in CARS}
            carb.log_warn("[CellGraph] 안전 라이다 %d개, 몸 %s" % (len(cfg["sensors"]), self.body_rect))
        self.drive = CmdDrive(route["speed"])
        self.xf = SessionXforms(stage)
        self.clear_session()
        self.reset()

    # ---- 장면 ----
    def clear_session(self):
        layer = self.stage.GetSessionLayer()
        edit, count = Sdf.BatchNamespaceEdit(), 0
        for path in (self.path, *CARS):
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
        self._map = None
        self._posts = []
        self.pose = list(self.route["start"])
        self.lift = 0.
        self.vel = (0., 0., 0.)
        self.index = 0
        self.carried = self.active_order = None
        self.reported = set()
        self.physical = False                  # True: B 작업 구간(물리 설비가 보임)
        self.hold_note = None                  # 인터록 대기 사유 (바뀔 때만 로그)
        self.faulted = False
        self.safety.reset()
        self.drive.reset()
        self.lift_target = None                # 마지막 /amr_1/lift_cmd
        self.gate_passed = False               # 셀 입구를 지나 물리 차를 켰는가
        self.want_plant = False                # docked를 받았는데 설비가 아직 준비 전
        self.lift_pub = None                   # 마지막으로 발행한 리프트 값
        self.safety_pub = None                 # 마지막으로 발행한 (state, field, hold). 첫 진행 스텝에 발행한다
        self.cars = {path: list(value) for path, value in self.home.items()}
        self.io.set(self.node("SafetyPub"), "inputs:data", "")
        self.dirty.clear()
        for path, value in self.cars.items():
            self.place(path, value)
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            for path in (self.path, *self.cars):
                prim = self.stage.GetPrimAtPath(path)
                if prim:
                    UsdGeom.Imageable(prim).CreateVisibilityAttr().Set(UsdGeom.Tokens.inherited)
            for path in self.cars:
                fitted = self.stage.GetPrimAtPath(path + "/Fitted")
                for part in (fitted.GetChildren() if fitted else []):
                    UsdGeom.Imageable(part).GetVisibilityAttr().Set(UsdGeom.Tokens.invisible)
            # 처음에는 충전 칸 k에 서 있는 모습(parked_prim)만 보인다. 자기 주문이 시작돼 첫 명령을 받으면 그것을 숨기고 진짜 AMR을
            # 출발점에 보인다(spawn, 2026-12-03). 숨은 동안에도 출발점 자세(odom·TF)를 발행해 위치 추정은 출발점에서 잡혀 있다.
            # 라이다는 깊이 렌더라 숨은 AMR은 다른 AMR에게 보이지 않는다.
            # 위에서 세션 레이어에 보이게(inherited)를 썼으므로 숨김도 같은 세션 레이어에 써야 이긴다
            # AMR prim 전체가 아니라 겉모습(Body·Hanger)만 숨긴다: 라이다 센서(자식 prim)까지 숨기면 스캔이 안 나와 AMCL이
            # 위치를 못 잡는다(2026-12-03 실측). 센서는 한 대일 때와 똑같이 둔다
            self.spawned = False
            self._visible([self.path], True)
            self._visible(self.shell(), False)
            # 충전 칸 모습: 1번은 처음부터 표시하지 않는다(가장 먼저 출발할 AMR, 2026-12-03 사용자 요청). 2·3번만 보인다
            self._visible([parked_prim(self.k)], self.k != 1)
        self.write()

    # ---- 발행 ----
    def node(self, base):
        """이 AMR의 그래프 노드 이름(AMR 1은 예전 이름 그대로)."""
        return amr_node(base, self.k)

    def publish(self, node, value):
        if self.io.set(node, "inputs:data", value):
            self.dirty.add(node)

    def publish_safety(self, field):
        """/amr_<k>/safety: 상태·구역 세트·외부 정지가 바뀔 때만."""
        key = (self.safety.state, field, self.hold)
        if key == self.safety_pub:
            return
        self.safety_pub = key
        near = self.safety.nearest
        self.publish(self.node("SafetyPub"), json.dumps({
            "amr": self.amr_id, "state": self.safety.state, "field": field, "hold": self.hold,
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
        """받침대 기둥(…VehicleBuffer…/Stand_*, 실행 중 충돌체가 붙음)의 World 외형. 차를 실은 채 그 위로 지나가도록 설계된
        고정 구조물이라 라이다 판정에서 뺀다(2026-12-01: 출고 칸 진입에서 앞 0.25 m 기둥을 보고 멈춤). 기둥 자리에는 사람이
        설 수 없다. Play 뒤 한 번 잰다(받침대는 움직이지 않는다)."""
        if self._stands is None:
            cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render,
                                                                UsdGeom.Tokens.proxy, UsdGeom.Tokens.guide])
            self._stands, self._posts = [], []
            for prim in self.stage.Traverse():
                name, path = prim.GetName(), str(prim.GetPath())
                stand = name.startswith("Stand_") and "VehicleBuffer" in path
                # 셀 입구·출구 라이트 커튼 기둥(…Guard_0/LightCurtainPost): 차가 그 사이로 지나도록 놓인 고정 설비
                post = name == "LightCurtainPost"
                if stand or post:
                    r = cache.ComputeWorldBound(prim).ComputeAlignedRange()
                    if not r.IsEmpty():
                        lo, hi = r.GetMin(), r.GetMax()
                        (self._stands if stand else self._posts).append((lo[0], hi[0], lo[1], hi[1]))
            carb.log_warn("[CellGraph] 라이다 판정에서 뺄 받침대 기둥 %d개, 라이트 커튼 기둥 %d개"
                          % (len(self._stands), len(self._posts)))
        return self._stands + self._posts

    def post_rects(self):
        """라이다 판정에서 뺀 라이트 커튼 기둥(차 외형 접촉 판정용)."""
        if self._stands is None:
            self.structure_rects()
        return self._posts

    def map_rects(self):
        """맵 고정 구조물(/World/Factory 아래 벽·기둥·펜스·설비, 레일·너트 매거진)의 World 외형 (x0, x1, y0, y1, 키 큼).
        라이다가 봐도 멈추지 않게 판정에서 뺀다(safety.map_rect). 공장 쪽 차(…Vehicle_*)와 받침대(structure_rects)는 빼지
        않는다. Play 뒤 한 번 잰다(고정 구조물은 움직이지 않는다)."""
        if self._map is None:
            cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render,
                                                                UsdGeom.Tokens.proxy])
            self._map = []
            roots = [p for p in self.stage.GetPrimAtPath("/World").GetChildren()
                     if p.GetName() == "Factory" or p.GetName().startswith("Rail") or p.GetName().endswith("NutMagazine")]
            for root in roots:
                for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
                    path = str(prim.GetPath())
                    if "/Vehicle_" in path or "VehicleBuffer" in path or not prim.IsA(UsdGeom.Gprim):
                        continue
                    r = cache.ComputeWorldBound(prim).ComputeAlignedRange()
                    if r.IsEmpty():
                        continue
                    rect = safety.map_rect(r.GetMin(), r.GetMax())
                    if rect is not None:
                        self._map.append(rect)
            carb.log_warn("[CellGraph] 라이다 판정에서 뺄 맵 고정 구조물 %d개(그중 접촉 정지 대상 %d개)"
                          % (len(self._map), sum(1 for r in self._map if r[4])))
        return self._map

    def guard(self, dt, step, want):
        """외부 정지(hold)와 가감속으로 이번 스텝 속도 배율을 정한다. 라이다 안전 판정은 없다. want: 가려는 속도 (vx, vy) World."""
        field = step.get("field", "full")
        accel = self.route["speed"].get("accel", .25)
        nominal = max(abs(want[0]) and self.route["speed"]["x"], abs(want[1]) and self.route["speed"]["y"], .05)
        scan = self.lidars is not None and self.safety.due(dt)
        if scan:
            self.dirty.update(self.scan_nodes)               # /scan_* LaserScan 발행(12.5 Hz, 판정을 쉬어도)
        # 안전 정지·감속 판정은 없앴다(2026-12-03): 라이다 스캔만 발행하고 상태는 항상 clear
        scale = self.safety.ramp(dt, nominal, accel, hold=self.hold)
        self.publish_safety(field)
        return scale

    def write(self):
        x, y, yaw = self.pose
        self.xf.set(self.path, "xformOp:translate", (x, y, 0.))
        self.xf.set(self.path, "xformOp:rotateZ", math.degrees(yaw))
        self.xf.set(self.path + "/Hanger", "xformOp:translate", (0., 0., self.lift - LIFT_OFFSET))
        self.xf.flush()
        q = [0., 0., math.sin(yaw / 2.), math.cos(yaw / 2.)]
        vx, vy, wz = self.vel
        for node in (self.node("Truth"), self.node("Odom")):
            self.io.set(node, "inputs:position", [x, y, 0.])
            self.io.set(node, "inputs:orientation", q)
            self.io.set(node, "inputs:linearVelocity", [vx, vy, 0.])
            self.io.set(node, "inputs:angularVelocity", [0., 0., wz])
        self.io.set(self.node("Tf"), "inputs:translation", [x, y, 0.])
        self.io.set(self.node("Tf"), "inputs:rotation", q)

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
    def spawn(self):
        """주문 시작: 충전 칸의 모습을 숨기고 AMR을 출발점에 보인다(앞 AMR은 이미 B를 통과했다 — cell_dispatcher가 보장)."""
        self.spawned = True
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            self._visible([parked_prim(self.k)], False)
            self._visible(self.shell(), True)
        carb.log_warn("[CellGraph] AMR %d 생성: 주문 시작, 시작점 %s" % (self.k, [round(v, 3) for v in self.pose]))

    def shell(self):
        """AMR 겉모습(차체·행거). 라이다 센서는 들어 있지 않다."""
        return [self.path + "/Body", self.path + "/Hanger"]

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
        self._visible([self.path] + ([self.carried[0]] if self.carried else []), False)

    def leave_plant(self):
        """언도크: 물리 AMR 자세에서 운동학 AMR로. 실린 차의 휠·너트 4개 코너를 모두 보인다."""
        x, y, yaw = self.plant.deck()
        self.plant.deactivate()
        self.physical = False
        self.pose = [x, y, yaw]
        self._visible([self.path] + ([self.carried[0]] if self.carried else []), True)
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
    def step(self, dt, lift_cmd=None, states=(), field=None):
        """차량 제어기 역할만 한다. 경로는 mission.py가 /amr_1/cmd_vel·lift_cmd로 몬다.
        속도는 drive(CmdDrive)가 사양 한계로 따르고, 안전 라이다 배율·외부 정지·B 인터록이 0까지 줄인다."""
        if not self.spawned:
            moving = any(abs(v) > 1e-6 for v in (getattr(self.drive, "cmd", None) or ()))
            if lift_cmd is None and not moving:
                # 출발점 자세와 라이다 스캔은 계속 낸다: 스캔이 없으면 AMCL이 위치를 못 내고 mission이 주문 서버를 열지
                # 않아 첫 명령이 영영 안 온다(2026-12-03 실측, guard()를 건너뛰어 /scan_*가 사라졌다)
                if 0. < dt <= .1 and self.lidars is not None and self.safety.due(dt):
                    self.dirty.update(self.scan_nodes)
                self.write()
                return
            self.spawn()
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
            self.lift_pub = self.lift              # /amr_1/lift: mission이 리프트 도착을 확인한다
            self.publish(self.node("LiftPub"), "%.4f" % self.lift)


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
