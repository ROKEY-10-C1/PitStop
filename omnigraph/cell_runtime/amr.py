"""AMR 경로 상태머신 — 입고 칸 → A/B/C(셀 허가 대기) → 전방 출차 → 동쪽 복귀 → 출고 칸 → 빈 차 복귀.

운동학 이동이다(PhysX 힘 없음). 자세·차 위치는 session 레이어에만 쓰므로 Stop하면 되돌릴 수 있다.
한 스텝의 xformOp 쓰기는 SessionXforms에 모았다가 write() 끝에서 한 번에 쓴다.
발행 노드 입력은 GraphIO로 채우고, 이번 스텝에 바뀐 String/PoseStamped 발행 노드 이름을 `dirty`에 모은다.
"""
import json
import math
import time

import carb
from pxr import Sdf, Usd, UsdGeom

from .plan import clamp, make_plan, wrap
from .session_xform import SessionXforms

AMR = "/World/RosAmr"
CARS = [f"/World/Factory/LeftVehicleBuffer/Vehicle_{i}" for i in range(3)]
CORNERS = ("FL", "FR", "RL", "RR")
LIFT_OFFSET = .16
LOG_PERIOD = 2.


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
        self.pose = list(self.route["start"])
        self.lift = 0.
        self.vel = (0., 0., 0.)
        self.index = 0
        self.elapsed = 0.
        self.carried = self.active_order = None
        self.work, self.release = {}, {}
        self.log_at = 0.
        self.cars = {path: list(value) for path, value in self.home.items()}
        self.io.set("StationPub", "inputs:data", "")
        self.io.set("StatePub", "inputs:data", "")
        self.dirty.clear()
        for path, value in self.cars.items():
            self.place(path, value)
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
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
                    self.carried = (path, cs * (cx - x) - sn * (cy - y),
                                    sn * (cx - x) + cs * (cy - y), wrap(cyaw - yaw))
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

    # ---- 매 물리 스텝 ----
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
        if self.index >= len(self.plan):
            self.vel = (0., 0., 0.)
            self.write()
            return
        step = self.plan[self.index]
        target = step["target"]
        lift = self.route["lift"][step["lift"]]
        self.elapsed += dt

        if step.get("wait"):
            done = self.release_ok(step["wait"])
            timeout = self.route["auto_release_s"]
            if not done and timeout is not None and self.elapsed >= timeout:
                carb.log_warn("[CellGraph] %s 자동 허가 (%.1f s) — 셀 미연결 시험용"
                              % (step["wait"], timeout))
                done = True
            self.vel = (0., 0., 0.)
        else:
            x, y, yaw = self.pose
            speed, tol = self.route["speed"], self.route["tol"]
            dx, dy = target[0] - x, target[1] - y
            d_yaw = wrap(target[2] - yaw)
            mx, my, mz = speed["x"] * dt, speed["y"] * dt, speed["yaw"] * dt
            self.pose[0] += clamp(dx, mx)
            self.pose[1] += clamp(dy, my)
            self.pose[2] = wrap(yaw + clamp(d_yaw, mz))
            self.vel = (clamp(dx, mx) / dt, clamp(dy, my) / dt, clamp(d_yaw, mz) / dt)
            done = (math.hypot(dx, dy) <= tol["pos"] and abs(d_yaw) <= tol["yaw"]
                    and abs(lift - self.lift) <= 1e-3)

        self.lift += clamp(lift - self.lift, self.route["speed"]["lift"] * dt)
        if step.get("wait"):
            done = done and abs(lift - self.lift) <= 1e-3
        self.carry()
        if done:
            report = step.get("report")
            if report and report.startswith("docked"):
                station = "C" if report.endswith("_c") else ("B" if report.endswith("_b") else "A")
                self.publish_station(station)      # /amr/dock_pose를 /amr/state보다 먼저
            if report:
                self.report(report)
            self.index += 1
            self.elapsed = 0.
            if self.index < len(self.plan) and self.plan[self.index].get("wait"):
                self.publish_station(self.plan[self.index]["wait"])
        self.write()
        if time.monotonic() - self.log_at >= LOG_PERIOD:
            self.log_at = time.monotonic()
            carb.log_info("[CellGraph] %s pose=(%.3f, %.3f, %.1f deg) lift=%.3f carried=%s"
                          % (step["name"], self.pose[0], self.pose[1],
                             math.degrees(self.pose[2]), self.lift, bool(self.carried)))
