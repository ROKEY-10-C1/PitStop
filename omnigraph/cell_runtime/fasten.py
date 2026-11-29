"""실제 체결 로봇 — wheel_fasten_sim/fastening.py의 FastenController·FastenCell을 셀 런타임에 붙인다.

장면: cell_scene.usda가 체결 장면(wheel_fasten.usda)을 약한 subLayer로 겹친다. 같은 World 좌표라
물리 AMR(/World/Live/DockedAMR)·리프트·차·허브·휠, 체결 로봇 2대, 너트 매거진이 B(2.27 m)에 그대로 있다.

공정 구간 (운동학 AMR ↔ 물리 설비 교대):
    B 정차(docked_b)  보이는 AMR·차를 숨기고 물리 설비를 보인다 (activate)
    B 대기            전륜 체결, 후륜 가조립(물리 휠은 B 도착 때 숨긴 채 생성, 장착 로봇 insert 완료 시 보임)
    B → C             출발 조건 확인 후 이송 유지 관절을 걸고, 힘 구동(FastenCell.drive_deck)으로 이동.
                      이동 중 재장전 가능, 적재 상대 위치·통과 영역 여유를 매 스텝 검사
    C 대기            정차 유지(drive_deck), 후륜 체결 (명령 시 그 후륜의 이송 유지 관절 해제)
    언도크            물리 설비를 숨기고 운동학 AMR로 돌아간다 (deactivate)

검사·구동 로직은 FastenCell 메서드를 그대로 쓴다(독립 체결 시험에서 검증한 값).
USD 변경은 호출자(Runtime)가 session 레이어 EditContext 안에서 부른다.
"""
import os
import sys

import carb
import numpy as np

from .robots import RobotSlot

_HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(_HERE))
STOP_TOL = .006                       # FastenCell과 같은 정차 허용 오차(m)
STILL_SPEED = .025                    # 정차로 보는 속도(m/s)
SESSION_ROOTS = ("/World/Live", "/World/LeftFastenRobot", "/World/RightFastenRobot",
                 "/World/LeftNutMagazine", "/World/RightNutMagazine",
                 "/World/FastenedJoints", "/World/TransportHolds", "/World/ReloadedNuts")


def _fastening():
    for sub in ("wheel_cell", "wheel_fasten_sim"):
        path = os.path.join(REPO, sub)
        if path not in sys.path:
            sys.path.insert(0, path)
    import fastening
    return fastening


def reason_code(message):
    """컨트롤러 메시지를 state 토픽용 짧은 사유로 줄인다(':' 없이)."""
    text = (message or "").lower()
    for key, code in (("timeout", "timeout"), ("ik", "ik"), ("seating window", "wheel"),
                      ("blocked", "path"), ("no clear", "path"), ("magazine", "magazine"),
                      ("alignment", "align"), ("reload", "reload"), ("retention", "nut")):
        if key in text:
            return code
    return "control"


class FastenPlant:
    """B~C 물리 설비 하나(물리 AMR·차·체결 로봇 2대). 1사이클용 — Stop하면 새로 만든다."""

    def __init__(self, stage, live="/World/Live"):
        from pxr import UsdGeom
        F = _fastening()
        self.F, self.UsdGeom = F, UsdGeom
        self.stage, self.live = stage, live
        self.cell = F.FastenCell(stage, "full")
        for robot in self.cell.controllers:
            robot.enter("IDLE")                  # 외부 명령(request_fasten)으로만 시작
        self.by_corner = {robot.task.corner: robot for robot in self.cell.controllers}   # FL, FR
        self.active = False
        self.phase = "idle"                      # idle → B → move → C → done
        self.rear = set()                        # 가조립된 후륜 측면 "L"/"R"
        self.holds = {}                          # 후륜 → 이송 유지 관절 enabled attr
        self.fault = None

    # ---- 보이기 ----
    def _show(self, visible):
        token = self.UsdGeom.Tokens.inherited if visible else self.UsdGeom.Tokens.invisible
        self.UsdGeom.Imageable(self.stage.GetPrimAtPath(self.live)).GetVisibilityAttr().Set(token)

    def activate(self):
        self._show(True)
        self.active = True
        self.phase = "B"
        # 후륜 물리 휠은 독립 체결 시험(FastenCell FRONT 시작)과 같은 시점에 만든다. 전륜 체결이 끝난 뒤에
        # 만들면 RR 휠이 허브에 붙은 채(간격 0.2 mm) 고정돼 C에서 안착 범위를 벗어났다(2026-11-29 시험).
        # 장착 로봇이 가짜인 동안은 보이지 않게 두었다가 장착 로봇의 insert 완료 때 보인다.
        self.cell.mount_rear()
        self._rear_visible("L", False)
        self._rear_visible("R", False)
        carb.log_warn("[CellGraph] 체결 설비 활성화 (B), 후륜 물리 휠 준비(숨김)")

    def _rear_visible(self, side, visible):
        token = self.UsdGeom.Tokens.inherited if visible else self.UsdGeom.Tokens.invisible
        for part in ("Wheel", "Tire"):
            prim = self.stage.GetPrimAtPath(f"{self.live}/R{side}/{part}")
            if prim:
                self.UsdGeom.Imageable(prim).GetVisibilityAttr().Set(token)

    def deactivate(self):
        self.cell.stop_drive()
        self._show(False)
        self.active = False
        self.phase = "done"

    # ---- 상태 ----
    def deck(self):
        """물리 AMR (x, y, yaw)."""
        pose = self.cell.deck_pose()
        yaw = float(np.arctan2(pose.rotation[1, 0], pose.rotation[0, 0]))
        return float(pose.xyz[0]), float(pose.xyz[1]), yaw

    def at(self, x):
        dx, dy, _ = self.deck()
        return np.hypot(dx - x, dy) <= STOP_TOL

    def diag(self):
        """진단 한 줄: 물리 AMR 위치, 후륜 휠-허브 거리(mm)."""
        x, y, _ = self.deck()
        cache = self.UsdGeom.XformCache()
        reader = self.cell.controllers[0].task
        gaps = {}
        for corner in ("RL", "RR"):
            if corner[-1] in self.rear:
                root = f"/World/Live/{corner}"
                hub, wheel = (reader.get_world_pose(root + "/" + p, cache) for p in ("Hub", "Wheel"))
                gaps[corner] = round(1000 * float(np.linalg.norm(wheel.xyz - hub.xyz)), 2)
        return "deck=(%.4f, %.4f) phase=%s rear_gap_mm=%s robots=%s" % (
            x, y, self.phase, gaps, [r.state for r in self.cell.controllers])

    def fail(self, message):
        self.cell.stop_drive()
        for robot in self.cell.controllers:
            robot.speed(np.zeros(5))
        self.fault = message
        carb.log_error("[CellGraph] 체결 설비 오류: " + message)

    def front_done(self):
        """두 로봇 모두 전륜 체결 완료(재장전 중이거나 끝난 것 포함)."""
        return all(r.operation == "reload" or (r.state == "DONE" and r.task.corner.startswith("F"))
                   for r in self.cell.controllers)

    def rear_done(self):
        return all(r.state == "DONE" and r.operation == "fasten" and r.task.corner.startswith("R")
                   for r in self.cell.controllers)

    # ---- 후륜 가조립 (장착 가짜 로봇 insert 완료) ----
    def mount_rear(self, corner):
        side = corner[-1]
        if not self.active or self.phase != "B" or not self.at(self.cell.index):
            return "not_docked"
        if side in self.rear:
            return None
        self._rear_visible(side, True)
        self.rear.add(side)
        carb.log_warn("[CellGraph] %s 후륜 가조립 (모사)" % corner)
        return None

    # ---- B 출발 ----
    def can_leave_b(self):
        """(ok, 사유). FastenCell FRONT → INDEX_RELOAD 전환 조건과 같다."""
        if self.fault:
            return False, "fault"
        if not self.active or self.phase != "B":
            return False, "not_docked"
        if not self.front_done():
            return False, "front_fasten"
        if self.rear != {"L", "R"}:
            return False, "rear_mount"
        if not self.at(self.cell.index):
            return False, "stop_b"
        cache = self.UsdGeom.XformCache()
        reader = self.cell.controllers[0].task
        for corner in ("RL", "RR"):
            root = f"/World/Live/{corner}"
            hub, wheel = (reader.get_world_pose(root + "/" + part, cache) for part in ("Hub", "Wheel"))
            if (np.linalg.norm(wheel.xyz - hub.xyz) > .0065
                    or wheel.rotation[:, 2] @ hub.rotation[:, 2] < np.cos(np.deg2rad(2.7))):
                return False, "rear_retain_" + corner
        try:
            self.cell.reload_clearance()
        except RuntimeError:
            return False, "robots_clear"
        return True, ""

    def begin_move(self):
        self.cell.begin_move()                   # 후륜 이송 유지 관절 + 적재 기준 자세
        self.holds = dict(zip(("RL", "RR"), self.cell.transport_holds))
        self.phase = "move"

    def drive(self, dt):
        """B→C 한 스텝. 도착하면 True. 오류면 fail() 후 False."""
        if self.fault:
            return False
        try:
            self.cell.reload_clearance()
            self.cell.verify_payload()
            arrived = self.cell.drive_deck(dt)
        except RuntimeError as error:
            self.fail(str(error))
            return False
        if arrived:
            self.phase = "C"
            self.cell.metrics["index_relative_drift_mm"] = self.cell.max_payload_mm
            carb.log_warn("[CellGraph] C 도착 x=%.4f, 적재 상대 편차(mm) %s"
                          % (self.cell.metrics["amr_x_m"],
                             {k: round(v, 3) for k, v in self.cell.max_payload_mm.items()}))
        return arrived

    def hold_c(self, dt):
        """C 정차 유지. FastenCell REAR 상태와 같은 기준: 위치 ±6 mm, 속도 0.025 m/s를 한 스텝이라도 넘으면 실패.
        최대 속도는 c_max_speed_m_s로 남긴다."""
        if self.fault or self.phase != "C":
            return
        try:
            self.cell.drive_deck(dt)
            m = self.cell.metrics
            m["c_max_speed_m_s"] = max(m.get("c_max_speed_m_s", 0.), m["amr_speed_m_s"])
            if np.hypot(m["amr_x_m"] - self.cell.final, m["amr_y_m"]) > STOP_TOL or m["amr_speed_m_s"] > STILL_SPEED:
                raise RuntimeError("AMR left the stationary C envelope")
        except RuntimeError as error:
            self.fail(str(error))

    def release_hold(self, corner):
        hold = self.holds.pop(corner, None)
        if hold is not None and not hold.Set(False):
            raise RuntimeError("Could not release rear transport hold " + corner)

    def can_leave_c(self):
        if self.fault:
            return False, "fault"
        if self.phase != "C":
            return False, "not_at_c"
        if not self.rear_done():
            return False, "rear_fasten"
        return True, ""


class FastenRobot(RobotSlot):
    """체결 로봇 칸. 명령: "<corner>:tighten", "<corner>:reload". side left = FL·RL, right = FR·RR."""

    STEPS = ("tighten", "reload")

    def __init__(self, name, side):
        self.side = side                         # "L" | "R"
        self.plant = None
        super().__init__(name)

    def bind(self, plant):
        self.plant = plant
        self.reset()

    @property
    def controller(self):
        return self.plant.by_corner["F" + self.side] if self.plant else None

    def start(self, wheel, step):
        if wheel[-1] != self.side:
            return self.finish("fail:side")
        if step not in self.STEPS:
            return self.finish("fail:unknown_step")
        plant, robot = self.plant, self.controller
        if plant is None or not plant.active:
            return self.finish("fail:not_docked")
        if plant.fault:
            return self.finish("fail:fault")
        try:
            if step == "reload":
                robot.request_reload()
            elif wheel.startswith("F"):
                if plant.phase != "B" or not plant.at(plant.cell.index):
                    return self.finish("fail:not_docked")
                robot.request_fasten(wheel)
            else:
                if plant.phase != "C":
                    return self.finish("fail:not_docked")
                plant.release_hold(wheel)
                robot.request_fasten(wheel)
        except (RuntimeError, ValueError) as error:
            carb.log_warn("[CellGraph] %s %s:%s 거절: %s" % (self.name, wheel, step, error))
            return self.finish("fail:" + ("state" if isinstance(error, RuntimeError) else "side"))
        carb.log_warn("[CellGraph] %s %s:%s 시작" % (self.name, wheel, step))
        return None

    def update(self, dt):
        robot = self.controller
        if robot is None:
            return None
        state = robot.update(dt)                 # IDLE/DONE/FAILED에서는 바로 돌아온다
        if not self.busy:
            return None
        if state == "DONE":
            carb.log_warn("[CellGraph] %s %s:%s 완료 %s" % (self.name, *self.job, _summary(robot)))
            return self.finish("done")
        if state == "FAILED":
            carb.log_error("[CellGraph] %s %s:%s 실패: %s" % (self.name, *self.job, robot.message))
            return self.finish("fail:" + reason_code(robot.message))
        return None


def _summary(robot):
    m = robot.metrics
    keys = ("seat_error_mm", "attached_nuts", "loaded_nuts", "magazine_error_mm", "nut_drift_mm")
    return {k: (round(m[k], 3) if isinstance(m[k], float) else m[k]) for k in keys if k in m}
