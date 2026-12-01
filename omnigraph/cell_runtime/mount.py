"""장착 로봇 칸 — mount_control.MountSide 단계를 ROS2 명령 하나씩 실행한다.

토픽 계약은 cn7_common/contract.py: "<wheel>:<step>" → "<wheel>:<step>:done|fail:<reason>|busy".
단계 매핑은 standalone ROS2 실행(wheel_mount_sim/cell_mount_ros2.py step_program)과 같다:
    prepare, wait_tire, pick(측정+집기), transfer, align, insert, release(놓고 후퇴), home, judge
허브 쪽 단계(transfer, align, insert, release)는 로봇이 그 바퀴 작업 위치에 있을 때만 받는다(plant.hub_ready):
캐리지 P+(FL·FR)·P0(RL·RR).
"""
import carb

from .robots import RobotSlot

from cn7_common.contract import MOUNT_AT_HUB as AT_HUB, MOUNT_STEPS as STEPS, mount_step_allowed


class MountRobot(RobotSlot):
    def __init__(self, name, side):
        self.side = side                         # "L" | "R"
        self.plant = None
        self.outcome = None
        super().__init__(name)

    def bind(self, plant):
        self.plant = plant
        self.reset()

    def reset(self):
        super().reset()
        self.outcome = None
        self.last_wheel = None                   # 마지막으로 done이 된 단계의 바퀴 (순서 검사)

    @property
    def unit(self):
        return self.plant.units.get(self.side) if self.plant and self.plant.ready else None

    def start(self, wheel, step):
        if wheel[-1] != self.side:
            return self.finish("fail:side")
        if step not in STEPS:
            return self.finish("fail:unknown_step")
        plant, unit = self.plant, self.unit
        if unit is None:
            return self.finish("fail:not_ready")
        if plant.fault:
            return self.finish("fail:fault")
        if unit.busy():
            return self.finish("busy")
        if not mount_step_allowed(plant.mount_last[self.side], self.last_wheel, wheel, step):
            carb.log_warn("[CellGraph] %s %s:%s 거절: 순서 (마지막 done %s:%s)"
                          % (self.name, wheel, step, self.last_wheel, plant.mount_last[self.side]))
            return self.finish("fail:order")
        if step in ("prepare", "wait_tire", "pick") and not plant.pick_ready(self.side):
            return self.finish("fail:not_at_pick")        # 정지점은 캐리지 pick 위치(평벨트: P+)에서만 닿는다
        if step == "stage":
            # 그 바퀴 위치에 있으면 그대로, 집은 자리(P+)에서 뒷바퀴면 캐리지가 그 위치로 가는 동안 같이 움직인다:
            # 세우는 자세는 도착할 베이스 기준(base_goal). 캐리지는 타이어를 들어 올린 뒤 출발(plant.can_move_rail)
            need = "P+" if wheel.startswith("F") else "P0"
            if plant.rail_pos(self.side) == need:
                unit.base_goal = None
            elif plant.pick_ready(self.side) or plant.rail_target(self.side) == need:
                unit.base_goal = plant.base_at(self.side, need)
            else:
                return self.finish("fail:not_at_hub")
        if step in AT_HUB and not plant.hub_ready("mount", wheel, step):
            return self.finish("fail:not_docked")
        station = plant.stations[wheel]
        if unit.station is not station:
            unit.station = station
            unit.result, unit.fail_reason = "incomplete", None
        self.outcome = None
        unit.load(self._program(unit, wheel, step))
        plant.mount_job[self.side] = step
        return None

    def finish(self, result):
        if self.plant is not None and self.plant.ready:
            self.plant.mount_job[self.side] = None
        return super().finish(result)

    def _program(self, u, wheel, step):
        MC = self.plant.MC
        try:
            if step == "prepare":
                yield from u.prepare()
            elif step == "wait_tire":
                yield from u.wait_tire(timeout=60.)
            elif step == "pick":
                yield from u.measure_pick()
                yield from u.pick()
            elif step == "stage":
                u.lifted = False
                yield from u.transfer(stage_only=True)
            elif step == "transfer":
                yield from u.transfer()
            elif step == "align":
                yield from u.align()
            elif step == "insert":
                yield from u.insert()
            elif step == "release":
                yield from u.release_retract()
            elif step == "home":
                yield from u.go_home()
            elif step == "judge":
                yield from u.judge()
                if u.result != "mounted":
                    raise MC.StopSide(f"wheel not on the hub after release ({u.result})", "release")
                u.phase = "idle"
            self.outcome = "done"
        except MC.StopSide as exc:
            u.result = f"stopped: {exc}"
            u.fail_reason = exc.reason
            u.results[wheel] = u.result
            u.event("failed", reason=exc.reason, message=str(exc), step=step)
            carb.log_error("[CellGraph] %s %s:%s 실패: %s" % (self.name, wheel, step, exc))
            self.outcome = "fail:" + (exc.reason or "control")

    def update(self, dt):
        if not self.busy or self.outcome is None:
            return None
        wheel, step = self.job
        if step == "judge" and self.outcome == "done":
            carb.log_warn("[CellGraph] %s %s 장착 판정: %s" % (self.name, wheel, self.unit.result))
        outcome, self.outcome = self.outcome, None
        if outcome == "done":
            self.plant.mount_last[self.side] = step
            self.last_wheel = wheel
        return self.finish(outcome)
