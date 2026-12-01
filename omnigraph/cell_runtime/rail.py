"""장착 캐리지 칸 — "/rail/<side>/cmd" "<P+|P0>:move" → "/rail/<side>/state" "<pos>:move:done|fail:<r>|busy".

같은 쪽 레일의 장착 캐리지(P+/P0)와 체결 캐리지(F/R)가 따로 있다. 이 칸은 장착 캐리지만 옮기고,
두 로봇이 쉬고 팔이 차 옆을 벗어나 있으며 체결 캐리지와 간격이 될 때만 움직인다(plant.CellPlant.can_move_rail).
매거진은 R 체결 로봇 옆 레일 바깥에 고정. side left = 차 왼쪽(FL·RL), right = 오른쪽(FR·RR).
"""
import carb

from .robots import RobotSlot

from cn7_common.contract import RAIL_POSITIONS as POSITIONS

WAIT = ("mount_busy", "arm_not_clear", "fasten_not_clear", "spacing")   # 곧 풀리는 조건: 실패 대신 기다렸다 출발


class RailSlot(RobotSlot):
    def __init__(self, name, side):
        self.side = side
        self.plant = None
        super().__init__(name)

    def bind(self, plant):
        self.plant = plant
        self.reset()

    def request(self, text):
        parts = (text or "").strip().split(":")
        if len(parts) != 2 or parts[0] not in POSITIONS or parts[1] != "move":
            return "%s:fail:format" % (text or "").strip()
        if self.busy:
            return "%s:move:busy" % parts[0]
        self.job = (parts[0], "move")
        self.pending = False
        plant = self.plant
        if plant is None or not plant.ready or not plant.rail:
            return self.finish("fail:not_ready")
        if plant.rail_pos(self.side) == parts[0]:
            return self.finish("done")
        if plant.rail_target(self.side) == parts[0]:
            return None                              # 이미 그 위치로 가는 중(시작 위치로 이동 등): 도착하면 done
        ok, why = plant.can_move_rail(self.side)
        if ok and not plant.gap_ok(self.side, mount_to=parts[0]):
            ok, why = False, "spacing"               # 같은 레일의 체결 캐리지가 비켜날 때까지(최소 간격)
        if not ok and why in WAIT:
            self.pending = True                      # 로봇이 비켜나면 바로 출발(update에서 다시 확인)
            return None
        if not ok:
            carb.log_warn("[CellGraph] %s %s 거절: %s" % (self.name, parts[0], why))
            return self.finish("fail:" + why)
        plant.rail_move(self.side, parts[0])
        return None

    def update(self, dt):
        if not self.busy or self.plant is None:
            return None
        if self.plant.fault:
            return self.finish("fail:fault")
        if getattr(self, "pending", False):
            if self.held:
                return None                          # 외부 일시정지: 새 이동은 풀린 뒤에 시작
            ok, why = self.plant.can_move_rail(self.side)
            if ok and not self.plant.gap_ok(self.side, mount_to=self.job[0]):
                ok, why = False, "spacing"
            if ok:
                self.pending = False
                self.plant.rail_move(self.side, self.job[0])
            elif why not in WAIT:
                self.pending = False
                return self.finish("fail:" + why)
            return None
        if self.plant.rail_pos(self.side) == self.job[0]:
            return self.finish("done")
        return None
