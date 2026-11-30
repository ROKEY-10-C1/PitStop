"""레일 캐리지 칸 — "/rail/<side>/cmd" "<P+|P0|P->:move" → "/rail/<side>/state" "<pos>:move:done|fail:<r>|busy".

캐리지 하나에 그 쪽 장착 로봇·체결 로봇·매거진이 함께 실려 있다. 두 로봇이 쉬고 팔이 차 옆을 벗어나 있을 때만 움직인다
(plant.CellPlant.can_move_rail). side left = 차 왼쪽(FL·RL), right = 오른쪽(FR·RR).
"""
import carb

from .robots import RobotSlot

from cn7_common.contract import RAIL_POSITIONS as POSITIONS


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
        plant = self.plant
        if plant is None or not plant.ready or not plant.rail:
            return self.finish("fail:not_ready")
        if plant.rail_pos(self.side) == parts[0]:
            return self.finish("done")
        ok, why = plant.can_move_rail(self.side)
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
        if self.plant.rail_pos(self.side) == self.job[0]:
            return self.finish("done")
        return None
