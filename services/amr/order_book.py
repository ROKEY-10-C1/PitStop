"""셀 주문 대기열 규칙(ROS 없이 시험 가능) — services/amr/cell_dispatcher.py가 쓴다(2026-12-05 AGV 3대 주문 공정).

주문 한 건 = 입고 칸 차 한 대. 입고 칸은 비어 있는 가장 작은 번호(1→2→3), 출고 칸은 같은 번호. 칸 k의 주문은
AGV k가 맡는다(충전 칸 k에서 출발점으로 순간이동해 출발하고 끝나면 충전 칸 k로 돌아온다).

- 출발: 진행 중인 주문이 없으면 맨 앞 대기 주문, 있으면 마지막으로 출발한 주문의 AGV가 B에 도킹한 뒤에 다음(그 AGV는
  게이트에서 /cell/gate_clear를 기다린다). 한 번에 게이트 앞에 한 대만.
- 취소: 대기 중일 때만(칸을 돌려준다). 진행 중인 주문은 차가 중간에 있어 취소하지 않는다.
- 실패: 그 주문 failed, 대기 중 주문은 모두 rejected, 진행 중인 다른 주문은 그대로 끝까지 간다. 이후 새 주문도 거절
  (셀을 다시 시작해야 풀린다).
"""
from __future__ import annotations

from dataclasses import dataclass

SLOTS = (1, 2, 3)
RUNNING = ("bring", "at_gate", "in_cell", "discharge")
CLOSED = ("done", "failed", "rejected", "canceled")
STAGES = ("queued", *RUNNING, *CLOSED)


class Rejected(Exception):
    """주문을 받을 수 없다(이유는 메시지)."""


@dataclass
class Order:
    order_id: str
    slot: int
    stage: str = "queued"
    message: str = ""

    @property
    def agv(self):
        return self.slot

    def as_dict(self):
        return {"order_id": self.order_id, "slot": self.slot, "agv": self.agv, "stage": self.stage,
                "message": self.message}


class OrderBook:
    def __init__(self, max_orders=3, slots=SLOTS):
        self.max_orders = max_orders
        self.slots = tuple(slots)
        self.orders = []            # 받은 순서
        self.started = []           # 출발한 순서(order_id)
        self.blocked = None         # 실패로 막힌 이유

    # ---- 조회 ----
    def get(self, order_id):
        return next((o for o in self.orders if o.order_id == order_id), None)

    def _holding(self):
        """칸을 쥐고 있는 주문(대기·진행·끝남). 취소·거절은 칸을 돌려준다."""
        return [o for o in self.orders if o.stage not in ("canceled", "rejected")]

    def free_slots(self):
        used = {o.slot for o in self._holding()}
        return [s for s in self.slots if s not in used]

    # ---- 받기 ----
    def admit(self, order_id, in_slot=0):
        order_id = (order_id or "").strip()
        if self.blocked:
            raise Rejected("앞 주문이 실패해 대기열이 막힘: %s" % self.blocked)
        if not order_id:
            raise Rejected("주문 번호(order_id)가 비어 있음")
        if self.get(order_id):
            raise Rejected("주문 번호 %s는 이미 받음" % order_id)
        if len(self._holding()) >= self.max_orders:
            raise Rejected("주문은 한 번에 %d건까지" % self.max_orders)
        free = self.free_slots()
        if in_slot:
            if in_slot not in self.slots:
                raise Rejected("입고 칸은 %s 중 하나(받은 값 %d)" % (list(self.slots), in_slot))
            if in_slot not in free:
                raise Rejected("입고 칸 %d은 이미 쓰였거나 예약됨" % in_slot)
        elif not free:
            raise Rejected("남은 입고 칸 없음(%s 모두 사용)" % list(self.slots))
        order = Order(order_id, in_slot or free[0])
        self.orders.append(order)
        return order

    # ---- 출발 ----
    def next_to_start(self, docked, running):
        """지금 출발시킬 대기 주문(없으면 None). docked: B에 도킹한 적 있는 AGV 번호(이번 주문에서), running: 작업 중인
        AGV 번호."""
        if self.blocked:
            return None
        queued = [o for o in self.orders if o.stage == "queued" and o.agv not in running]
        if not queued:
            return None
        live = [self.get(i) for i in self.started if self.get(i).stage in RUNNING]
        if live and live[-1].agv not in docked:
            return None                     # 마지막으로 출발한 주문이 아직 B 전: 게이트 앞에는 한 대만
        return queued[0]

    def start(self, order_id):
        order = self.get(order_id)
        order.stage = "bring"
        self.started.append(order_id)
        return order

    def set_stage(self, order_id, stage):
        if stage not in STAGES:
            raise ValueError(stage)
        order = self.get(order_id)
        if order and order.stage not in CLOSED:
            order.stage = stage
        return order

    # ---- 끝 ----
    def cancel(self, order_id):
        order = self.get(order_id)
        if order is None or order.stage != "queued":
            return False
        order.stage = "canceled"
        return True

    def finish(self, order_id):
        self.get(order_id).stage = "done"

    def fail(self, order_id, message):
        order = self.get(order_id)
        order.stage, order.message = "failed", message
        self.blocked = "%s: %s" % (order_id, message)
        rejected = [o for o in self.orders if o.stage == "queued"]
        for o in rejected:
            o.stage, o.message = "rejected", "앞 주문 %s 실패" % order_id
        return rejected

    def state(self):
        """/cell/order_state JSON."""
        return {"orders": [o.as_dict() for o in self.orders], "blocked": self.blocked,
                "free_slots": self.free_slots(),
                "all_done": bool(self.orders) and all(o.stage in CLOSED for o in self.orders)}
