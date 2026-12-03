"""셀 주문 대기열 규칙(ROS 없이 시험 가능) — services/amr/cell_dispatcher.py가 쓴다 (2026-12-02).

주문 한 건 = 입고 칸 차 한 대. 받은 순서대로 한 건씩 처리한다. 입고 칸은 1→2→3(통로 쪽부터), 출고 칸은 기본으로
입고와 같은 번호, 충전 칸은 주문 처리 순서(1, 2, 3). 끝난 AMR은 그 충전 칸에 남는다.

- 취소: 대기 중이면 바로 없애고 칸을 돌려준다. 진행 중이면 AMR 작업을 멈추고 canceled로 끝낸다.
- 진행 중 실패·취소: 차·AMR이 중간 자리에 있을 수 있어 대기열을 막는다(blocked). 막힌 동안 새 주문과 대기 중 주문은
  rejected. 막힘은 셀을 다시 시작해야 풀린다(복구 명령은 다음 단계).
"""
from __future__ import annotations

SLOTS = (1, 2, 3)


class OrderBook:
    def __init__(self, slots=SLOTS):
        self.slots = tuple(slots)
        self.taken = set()          # 쓰였거나 예약된 입고 칸
        self.out_taken = set()      # 쓰였거나 예약된 출고 칸
        self.ids = set()            # 받은 주문 번호(끝난 것 포함)
        self.charge_next = 1        # 다음 주문 AMR이 설 충전 칸
        self.blocked = None         # 막힌 이유(진행 중 실패·취소)
        self.history = []           # (order_id, code, message)

    def admit(self, order_id, in_slot=0, out_slot=0):
        """주문 받기. 반환 (entry 또는 None, 거절 이유)."""
        if self.blocked:
            return None, "앞 주문이 멈춰 대기열이 막힘: %s" % self.blocked
        order_id = (order_id or "").strip()
        if not order_id:
            return None, "주문 번호(order_id)가 비어 있음"
        if order_id in self.ids:
            return None, "이미 받은 주문 번호: %s" % order_id
        if in_slot:
            if in_slot not in self.slots:
                return None, "입고 칸은 %s 중 하나(받은 값 %d)" % (list(self.slots), in_slot)
            if in_slot in self.taken:
                return None, "입고 칸 %d은 이미 쓰였거나 예약됨" % in_slot
        else:
            free = [s for s in self.slots if s not in self.taken]
            if not free:
                return None, "남은 입고 칸 없음(%s 모두 사용)" % list(self.slots)
            in_slot = free[0]
        out_slot = out_slot or in_slot
        if out_slot not in self.slots:
            return None, "출고 칸은 %s 중 하나(받은 값 %d)" % (list(self.slots), out_slot)
        if out_slot in self.out_taken:
            return None, "출고 칸 %d은 이미 쓰였거나 예약됨" % out_slot
        self.taken.add(in_slot)
        self.out_taken.add(out_slot)
        self.ids.add(order_id)
        return {"order_id": order_id, "in_slot": in_slot, "out_slot": out_slot, "charge_slot": 0}, ""

    def start(self, entry):
        """처리 시작: 충전 칸 번호를 정한다. 막혔으면 None(이유 문자열)."""
        if self.blocked:
            return "앞 주문이 멈춰 대기열이 막힘: %s" % self.blocked
        entry["charge_slot"] = self.charge_next
        return None

    def drop_queued(self, entry, code, message):
        """시작 전에 없앤 주문(취소·막힘으로 거절): 칸을 돌려준다."""
        self.taken.discard(entry["in_slot"])
        self.out_taken.discard(entry["out_slot"])
        self.history.append((entry["order_id"], code, message))

    def finish(self, entry, code, message=""):
        """처리 끝. done이면 다음 충전 칸으로, 아니면 대기열을 막는다."""
        self.history.append((entry["order_id"], code, message))
        if code == "done":
            self.charge_next += 1
        else:
            self.blocked = "%s %s%s" % (entry["order_id"], code, (": " + message) if message else "")

    def state(self, active=None, queued=()):
        return {"blocked": self.blocked, "active": active, "queued": list(queued),
                "history": [{"order_id": o, "code": c, "message": m} for o, c, m in self.history[-10:]],
                "free_in_slots": [s for s in self.slots if s not in self.taken],
                "charge_next": self.charge_next}
