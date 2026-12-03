"""셀 주문 대기열 규칙(ROS 없이 시험 가능) — services/amr/cell_dispatcher.py가 쓴다 (2026-12-02).

주문 한 건 = 입고 칸 차 한 대. 받은 순서대로 시작하고, 앞 주문의 AMR이 B에서 나가 B가 비면 다음 주문이 시작된다
(동시 진행). 입고 칸은 1→2→3(통로 쪽부터), 출고 칸은 기본으로 입고와 같은 번호, 충전 칸·AMR 번호는 시작 순서(1, 2, 3).
끝난 AMR은 그 충전 칸에 남는다.

- B는 한 번에 한 주문만 쓴다(claim_b/release_b). 끝나면(성공·실패 모두) B를 놓는다.
- 취소: 대기 중이면 바로 없애고 칸을 돌려준다. 진행 중이면 AMR 작업을 멈추고 canceled로 끝낸다.
- 진행 중 실패·취소: 차·AMR이 중간 자리에 있을 수 있어 새 시작을 막는다(blocked). 이미 진행 중인 주문은 계속하고,
  막힌 동안 새 주문과 대기 중 주문은 rejected. 막힘은 셀을 다시 시작해야 풀린다(복구 명령은 다음 단계).
"""
from __future__ import annotations

SLOTS = (1, 2, 3)


class OrderBook:
    def __init__(self, slots=SLOTS):
        self.slots = tuple(slots)
        self.taken = set()          # 쓰였거나 예약된 입고 칸
        self.out_taken = set()      # 쓰였거나 예약된 출고 칸
        self.charge_next = 1        # 다음 주문 AMR이 설 충전 칸
        self.b_owner = None         # B를 쓰고 있는 주문(한 번에 한 대)
        self.blocked = None         # 막힌 이유(진행 중 실패·취소)
        self.history = []           # (order_id, code, message)
        self.line = []              # 받았지만 아직 시작 안 한 주문(받은 순서)
        self.started = []           # 시작한 주문(B 출차 여부 b_left 추적)

    def admit(self, order_id, in_slot=0, out_slot=0):
        """주문 받기. 반환 (entry 또는 None, 거절 이유)."""
        if self.blocked:
            return None, "앞 주문이 멈춰 대기열이 막힘: %s" % self.blocked
        order_id = (order_id or "").strip()
        if not order_id:
            return None, "주문 번호(order_id)가 비어 있음"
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
        entry = {"order_id": order_id, "in_slot": in_slot, "out_slot": out_slot, "charge_slot": 0}
        self.line.append(entry)
        return entry, ""

    def start(self, entry):
        """처리 시작: 충전 칸 번호를 정한다. 막혔으면 None(이유 문자열)."""
        if self.blocked:
            return "앞 주문이 멈춰 대기열이 막힘: %s" % self.blocked
        entry["amr_k"] = entry["charge_slot"] = self.charge_next
        self.charge_next += 1
        entry["b_left"] = False
        if entry in self.line:
            self.line.remove(entry)
        self.started.append(entry)
        return None

    def can_start(self, entry):
        """시작해도 되는가: 막히지 않았고, 대기 맨 앞이며, 앞서 시작한 주문이 모두 B에서 나갔다."""
        if self.blocked or not self.line or self.line[0] is not entry:
            return False
        return all(e.get("b_left") for e in self.started)

    def left_b(self, entry):
        """AMR이 B에서 나갔다: B를 놓고 다음 주문이 시작될 수 있게 한다."""
        self.release_b(entry)
        entry["b_left"] = True

    def claim_b(self, entry):
        """B 점유를 시도한다. 비어 있거나 이미 내 것이면 True."""
        if self.b_owner is None or self.b_owner is entry:
            self.b_owner = entry
            return True
        return False

    def release_b(self, entry):
        """B를 놓는다. 주인이 아니면 무시."""
        if self.b_owner is entry:
            self.b_owner = None

    def drop_queued(self, entry, code, message):
        """시작 전에 없앤 주문(취소·막힘으로 거절): 칸을 돌려준다."""
        self.taken.discard(entry["in_slot"])
        self.out_taken.discard(entry["out_slot"])
        if entry in self.line:
            self.line.remove(entry)
        self.history.append((entry["order_id"], code, message))

    def finish(self, entry, code, message=""):
        """처리 끝. B를 풀고, done이 아니면 새 시작을 막는다(진행 중 주문은 계속)."""
        self.history.append((entry["order_id"], code, message))
        self.release_b(entry)
        if code == "done":
            entry["b_left"] = True
        if code != "done":
            self.blocked = "%s %s%s" % (entry["order_id"], code, (": " + message) if message else "")

    def state(self, actives=(), queued=()):
        """actives: 진행 중 주문 목록(시작 순서). active는 예전 읽는 쪽(관제 서버)이 dict 하나로 읽어 맨 앞 주문을 낸다."""
        actives = list(actives)
        return {"blocked": self.blocked, "active": actives[0] if actives else None, "actives": actives,
                "queued": list(queued),
                "history": [{"order_id": o, "code": c, "message": m} for o, c, m in self.history[-10:]],
                "free_in_slots": [s for s in self.slots if s not in self.taken],
                "charge_next": self.charge_next,
                "b_owner": self.b_owner["order_id"] if self.b_owner else None}
