import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from order_book import OrderBook  # noqa: E402


def test_slots_in_order_and_same_out_slot():
    b = OrderBook()
    e1, _ = b.admit("CN7-001")
    e2, _ = b.admit("CN7-002")
    assert (e1["in_slot"], e1["out_slot"]) == (1, 1) and (e2["in_slot"], e2["out_slot"]) == (2, 2)
    assert b.start(e1) is None and e1["charge_slot"] == 1
    b.finish(e1, "done")
    assert b.start(e2) is None and e2["charge_slot"] == 2


def test_rejects_duplicates_bad_and_full():
    b = OrderBook()
    assert b.admit("")[0] is None
    b.admit("A")
    assert b.admit("B", in_slot=4)[0] is None
    assert b.admit("B", in_slot=1)[0] is None             # 칸 1은 A가 예약
    b.admit("B")
    b.admit("A")                                          # 같은 번호도 받는다(칸만 남아 있으면)
    entry, why = b.admit("D")
    assert entry is None and "남은 입고 칸" in why


def test_cancel_queued_returns_slot():
    b = OrderBook()
    e1, _ = b.admit("A")
    b.drop_queued(e1, "canceled", "대기 중 취소")
    e2, _ = b.admit("B")
    assert e2["in_slot"] == 1 and b.blocked is None


def test_failure_blocks_queue():
    b = OrderBook()
    e1, _ = b.admit("A")
    e2, _ = b.admit("B")
    b.start(e1)
    b.finish(e1, "failed", "dock_failed")
    assert "A failed" in b.blocked
    assert b.start(e2) is not None                         # 대기 중 주문은 시작하지 않는다
    assert b.admit("C")[0] is None
    assert b.state()["history"][-1]["code"] == "failed"


def test_start_assigns_amr_and_charge_slot_by_start_order():
    b = OrderBook()
    e1, _ = b.admit("A")
    e2, _ = b.admit("B")
    assert b.start(e1) is None and b.start(e2) is None     # A가 끝나기 전에 B도 시작(동시 진행)
    assert (e1["amr_k"], e1["charge_slot"]) == (1, 1) and (e2["amr_k"], e2["charge_slot"]) == (2, 2)


def test_b_is_exclusive_until_released():
    b = OrderBook()
    e1, _ = b.admit("A")
    e2, _ = b.admit("B")
    b.start(e1)
    b.start(e2)
    assert b.claim_b(e1) is True
    assert b.claim_b(e2) is False                          # B에 A가 있는 동안 B 주문은 못 들어감
    b.release_b(e2)                                        # 주인이 아니면 무시
    assert b.claim_b(e2) is False
    b.release_b(e1)
    assert b.claim_b(e2) is True


def test_finish_frees_b_when_order_ends_at_b():
    b = OrderBook()
    e1, _ = b.admit("A")
    e2, _ = b.admit("B")
    b.start(e1)
    b.start(e2)
    b.claim_b(e1)
    b.finish(e1, "failed", "dock_failed")                  # B에서 실패해도 B 점유는 풀린다
    assert b.b_owner is None


def test_failure_does_not_stop_running_orders_but_blocks_new_starts():
    b = OrderBook()
    e1, _ = b.admit("A")
    e2, _ = b.admit("B")
    e3, _ = b.admit("C")
    b.start(e1)
    b.start(e2)
    b.finish(e1, "failed", "x")
    assert b.start(e3) is not None                         # 새 시작은 막힘
    b.finish(e2, "done")                                   # 이미 진행 중이던 B는 정상 종료 가능
    assert b.history[-1][1] == "done"
    assert b.state()["b_owner"] is None


def test_next_starts_only_after_previous_leaves_b():
    b = OrderBook()
    e1, _ = b.admit("A")
    e2, _ = b.admit("B")
    assert b.can_start(e1) is True and b.can_start(e2) is False   # 맨 앞 주문만
    b.start(e1)
    b.claim_b(e1)
    assert b.can_start(e2) is False                               # A가 B에 있는 동안은 대기
    b.left_b(e1)
    assert b.b_owner is None and b.can_start(e2) is True


def test_failure_before_leaving_b_blocks_next_start():
    b = OrderBook()
    e1, _ = b.admit("A")
    e2, _ = b.admit("B")
    b.start(e1)
    b.finish(e1, "failed", "x")
    assert b.can_start(e2) is False


def test_dropped_queued_order_lets_next_become_head():
    b = OrderBook()
    e1, _ = b.admit("A")
    e2, _ = b.admit("B")
    b.drop_queued(e1, "canceled", "x")
    assert b.can_start(e2) is True


def test_state_keeps_active_as_single_dict_for_old_readers():
    b = OrderBook()
    a1, a2 = {"order_id": "A", "amr_k": 1}, {"order_id": "B", "amr_k": 2}
    st = b.state(actives=[a1, a2], queued=["C"])
    assert st["active"] == a1 and st["actives"] == [a1, a2] and st["queued"] == ["C"]   # 관제 서버는 active를 dict로 읽는다
    assert b.state()["active"] is None and b.state()["actives"] == []
