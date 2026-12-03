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
