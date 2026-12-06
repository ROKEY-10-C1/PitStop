"""services/amr/order_book.py — 주문 대기열 규칙(ROS 없이, 2026-12-05 AGV 3대 주문 공정)."""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from order_book import OrderBook, Rejected  # noqa: E402


def test_slots_auto_1_2_3():
    book = OrderBook()
    assert [book.admit(o).slot for o in ("a", "b", "c")] == [1, 2, 3]
    assert [o.agv for o in book.orders] == [1, 2, 3]          # 칸 k = AGV k(충전 칸 k)
    assert all(o.stage == "queued" for o in book.orders)


def test_fourth_rejected():
    book = OrderBook()
    for o in ("a", "b", "c"):
        book.admit(o)
    with pytest.raises(Rejected):
        book.admit("d")


def test_explicit_slot_used_and_duplicate_id_rejected():
    book = OrderBook()
    assert book.admit("a", in_slot=2).slot == 2
    with pytest.raises(Rejected):
        book.admit("b", in_slot=2)
    with pytest.raises(Rejected):
        book.admit("a")
    with pytest.raises(Rejected):
        book.admit("c", in_slot=4)
    assert book.admit("b").slot == 1


def test_next_waits_for_docked():
    book = OrderBook()
    a, b = book.admit("a"), book.admit("b")
    assert book.next_to_start(docked=set(), running=set()) is a
    book.start("a")
    assert a.stage == "bring"
    assert book.next_to_start(docked=set(), running={1}) is None     # 주문 1이 아직 B에 도킹 전
    assert book.next_to_start(docked={1}, running={1}) is b           # 주문 1 B 도킹 → 다음 출발(게이트에서 기다림)
    book.start("b")
    assert book.next_to_start(docked={1}, running={1, 2}) is None     # 주문 2가 아직 도킹 전


def test_late_order_starts_now():
    book = OrderBook()
    book.admit("a")
    book.start("a")
    assert book.next_to_start(docked={1}, running={1}) is None       # 대기 주문 없음
    b = book.admit("b")
    assert book.next_to_start(docked={1}, running={1}) is b          # 앞 주문이 이미 도킹 → 바로


def test_next_after_all_finished():
    book = OrderBook()
    book.admit("a")
    book.start("a")
    book.finish("a")
    b = book.admit("b")
    assert book.next_to_start(docked=set(), running=set()) is b


def test_cancel_only_queued():
    book = OrderBook()
    book.admit("a")
    book.admit("b")
    book.start("a")
    assert not book.cancel("a")                                       # 진행 중은 취소 안 됨
    assert book.cancel("b")
    assert book.get("b").stage == "canceled"
    assert book.admit("c").slot == 2                                  # 취소한 칸은 돌려받는다
    assert not book.cancel("zz")


def test_failure_rejects_queued_keeps_running():
    book = OrderBook()
    for o in ("a", "b", "c"):
        book.admit(o)
    book.start("a")
    book.set_stage("a", "in_cell")
    book.start("b")
    rejected = book.fail("b", "estop")
    assert [o.order_id for o in rejected] == ["c"]
    assert book.get("b").stage == "failed" and book.get("c").stage == "rejected"
    assert book.get("a").stage == "in_cell"                           # 진행 중인 다른 주문은 그대로
    assert book.next_to_start(docked={1, 2}, running={1}) is None
    with pytest.raises(Rejected):                                     # 실패 뒤 새 주문도 거절(셀 재시작 필요)
        book.admit("d")


def test_state_json():
    book = OrderBook()
    book.admit("a")
    book.start("a")
    book.admit("b")
    s = book.state()
    assert s["orders"][0] == {"order_id": "a", "slot": 1, "agv": 1, "stage": "bring", "message": ""}
    assert s["orders"][1]["stage"] == "queued"
    assert s["blocked"] is None and s["free_slots"] == [3]
    assert not s["all_done"]
    book.finish("a")
    book.cancel("b")
    assert book.state()["all_done"]
