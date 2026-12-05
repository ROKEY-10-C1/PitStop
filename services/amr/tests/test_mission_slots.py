"""mission.py goal 칸 번호 판정(cell_route.goal_slot) — rclpy 없이."""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from cell_route import goal_slot  # noqa: E402


def test_bring_slot_2_ok():
    assert goal_slot("bring", 2, 0, saved=0, slots=3) == 2


def test_bring_slot_0_is_1():
    assert goal_slot("bring", 0, 0, saved=0, slots=3) == 1


def test_bring_slot_4_rejected():
    with pytest.raises(ValueError):
        goal_slot("bring", 4, 0, saved=0, slots=3)


def test_out_slot_must_match():
    with pytest.raises(ValueError):
        goal_slot("bring", 2, 3, saved=0, slots=3)
    assert goal_slot("bring", 2, 2, saved=0, slots=3) == 2


def test_discharge_uses_saved_slot():
    assert goal_slot("discharge", 0, 0, saved=2, slots=3) == 2
    assert goal_slot("discharge", 0, 2, saved=2, slots=3) == 2
    with pytest.raises(ValueError):
        goal_slot("discharge", 0, 1, saved=2, slots=3)
