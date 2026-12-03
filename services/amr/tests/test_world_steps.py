"""월드 좌표 구간 — 게이트·B 정차만 마커, 나머지는 world (2026-12-03)."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[3]))
from common.cell.plan import make_plan  # noqa: E402


def test_only_gate_and_b_use_markers():
    from isaac.tests.test_pure import ROUTE
    plan = make_plan(ROUTE)
    non_world = [s["name"] for s in plan if not s["world"]]
    assert non_world == ["게이트", "B 정차"]
    assert not any(s.get("fine") for s in plan)
