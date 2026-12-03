"""Isaac 없이 도는 공정 불변식: 캐리지 위치·간격·AMR 정차점과 AGENTS.md 수치의 일치.

실행: tools/check.sh  (또는 python3 -m pytest cn7_common/tests/test_process_invariants.py -q)
pxr·omni 없이 cn7_common.cell.process만 읽는다. 공정 값이 바뀌면 AGENTS.md·docs/PROCESS_SCENARIO.md도 함께 고친다.
"""
import os
import re
import sys

import pytest

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, REPO)

from cn7_common.cell import process as P  # noqa: E402
from cn7_common.cell.fitment import WHEELBASE  # noqa: E402

# AGENTS.md: "장착 캐리지(P+ 베이스 2.39 / P0 −0.33)와 체결 캐리지(F 4.99 / R 2.27)"
AGENTS_CARRIAGES = {"P+": 2.39, "P0": -0.33, "F": 4.99, "R": 2.27}
TOL = 0.006   # 문서는 소수 둘째 자리까지


def _carriages():
    return {**P.MOUNT_CARRIAGE_X, **P.FASTEN_CARRIAGE_X}


@pytest.mark.parametrize("name", sorted(AGENTS_CARRIAGES))
def test_carriage_positions_match_agents_md(name):
    assert _carriages()[name] == pytest.approx(AGENTS_CARRIAGES[name], abs=TOL), (
        f"{name} 캐리지가 AGENTS.md와 다름: 코드 {_carriages()[name]:.3f} / 문서 {AGENTS_CARRIAGES[name]}")


def test_agents_md_still_states_those_numbers():
    text = open(os.path.join(REPO, "AGENTS.md"), encoding="utf-8").read()
    m = re.search(r"P\+ 베이스 ([\d.]+) / P0 [−-]([\d.]+)\).*?F ([\d.]+) / R ([\d.]+)", text)
    assert m, "AGENTS.md의 캐리지 수치 문장 형식이 바뀜: 이 시험의 정규식도 고칠 것"
    doc = {"P+": float(m[1]), "P0": -float(m[2]), "F": float(m[3]), "R": float(m[4])}
    assert doc == AGENTS_CARRIAGES


def test_front_carriage_is_one_wheelbase_from_rear():
    assert P.MOUNT_CARRIAGE_X["P+"]-P.MOUNT_CARRIAGE_X["P0"] == pytest.approx(WHEELBASE)
    assert P.FASTEN_CARRIAGE_X["F"]-P.FASTEN_CARRIAGE_X["R"] == pytest.approx(WHEELBASE)


def test_mount_is_always_on_minus_x_side_and_bases_2p5_apart():
    for m, f in (("P+", "F"), ("P0", "R"), ("P+", "R")):
        gap = P.FASTEN_CARRIAGE_X[f]-P.MOUNT_CARRIAGE_X[m]
        assert gap >= 2.5, f"{m}-{f} 베이스 간격 {gap:.2f} m < 2.5 m"
    # 같은 레일의 장착·체결 캐리지가 서로 추월하지 않는다(장착이 항상 -x)
    assert max(P.MOUNT_CARRIAGE_X.values()) < min(P.FASTEN_CARRIAGE_X.values())


def test_hubs_symmetric_about_dock():
    assert P.CELL_DOCK_X-P.MOUNT_HUB_X == pytest.approx(P.AXLE)
    assert P.FASTEN_HUB_X-P.CELL_DOCK_X == pytest.approx(P.AXLE)


def test_amr_stops_are_ordered_forward():
    assert P.AMR_GATE_X < P.CELL_DOCK_X < P.EXIT_X < P.RETURN_X


def test_magazine_outside_rail_beside_fasten_robot():
    assert P.MAGAZINE_X > P.FASTEN_BASE_X                   # R 체결 로봇 옆
    assert P.MAGAZINE_OUT_Y > P.RAIL_Y                      # 레일 바깥에 고정


def test_process_times_positive_and_ordered():
    assert 0 < P.AMR_DOCKED < P.AMR_LIFTED
    assert P.RAIL_TRAVEL >= 1.0
    assert P.NUT_CYCLE == pytest.approx(P.NUT_ENGAGE+P.NUT_DRIVE+P.NUT_FINAL+.70)


def test_process_constants_are_not_read_from_environment():
    """AGENTS.md: 공정 값은 코드에 고정하고 환경변수로 바꾸지 않는다."""
    src = open(os.path.join(REPO, "cn7_common", "cell", "process.py"), encoding="utf-8").read()
    assert "os.environ" not in src and "getenv" not in src
