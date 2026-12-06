"""Isaac 없이 도는 control 순수 시험: 계약, 경로, 설정 병합, 셀 치수.

Isaac PC에서: python3 -m pytest common/tests -q  (로컬 PC에서는 돌리지 않는다)
pxr·omni를 import하는 모듈(cell, corner, mount_control …)은 여기서 읽지 않는다.
"""
import importlib
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from common import contract as C  # noqa: E402
from common import paths  # noqa: E402


def test_paths_exist():
    for path in (paths.REPO, paths.CELL_DATA, paths.CELL_ASSETS, paths.MOUNT_DATA, paths.FASTEN_DIR):
        assert path.is_dir(), path
    assert (paths.REPO/"isaac"/"cell_runtime"/"fasten"/"fastening.py").is_file()


def test_mount_step_order():
    ok = C.mount_step_allowed
    # 한 바퀴 정상 순서
    last = None
    for step in C.MOUNT_STEPS:
        assert ok(last, "FL" if last else None, "FL", step), step
        last = step
    # 다음 바퀴는 judge 뒤 prepare부터
    assert ok("judge", "FL", "RL", "prepare")
    assert not ok("judge", "FL", "RL", "pick")
    # 건너뛰기·되돌아가기·다른 바퀴 섞기는 거절 (2026-11-29: insert 없이 release가 와서 설비가 멈춤)
    assert not ok("align", "FL", "FL", "release")
    assert not ok("insert", "FL", "FL", "insert") and not ok("release", "FL", "FL", "insert")
    assert not ok("pick", "FL", "FR", "transfer")
    assert not ok("pick", "FL", "FL", "prepare")          # 타이어를 든 채 처음으로 돌아가지 않는다
    assert not ok(None, None, "FL", "dance")


def test_cell_config_merge(tmp_path, monkeypatch):
    path = tmp_path/"cfg.json"
    path.write_text(json.dumps({"physics": {"hz": 480}, "hub": {"stud_at_top": False}}))
    monkeypatch.setenv("CELL_CONFIG", str(path))
    from common.cell import cell_config
    config = cell_config.load()
    assert config["physics"]["hz"] == 480
    assert config["physics"]["position_iterations"] == cell_config.DEFAULTS["physics"]["position_iterations"]
    assert config["hub"]["stud_at_top"] is False and "bearing_drag_nm" in config["hub"]
    assert cell_config.DEFAULTS["physics"]["hz"] == 240           # 덮어써도 기본값은 그대로


def test_fitment_clearances():
    from common.cell import fitment as F
    assert len(F.BOLT_CENTERS) == 5
    for x, y in F.BOLT_CENTERS:
        assert abs((x*x + y*y)**.5 - F.PCD/2) < 1e-9
    assert F.LUG_HOLE > F.STUD_DIAMETER and F.BORE > F.PILOT
    gates = F.fit(_r16())
    assert gates["pilot_m"] > 0 and gates["stud_m"] > 0          # 정렬이 맞으면 끼울 수 있다
    assert F.fit(_r16(), offset_mm=1.)["pilot_m"] < 0             # 1 mm 어긋나면 파일럿에 걸린다


def _r16():
    from common.cell import process
    return process.CN7_R16


def test_cell_stops():
    monkey = os.environ.pop("CELL_LAYOUT_CONFIG", None)
    try:
        from common.cell import fitment, process
        importlib.reload(process)
        assert process.CELL_STOPS == (process.CELL_DOCK_X, process.EXIT_X)   # B에 한 번 도킹 → 전방 출차
        assert abs(process.FASTEN_HUB_X - process.MOUNT_HUB_X - fitment.WHEELBASE) < 1e-9
        assert process.MOUNT_CARRIAGE_X["P+"] - process.FASTEN_CARRIAGE_X["R"] < 2.5 < (
            process.FASTEN_CARRIAGE_X["R"] - process.MOUNT_CARRIAGE_X["P0"])   # P+와 R은 같이 못 있음
        assert list(process.BUFFER_SLOT_X) == sorted(process.BUFFER_SLOT_X) and len(process.BUFFER_SLOT_X) == 3
        assert set(process.STATIONS) == set(C.WHEELS)
        assert len(process.CHARGE_BAY_YS) == 3                     # AMR 3대 자리
    finally:
        if monkey is not None:
            os.environ["CELL_LAYOUT_CONFIG"] = monkey


def test_charging_of_one_car_does_not_finish():
    from common.cell.process import cars_finished
    assert cars_finished(1, 2) is False
    assert cars_finished(2, 2) is True
    assert cars_finished(1, 1) is True


def test_sequencer_cycle_event():
    """시퀀서(2026-12-05 AGV 여러 대): 다음 차 사이클은 /cell/gate_clear가 다시 열릴 때(앞 차가 출차 지점을 지나고 설비를
    되돌린 뒤). undocked는 B 허가 직후(후륜 장착 중)에 와서 기준이 될 수 없다(spike15). 끝은 charging 수로만."""
    from common.cell.process import sequencer_event
    assert sequencer_event("gate_open", charged=0, cars=2, started=True) == "reset"
    assert sequencer_event("gate_open", charged=0, cars=2, started=False) is None   # Play 직후 처음 열림
    assert sequencer_event("undocked", charged=0, cars=2, started=True) is None
    assert sequencer_event("charging", charged=1, cars=2, started=True) is None     # 차 2 진행 중에 지우지 않는다
    assert sequencer_event("charging", charged=2, cars=2, started=True) == "finish"
    assert sequencer_event("charging", charged=1, cars=1, started=True) == "finish"
