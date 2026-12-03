"""저장소 안 데이터 위치 — 한 곳에서 정한다.

2026-12-02 폴더 정리: 장면 생성 scene_build/, 장착·체결 데이터 data/mount·data/fasten. 옮길 때는 여기만 고친다.
"""
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
CELL_DATA = REPO/"scene_build"             # calibration.json, assets/(URDF), 셀 장면 생성 데이터
CELL_ASSETS = CELL_DATA/"assets"
MOUNT_DATA = REPO/"data"/"mount"        # teach/, config/, 출력
FASTEN_DIR = REPO/"data"/"fasten"       # 체결 USD·자산 (코드는 control/fasten/)
