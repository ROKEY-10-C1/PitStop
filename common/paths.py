"""저장소 안 데이터 위치 — 한 곳에서 정한다.

2026-12-03 Isaac 관련 폴더는 isaac/ 안: isaac/scene_build, isaac/data/{mount,fasten}, isaac/assets, isaac/scene. 옮길 때는 여기만 고친다.
"""
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
ISAAC = REPO/"isaac"
CELL_DATA = ISAAC/"scene_build"             # calibration.json, assets/(URDF), 셀 장면 생성 데이터
CELL_ASSETS = CELL_DATA/"assets"
MOUNT_DATA = ISAAC/"data"/"mount"        # teach/, config/, 출력
FASTEN_DIR = ISAAC/"data"/"fasten"       # 체결 USD·자산 (코드는 isaac/cell_runtime/fasten/)
