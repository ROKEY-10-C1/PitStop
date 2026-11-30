"""저장소 안 데이터 위치 — 한 곳에서 정한다.

데이터(티칭·설정·URDF·보정값·출력)는 아직 원래 폴더에 있다. 옮길 때는 여기만 고친다.
"""
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
CELL_DATA = REPO/"wheel_cell"              # calibration.json, assets/(URDF), 셀 장면 생성 데이터
CELL_ASSETS = CELL_DATA/"assets"
MOUNT_DATA = REPO/"wheel_mount_sim"        # teach/, config/, 출력
FASTEN_DIR = REPO/"wheel_fasten_sim"       # fastening.py(체결 담당 폴더), 체결 USD
