"""저장소 안 데이터 위치 — 한 곳에서 정한다.

2026-12-03 Isaac 관련 폴더는 isaac/ 안: isaac/scene_build, isaac/data/{mount,fasten}, isaac/assets, isaac/scene. 옮길 때는 여기만 고친다.
"""
import os
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
ISAAC = REPO/"isaac"
CELL_DATA = ISAAC/"scene_build"             # calibration.json, assets/(URDF), 셀 장면 생성 데이터
CELL_ASSETS = CELL_DATA/"assets"
MOUNT_DATA = ISAAC/"data"/"mount"        # teach/, config/, 출력
FASTEN_DIR = ISAAC/"data"/"fasten"       # 체결 USD·자산 (코드는 isaac/cell_runtime/fasten/)
OUTPUT = ISAAC/"output"                  # 실행 출력(사이클 로그·녹화 로그·비전 실패 사진), git 제외

# Isaac Sim 설치 위치: ISAAC_SIM(isaac/run.sh와 같은 이름) → 예전 이름 ISAAC_SIM_ROOT → ~/isaacsim
ISAAC_SIM = Path(os.environ.get("ISAAC_SIM") or os.environ.get("ISAAC_SIM_ROOT") or Path.home()/"isaacsim")
# 장착 로봇 RS080N의 URDF·Lula 설정은 Isaac Sim 5.1 설치에 들어 있다(motion_generation 확장)
RS080N_CONFIG = ISAAC_SIM/"exts/isaacsim.robot_motion.motion_generation/motion_policy_configs/Kawasaki/rs080n"
