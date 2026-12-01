"""장착 제어 공용 부분: 설정 상수(MOUNT_* 환경 변수), Profile, StopSide, Omniverse 늦은 import.

cn7_common/mount/mount_control.py에서 나눔(2026-11-30). 나눈 모듈(env, side, side_*, replay)은 이 모듈의 상수를
`from .control_base import *`로 받고, `register(globals())`로 자기를 등록한다. SimulationApp을 만든 뒤
_late_imports()가 Gf·UsdGeom·physics·process·L·P·S 같은 이름을 등록된 모든 모듈에 넣는다(예전 한 파일과 같은 이름).
"""
import json
import os
import sys
import time
from math import atan2, cos, degrees, sin, tau
from pathlib import Path

import numpy as np

from ..paths import FASTEN_DIR, MOUNT_DATA as HERE   # 데이터(티칭·설정·자산·출력)는 원래 폴더 (cn7_common/paths.py)

VMAX = np.array([3.1416, 3.1416, 2.7925, 3.2289, 2.8798, 4.8869])   # URDF joint speed limits (rad/s)
LO = np.array([-3.14, -1.83, -2.70, -6.28, -2.53, -6.28])
HI = np.array([3.14, 2.44, 2.35, 6.28, 2.53, 6.28])
F_STOP = 400.                          # N: stop pushing (robot force monitoring, as run.py)
# vision 측정 잡음 1σ (as run.py). 반복 벤치(wheel_mount_sim/bench)가 허용 경계를 찾으려고 키운다. 기본값은 그대로
CENTER_NOISE = (float(os.environ["MOUNT_CENTER_NOISE_MM"])/1000 if "MOUNT_CENTER_NOISE_MM" in os.environ
                else .00005)           # 기본값은 예전 상수와 비트 단위로 같게
NOISE_DEG = float(os.environ.get("MOUNT_NOISE_DEG", ".03"))
R_TUCK = 1.00                          # m, wheel centre from the J1 axis while swinging (phase-1 value)
SEAT_CONTACT = .5                      # on the seat: axial force above this share of the set point ...
SEAT_NEAR = .001                        # ... and within 1 mm of the travel known from vision
SEAT_GAIN = .1                          # admittance gain there (force hold)
SEAT_BAND = .05                         # no motion within +-5 % of the set point
SWING_SPEED = float(os.environ.get("MOUNT_SWING_SPEED", ".70"))   # J1-only swing, wheel flat and tucked
EMPTY_SPEED = .80                      # joint moves with the gripper empty
GUI_EVERY = 16                         # GUI redraw every 16 physics steps
FRAME_EVERY = 16                       # 15 video frames per simulated second
REC_EVERY = 8                          # replay.npz at 30 Hz
PILOT_ZONE = (.006, .014)              # m to the seat: the bore chamfer runs onto the pilot tip (jams at 9 mm)
PILOT_SLOW = float(os.environ.get("MOUNT_PILOT_SLOW", "1"))   # speed factor there (1 = phase 1)
PILOT_LAT_RATE = float(os.environ.get("MOUNT_PILOT_LAT_RATE", ".0005"))  # m/s lateral admittance rate there
PILOT_DEADBAND = float(os.environ.get("MOUNT_PILOT_DEADBAND", "10"))     # N lateral deadband there (10 elsewhere)
GRIP_HOLD = 1.2                        # s on the tread before lifting (first cycle had 1.25 s)
GRIP_MIN_N = 200.                      # N on the jaw drive before lifting (good grips 430-1760 N)
GRIP_TIMEOUT = 3.                      # s for the jaws to reach the tread
LAT_CONTACT_N = float(os.environ.get("MOUNT_LAT_CONTACT_N", "30"))   # N axial before the lateral admittance acts
SEARCH = os.environ.get("MOUNT_SEARCH", "0") == "1"   # spiral search on a pilot jam (F/T + encoders)
OPEN_SCALE = float(os.environ.get("MOUNT_OPEN_SCALE", "1"))   # jaw opening speed factor (1 = catalogue)
OPEN_CLEAR = float(os.environ.get("MOUNT_OPEN_CLEAR", ".022"))                      # m per jaw before retracting (lip r 290 mm clears the 316 mm tire)
PILOT_CO_INSERT = float(os.environ.get("MOUNT_PILOT_CO_INSERT", ".0001"))     # m while inserting
PILOT_CO_SEATED = float(os.environ.get("MOUNT_PILOT_CO_SEATED", ".00035")) or None   # m after seating
PUSH_END_N = float(os.environ.get("MOUNT_PUSH_END_N", "30"))   # pusher force when its pad leaves the web
PUSH_RAMP_S = .5
GRIP_RAMP_S = float(os.environ.get("MOUNT_GRIP_RAMP_S", "0"))   # s of grip-force ramp-down before opening (0 = off)
RETRY_CLEAR = .014                     # m: jam retry backs off until the wheel is this far from the seat
RETRY_BACK_MAX = .024                  # m of flange travel at most (studs stay engaged: tips at ~76 mm)
RELEASE_PRESS = float(os.environ.get("MOUNT_RELEASE_PRESS", "0"))   # N while the jaws open (0 = phase 1)
FIXED = os.environ.get("MOUNT_FIXED", "0") == "1"   # fixed cell: zero hub tolerances, laser on
# where positions come from: "vision" (measured, with noise) or "teach" (taught once, no vision at run time).
# 기본 vision(2026-12-01): 타이어 회전각이 무작위라 집기·정렬을 매번 잰다(손목 카메라 모델 + 레이저). teach는 36° 고정 시절 값
PERCEPTION = os.environ.get("MOUNT_PERCEPTION", "vision")
TEACH_FILE = Path(os.environ.get("MOUNT_TEACH_FILE", str(HERE/"teach"/"cell_fixed.json")))
TEACH_RECORD = os.environ.get("MOUNT_TEACH", "0") == "1"   # re-teach every point in this run
# laser displacement sensors on the gripper (no camera): 3 on the rim's outboard face (tilt) + 2 on the bead-seat
# lip (centre) give the wheel pose relative to the gripper. Keyence IL class: repeatability ~1 um, linearity
# +-0.1 % FS; modelled conservatively as 5 um / 0.005 deg (1 sigma). The hub stays taught (fixed cell).
LASER = os.environ.get("MOUNT_LASER", "1" if FIXED else "0") == "1"
LASER_SIGMA_MM = float(os.environ.get("MOUNT_LASER_SIGMA_MM", ".005"))
LASER_SIGMA_DEG = float(os.environ.get("MOUNT_LASER_SIGMA_DEG", ".005"))
LASER_MAX_PASSES = int(os.environ.get("MOUNT_LASER_MAX_PASSES", "5"))       # 레이저 정렬 최대 횟수
# 허브 설계값을 일부러 틀리게 주는 크기(시험용, 2026-12-01: 제어가 허브 정답에 기대지 않는지 확인). 기본 0 = 설계값 그대로.
# 위치·기울기·거리는 허브 앞 레이저가 재므로 ±2 mm·0.5°에도 장착된다(시험 셀 19/20). 스터드 위상은 아직 재지 않아 0.5° 오차에서
# 구멍–스터드 1.8 mm 어긋남 → 걸림 재시도 5회·실패 1(오차 0: 20/20, 재시도 1). docs/troubleshooting/vision_bench.md 22절
HUB_NOM_MM = float(os.environ.get("MOUNT_HUB_NOMINAL_MM", "0"))          # 위치, 축마다 ±
HUB_NOM_DEG = float(os.environ.get("MOUNT_HUB_NOMINAL_DEG", "0"))        # 축 기울기 ±
HUB_PHASE = float(os.environ.get("MOUNT_HUB_PHASE_DEG", "0"))  # 시험: 허브 스터드 각도(축 둘레) ±무작위(°), 바퀴마다. D405 확인 범위 약 ±10°
DOCK_MM = float(os.environ.get("MOUNT_DOCK_MM", "0"))          # AMR 도킹 오차 시험: x·y·z 각 ±(mm), 차 한 대에 한 변환
DOCK_YAW = float(os.environ.get("MOUNT_DOCK_YAW_DEG", "0"))    # AMR 진입 각 오차 ±(°), 차 가운데 기준 yaw
STUD_VISION = os.environ.get("MOUNT_STUD_VISION", "1") == "1"   # 허브 앞 D405 스터드 위상 측정·회전(2026-12-01)
STUD_DONE_DEG = float(os.environ.get("MOUNT_STUD_DONE_DEG", ".3"))   # 이 안이면 끝(구멍 여유 약 ±1°)
STUD_SEARCH_DEG = float(os.environ.get("MOUNT_STUD_SEARCH_DEG", "0"))  # 스터드가 안 보이면 0→+S→−S→+2S→−2S 자리에서 다시 찍기(0 = 안 함)
LASER_SWEEP = os.environ.get("MOUNT_LASER_SWEEP", "0") == "1"   # 확인 시험: 34 mm에서 돌리며 레이저 치우침 각도별 기록(시험 셀)
STUD_LAT_MM = .1                                                      # 옆 어긋남이 이 안이면 스터드 위상을 본다
STUD_ROT_SPEED = .05                                                  # 위상 회전 속도 배율
APPROACH_GAP = float(os.environ.get("MOUNT_APPROACH_GAP_MM", "34"))/1000      # 레이저 상대 측정 위치(남은 틈)
SEARCH_GAP = float(os.environ.get("MOUNT_SEARCH_GAP_MM", "58"))/1000   # 설계값으로 빠르게 가는 곳: 허브가 20 mm 가까워도 스터드 끝(30) 앞
SEARCH_STEP = .005                                                      # 레이저가 파일럿을 못 보면 이만큼씩 들어가며 다시 잰다
SEARCH_MIN_GAP = .010                                                   # 설계 틈 이보다 가까이는 안 간다(허브가 24 mm 멀어도 찾음)
LASER_STABLE_MM = float(os.environ.get("MOUNT_LASER_STABLE_MM", ".02"))      # 이 이하로 변하면 휠이 멈춘 것으로 봄
RETRY_BACK = .016                      # m of flange travel backed off on a jam (no vision: fixed amount)
K_DIR = Path.home()/"isaacsim/exts/isaacsim.robot_motion.motion_generation/motion_policy_configs/Kawasaki/rs080n"


class Profile:
    """Speed profile. Default = cycle-time profile (docs/GOALS.md section 1); basic = slow commissioning."""

    def __init__(self, basic=False, speed=None, transfer_speed=None):
        self.fast = not basic
        self.speed = speed or (.50 if self.fast else .35)
        self.transfer = transfer_speed if transfer_speed is not None else (.45 if self.fast else .35)


class StopSide(Exception):
    """A mount step failed. `reason` is one of pick|ik|jam|release|timeout|feed (the /Mount fail code)."""

    def __init__(self, msg, reason="ik"):
        super().__init__(msg)
        self.reason = reason


_LATE = {}                             # _late_imports()가 채운 이름 (SimulationApp 뒤)
_TARGETS = []                          # 그 이름을 받을 모듈 전역들


def register(ns):
    """모듈 전역(ns)을 등록한다. 이미 늦은 import를 했으면 바로 넣는다."""
    _TARGETS.append(ns)
    ns.update(_LATE)


def _late_imports():
    """Omniverse modules can only be imported after SimulationApp exists."""
    if _LATE:
        return
    if FIXED and not os.environ.get("CELL_CONFIG"):
        os.environ["CELL_CONFIG"] = str(HERE/"config"/"fixed.json")   # read when wheel_cell is imported
    import carb
    import omni.physics.tensors as tensors
    import omni.usd
    from isaacsim.core.utils.extensions import enable_extension
    from isaacsim.robot_motion.motion_generation import LulaKinematicsSolver
    from pxr import Gf, PhysicsSchemaTools, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics
    sys.dont_write_bytecode = True
    from ..cell import physics
    from ..cell import process
    from . import cell_layout
    from . import params
    from . import scene
    _LATE.update(carb=carb, tensors=tensors, omni=omni, enable_extension=enable_extension,
             LulaKinematicsSolver=LulaKinematicsSolver, Gf=Gf, PhysicsSchemaTools=PhysicsSchemaTools,
             PhysxSchema=PhysxSchema, Sdf=Sdf, Usd=Usd, UsdGeom=UsdGeom, UsdPhysics=UsdPhysics,
             physics=physics, process=process, L=cell_layout, P=params, S=scene)
    for ns in _TARGETS:                            # 나눈 모듈마다 같은 이름을 넣는다
        ns.update(_LATE)




def Rotation_vec(R):
    """Rotation angle vector of a 3x3 rotation (diagnostics)."""
    c = (np.trace(R)-1.)/2.
    a = float(np.arccos(np.clip(c, -1., 1.)))
    if a < 1e-9:
        return np.zeros(3)
    return a/(2*np.sin(a))*np.array([R[2, 1]-R[1, 2], R[0, 2]-R[2, 0], R[1, 0]-R[0, 1]])


def _quat_R(q):
    x, y, z, w = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


register(globals())
