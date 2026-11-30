"""Mount control in the team cell, shared by phase 1 and phase 2.

Phase 1 (cell_mount_run.py, kept as it was) has everything in one script. This module is the same control split
in two parts so the phase-2 ROS 2 run (cell_mount_ros2.py) can drive it step by step:

- CellEnv: the team cell map with our belt end and mount robots, the car standing kinematic at a dock (A, or B
  after the fake index move), cameras/recording, PhysX stepping at 240 Hz. This is the "robot controller and
  plant" side of a real cell: joint servo, 240 Hz F/T force loop and gripper stay here (not ROS).
- MountSide: one mount robot (RS080N + SCHUNK PHL-W 63-080-S). Its cycle is cut into steps (generators, one
  yield per physics step) that a sequencer can call one after the other:
      prepare -> wait_tire -> measure_pick -> pick -> transfer -> align -> insert -> release_retract -> go_home
  run_cycle() chains them exactly as phase 1 does.

Split from phase 1 with identical events (seed 42, TS-22); since then it carries the 11/28 fixes (pick wrist family,
grip check, jam retry backs off the pilot, pilot-zone lateral rate). Run alone:
    ~/isaacsim/python.sh wheel_mount_sim/mount_control.py [--seed N] [--side both|left|right] [--no-video] [--out DIR]

2026-11-30: 한 파일(1822줄)을 나눴다. 이 모듈은 예전 이름을 그대로 내보낸다(`MC.MountSide`, `MC.CellEnv`, `MC.process` …):
    control_base  설정 상수, Profile, StopSide, _late_imports
    env           CellEnv
    side          MountSide (+ side_pick 집기·옮기기, side_align 정렬, side_insert 압입)
    replay        replay, replay_video
"""
from .control_base import *  # noqa: F401,F403
from .control_base import Profile, Rotation_vec, StopSide, _late_imports, _quat_R, register  # noqa: F401
from .replay import replay, replay_video  # noqa: F401
from .env import CellEnv  # noqa: F401
from .side import MountSide  # noqa: F401

register(globals())                    # MC.UsdGeom·MC.process·MC.tensors 등 늦은 이름도 여기서 보인다
