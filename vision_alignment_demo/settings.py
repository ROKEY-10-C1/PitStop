"""Demo calibration, tracking thresholds and stage paths (metres and degrees)."""

from wheel_fasten_sim.config import DEFAULT_OBSERVATION_DISTANCE

ROBOT = "/World/LeftFastenRobot"
FLANGE = ROBOT + "/link_6"
PHYSICS = "/World/Physics"
TARGETS = {"hub": "/World/HubAssembly", "wheel": "/World/TireAssembly"}

# Both targets start with their observed feature planes at this World point.
START_CENTER = (3.30, .88, .94)
START_SEED_DEG = (-42., 39., -72., 69., 45., -79.)
RESOLUTION = (768, 576)
PHYSICS_STEPS_PER_FRAME = 8
RENDER_SUBFRAMES = 1

CENTER_DEADBAND_M = .001
ANGLE_DEADBAND_DEG = .7
DISTANCE_DEADBAND_M = .0015
POSE_ALPHA = .55
JUMP_M = .012
JUMP_DEG = 7.
JUMP_AGREEMENT_M = .004
JUMP_AGREEMENT_DEG = 3.
ARM_SPEED_DEG_S = 35.

FACE_DEPTH_RANGE_M = (.16, .56)
FACE_PLANE_TOLERANCE_M = .001
STUD_PLANE_TOLERANCE_M = .00065
WHEEL_RADIUS_TOLERANCE_M = .003
WHEEL_CIRCLE_RMSE_M = .0012
