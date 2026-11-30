"""Joint keyframes for the RS080N mount and fasten arms on their rail carriages (numpy only, no USD).

World frame = cell frame (x along the line, +y = left side, z up). Each arm stands at
(base_x, side*ROBOT_BASE_Y, 0) and is turned to face the car (yaw 180 deg on the left side),
so targets are moved into the robot frame before IK. A plan is a list of (seconds, q).
The car is docked once at B. Every wheel has the same arm-to-hub offset, so each arm has one plan in its
carriage frame and the carriage x moves it: mount plans are solved at P+ (front hub), the rear one is the
same plan with the carriage at P0; fasten plans are solved at R (rear hub, reaching -x), the front one is
the same plan at F. The nut magazine is fixed beside R, so reloads happen there.
"""
from math import ceil, pi

import numpy as np

from fitment import NUT_LENGTH, NUT_SEAT, PITCH
from layout import LAYOUT
from process import (BELT_Z, CARRIAGE_PICK_X, FASTEN_CARRIAGE_X, FASTEN_HUB_X, LINE_Y, MAGAZINE_OUT_Y, MAGAZINE_X,
                     MOUNT_CARRIAGE_X, MOUNT_HUB_X, NUT_CYCLE, NUT_DRIVE, NUT_ENGAGE, NUT_FINAL, GRIP_AT, MOUNT_CLEAR,
                     RELOAD_NUTS_AT, RELOAD_S, ROBOT_BASE_Y)

MOUNT_PLAN_X = MOUNT_CARRIAGE_X["P+"]     # base x the mount plans are solved at (front hub FASTEN_HUB_X)
FASTEN_PLAN_X = FASTEN_CARRIAGE_X["R"]    # base x the fasten plans are solved at (rear hub MOUNT_HUB_X)

PARK = np.deg2rad([0, -30, -65, 0, -130, 0])
# PHL-W 63-080-S shoes sit 0.32 m out along the flange +Z (build.mount_gripper); the held wheel's
# axis is the flange Z, outboard face toward the flange.
GRIP_CENTRE = .32
# Mount: jaws open on the hub this long after the seat time (they close at process.GRIP_AT).
RELEASE_AT = .6
RETREAT_OUT, RETREAT_UP = .45, .30   # m: mount arm backs off along the axle, then rises, before parking
# Compact five-spindle head of map_fasten (TOOL_LENGTH, flange to socket tip; e32662d, 2026-11-27).
HEAD_LENGTH = .235
NUT_ADVANCE = 5*PITCH
# Nut presenter pocket (socket tips meet it), 0.90 m +x of the fastening arm at R and outside the rail
# (omnigraph author_rail), nuts facing up: well clear of the car, the AMR and the carriages.
MAGAZINE = (MAGAZINE_X, ROBOT_BASE_Y+MAGAZINE_OUT_Y, .95)
# Flange orientations as columns (x, y, z) in the world frame.
FACE_DOWN = np.array([[1., 0, 0], [0, -1, 0], [0, 0, -1]])
# Left-arm IK seed for picking: J1 turned round to the feed belt behind the robot, elbow up.
# The other branch (leaning back over the base) ends within 1-3 deg of the J2 limit.
PICK_SEED = np.deg2rad([-155, 19, -93, 180, 67, -205])
# Left-arm IK seed above the nut magazine at R (0.90 m +x, 0.75 m outboard): J1 turned round behind the base.
RELOAD_SEED = np.deg2rad([-130, -4, -99, 0, -85, -50])


def seed_for(side, q):
    """Mirror a left-arm seed for the right arm (robot frames mirror about their x-z plane)."""
    return q if side > 0 else q*np.array([-1, 1, 1, -1, 1, -1])


def toward_car(side):
    return np.array([[1., 0, 0], [0, 0, -side], [0, side, 0]])


def base_pose(base_x, side):
    yaw = pi if side > 0 else 0.
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([base_x, side*ROBOT_BASE_Y, 0.]), np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def flange_for(centre, rotation, reach):
    """Flange position that puts a point `reach` out along the flange +Z at `centre`."""
    return np.asarray(centre, float)-reach*rotation[:, 2]


def solve_plan(arm, base_x, side, keys):
    """keys: (t, None) for PARK, or (t, (flange_world, rotation_world)[, seed]). Returns [(t, q)]."""
    origin, yaw = base_pose(base_x, side)
    plan, previous = [], PARK
    for t, target, *seed in keys:
        if target is None:
            q = PARK
        else:
            position, rotation = target
            local = yaw.T@(np.asarray(position, float)-origin)
            start = seed_for(side, seed[0]) if seed else previous
            q = arm.solve(np.zeros(3), local, side, start, fallback=False, rotation=yaw.T@rotation)
            if q is None:
                raise ValueError(f"RS080N at x {base_x} side {side}: no IK on this branch at {t:.2f} s, {position}")
        if plan:
            dt = t-plan[-1][0]
            if dt <= 0 or np.any(abs(q-plan[-1][1]) > arm.speed*dt):
                need = max(abs(q-plan[-1][1])/arm.speed)
                raise ValueError(f"RS080N at x {base_x} side {side}: {need:.2f} s needed, {dt:.2f} s planned before {t:.2f} s")
        plan.append((t, q))
        previous = q
    return plan


def mount_keys(side, seat, wheel, hold=0.):
    """Pick the flat wheel at the conveyor stop, stand it up and hang it on the hub at `seat`. Carriage frame
    at P+ (solve with MOUNT_PLAN_X). hold: the lifted wheel is held still this long (the carriage carries it
    P+ -> P0 for the rear hub) before it is stood up."""
    pick = np.array([CARRIAGE_PICK_X, side*LINE_Y, BELT_Z+wheel.width/2])
    toward_base = np.array([MOUNT_PLAN_X-CARRIAGE_PICK_X, side*(ROBOT_BASE_Y-LINE_Y), 0.])
    toward_base /= np.linalg.norm(toward_base)
    hub = np.array([FASTEN_HUB_X, side*LAYOUT.work_hub_y, LAYOUT.work_hub_z])
    down, car = FACE_DOWN, toward_car(side)
    out = np.array([0., side, 0.])
    grip = lambda centre, rotation: (flange_for(centre, rotation, GRIP_CENTRE), rotation)
    early = seat-hold                      # pick-side keys come this much earlier
    lifted = grip(pick+(0, 0, .15)+.35*toward_base, down)
    return [(early-8.5, None),
            (early-6.0, grip(pick+(0, 0, .12)+.10*toward_base, down), PICK_SEED),
            (early+GRIP_AT, grip(pick, down)),
            (early-4.6, lifted),
            *([(seat-4.6, lifted)] if hold else []),
            (seat-2.6, grip(hub+.25*out, car)),
            (seat-1.2, grip(hub+.03*out, car)),
            (seat, grip(hub, car)),
            (seat+RELEASE_AT, grip(hub, car)),
            (seat+1.4, grip(hub+.15*out, car)),
            # Straight out along the axle, then up, before the joint-space move to PARK: from 0.15 m out
            # that move swept the jaws through the front fender (113 mm into the body, 2026-11-27).
            (seat+2.2, grip(hub+RETREAT_OUT*out, car)),
            (seat+2.9, grip(hub+RETREAT_OUT*out+(0, 0, RETREAT_UP), car)),
            (seat+MOUNT_CLEAR, None)]


def reload_keys(side, t):
    """At R: park -> five nuts from the presenter (sockets on them at t+RELOAD_NUTS_AT) -> park, RELOAD_S s."""
    mx, my, mz = MAGAZINE
    pocket = ((mx, side*my, mz+HEAD_LENGTH), FACE_DOWN)   # sockets straight down onto the nuts
    clear = ((mx, side*my, mz+HEAD_LENGTH+.10), FACE_DOWN)
    return [(t, None), (t+RELOAD_NUTS_AT-.6, clear, RELOAD_SEED), (t+RELOAD_NUTS_AT, pocket), (t+RELOAD_NUTS_AT+.6, clear),
            (t+RELOAD_S, None)]


def fasten_keys(side, tight):
    """Run the five nuts in the head down at the hub at `tight`, park. Carriage frame at R (solve with
    FASTEN_PLAN_X): the hub is MOUNT_HUB_X, the head reaches -x to it."""
    car = toward_car(side)
    out = LAYOUT.work_hub_y+NUT_SEAT+NUT_LENGTH+NUT_ADVANCE+HEAD_LENGTH
    at = lambda y: ((MOUNT_HUB_X, side*y, LAYOUT.work_hub_z), car)
    return [(tight-3.0, None),
            (tight+1.94, at(out+.08)), (tight+NUT_ENGAGE, at(out)),
            (tight+NUT_ENGAGE+NUT_DRIVE, at(out-NUT_ADVANCE)),
            (tight+NUT_ENGAGE+NUT_DRIVE+NUT_FINAL, at(out-NUT_ADVANCE)),
            (tight+NUT_CYCLE, at(out+.08)), (tight+NUT_CYCLE+2.5, None)]


def samples(plan, rate=12, limit=48):
    """Joint-space linear samples between plan keys, for USD time samples."""
    out = [plan[0]]
    for (t0, q0), (t1, q1) in zip(plan, plan[1:]):
        n = 1 if np.allclose(q0, q1) else min(limit, ceil((t1-t0)*rate))
        out += [(t0+(t1-t0)*i/n, q0+(q1-q0)*i/n) for i in range(1, n+1)]
    return out
