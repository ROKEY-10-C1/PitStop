"""Accumulation-end layout of the wheel cell feed belts (team scene map/scene/, factory override layer).

Changes against the original team cell (wheel_cell/, scene/), agreed on 2026-11-27:
- the pick zone in the middle of each station belt (V-stop, photo-eyes S1/S2, centering arms, lift bars) is gone;
- the station belt runs on to its end, past the mount robot on the side away from the fastening robot (-x);
- one fixed V end stop at the belt end. Tires come in flat (outboard face up) and accumulate against the stop,
  each pushed by the running rollers and the tire behind it, so the head tire always sits at the same place;
- the mount robot always picks at that place and turns to its -x side (no fastening robot there) to the hub,
  which is always at MOUNT_HUB_X relative to the robot base (car docked at B: rear hub from P0, front hub from P+).

The pick point follows from the reach of the RS080N on the cell base (analysis/cell_reach.py): J1 has its hard
stop straight behind the robot, so it can only swing through -x, as the design wants; at 0.50 m to -x of the
base the J1 margin is >= 18.8 deg for every jaw angle (team criterion 15 deg, docs/RS080N_CELL_SAFETY.md).

USD part: tools/extend_belt_end.py writes the belt extension and the end stop into scene/overrides/factory.usda
(the hand-edit layer a scene rebuild never overwrites).
Live part: pre_build()/post_build() are called by wheel_cell/cell.py; they switch on whenever the opened stage
has the end stop (/World/Factory/LeftAccumEnd), otherwise the original pick zones stay.

Flat-belt mode (rail cell, 2026-11-30): when the stage has /World/Factory/LeftFlatBelt (authored by
omnigraph/build_cell_graph.py into the rail cell's overlay only, the standalone scene keeps the V stop),
the station belt is one flat belt (kinematic body with PhysX surface velocity) ending at the P+ pick point
RAIL_PICK_X. No V stop: a through-beam eye across the belt end stops the whole belt as soon as the head tire
breaks it and restarts it when that tire is taken. The carriage then picks both tires at P+ (front wheel
mounted there without a rail move, rear wheel carried back to P0).
"""
import sys
from math import radians, sin, cos, sqrt

from ..paths import CELL_DATA, REPO, MOUNT_DATA as HERE   # 데이터(티칭·설정·자산·출력)는 원래 폴더 (cn7_common/paths.py)
CELL = CELL_DATA

from ..cell.process import BELT_Z, CN7_R16, LINE_Y, MOUNT_BASE_X  # noqa: E402

SCENE_DIR = REPO/"scene"

TIRE_R = CN7_R16.radius                    # 0.316 m (205/55 R16)
PICK_DX = -.50                             # pick point to -x of the mount robot base (cell_reach.py)
PICK_X = MOUNT_BASE_X+PICK_DX              # head tire centre at the stop
V_HALF_ANGLE = 60.                         # deg, plate to flow axis (120 deg V, as the team V-stop)
APEX_X = PICK_X-TIRE_R/sin(radians(V_HALF_ANGLE))   # circle of radius R in the V sits R/sin(a) from the apex
PLATE = dict(start=.0, length=.30, thick=.024, z=BELT_Z+.10, height=.10)   # UHMW plate on each V leg
FRAME_END_X = APEX_X-.035                  # conveyor frame and stop bracket end
ROLLER_PITCH = .10347826                   # team feed belt (LeftFeed_roller0..)
ROLLER_X0 = .0017391304                    # team roller 0, the first one we continue from
GUIDE_START_X = PICK_X+.30                 # side guides (100 mm high) stop here: the jaws close across the flow
                                           # at the head tire (+-18 deg) and need the sides free
QUEUE_GAP = .90                            # initial spacing of the tires on the belt (process.QUEUE_GAP)
FIRST_AHEAD = .70                          # first tire put on the belt this far upstream of the pick point
SEATED_SPEED = .005                        # m/s: tire counts as stopped below this
SEATED_TIME = .5                           # s blocked eye + stopped before pick_ready
import os as _os
FIXED_SPIN = 36. if _os.environ.get("MOUNT_FIXED", "0") == "1" else None   # deg, tire spin on the belt
FEED_TIMEOUT = 25.                         # s for the head tire to reach the stop

# flat belt (rail cell): pick point in front of the mount robot at P+, same offset to its base as at P0
from ..cell.fitment import WHEELBASE  # noqa: E402
RAIL_PICK_X = MOUNT_BASE_X+WHEELBASE+PICK_DX       # 1.89 m
FLAT_EYE_LEAD = .006                       # eye beam this far before the stop tread: belt stops in ~6 mm (0.32 m/s,
                                           # rubber on belt ~0.8 g) and the tire centre ends near RAIL_PICK_X
FLAT_END_GAP = .10                         # belt end this far past the stopped tread (end plate, never touched)
FLAT_BELT_X1 = 4.66                        # +x end of the flat belt = start of the tiered feed from 1F
FLAT_SPEED = .32                           # m/s, as the team feed rollers
FLAT = False                               # set by pre_build() from the stage


def stop_plates(side):
    """(centre, yaw deg, scale) of the two V plates of one side, world frame."""
    a = radians(V_HALF_ANGLE)
    y0 = side*LINE_Y
    out = []
    for sgn in (-1, 1):
        mid = PLATE["start"]+PLATE["length"]/2
        # inner face on the V leg: shift the plate centre outward by half its thickness
        cx = APEX_X+mid*cos(a)-PLATE["thick"]/2*sin(a)
        cy = y0+sgn*(mid*sin(a)+PLATE["thick"]/2*cos(a))
        out.append(((cx, cy, PLATE["z"]), sgn*V_HALF_ANGLE, (PLATE["length"], PLATE["thick"], PLATE["height"])))
    return out


def new_roller_x():
    """Centres of the rollers that continue the team belt to -x, down to the frame end."""
    xs, k = [], 1
    while ROLLER_X0-k*ROLLER_PITCH > FRAME_END_X+.03:
        xs.append(ROLLER_X0-k*ROLLER_PITCH)
        k += 1
    return xs


# ------------------------------------------------------------------------------------------ live physics

def flat_belt(stage):
    return stage.GetPrimAtPath("/World/Factory/LeftFlatBelt")


def active(stage):
    return bool(stage.GetPrimAtPath("/World/Factory/LeftAccumEnd") or flat_belt(stage))


def author_flat_belt(stage, pick_x):
    """일체형 평벨트(롤러·V 정지판 대신; 2026-11-30 omnigraph/build_cell_graph.py에서 옮김). pick_x: 맨 앞 타이어 정지점
    (레일 셀 RAIL_PICK_X, 단독 장착 벤치 MOUNT_BASE_X+PICK_DX). 보이기와 형상만 현재 편집 레이어에 쓰고, 물리(키네마틱 몸체·
    표면 속도·끝 센서)는 런타임 _EndStop._flat이 붙인다. 끝 센서가 타이어를 보면 벨트 전체가 멈춘다(끝 막이는 닿지 않음)."""
    from pxr import Gf, Sdf, Usd, UsdGeom
    from ..cell import process as P
    end_x = pick_x - TIRE_R - FLAT_END_GAP                # 벨트 끝(-x)
    x1 = FLAT_BELT_X1
    factory = stage.GetPrimAtPath("/World/Factory")
    for side, label in ((1, "Left"), (-1, "Right")):
        y0 = side * P.LINE_Y
        accum = stage.GetPrimAtPath(f"/World/Factory/{label}AccumEnd")
        if accum:
            accum.SetActive(False)                          # V 정지판 없음
        for prim in factory.GetChildren():
            n = prim.GetName()
            if not n.startswith(label + "Feed"):
                continue
            if "_roller" in n:
                prim.SetActive(False)                       # 롤러 대신 평벨트(롤러 축 구동도 만들지 않음)
            elif n.startswith(label + "Feed_rail"):
                _cut_box_x(prim, end_x)                     # 옆 레일을 벨트 끝까지만
        feed = stage.GetPrimAtPath(f"/World/Factory/{label}Feed")
        for part in feed.GetChildren():
            bb = UsdGeom.Imageable(part).ComputeWorldBound(Usd.TimeCode.Default(), "default").ComputeAlignedRange()
            if bb.GetMax()[0] < end_x:
                part.SetActive(False)                       # 벨트 끝 뒤의 다리·받침
            elif part.GetName() == "Bed":
                _cut_box_x(part, end_x)
        root = f"/World/Factory/{label}FlatBelt"
        belt = UsdGeom.Xform.Define(stage, root)
        for key, value in (("pickX", pick_x), ("endX", end_x), ("speed", FLAT_SPEED)):
            belt.GetPrim().CreateAttribute("cell:" + key, Sdf.ValueTypeNames.Double).Set(float(value))
        body = UsdGeom.Xform.Define(stage, root + "/Body")
        body.AddTranslateOp().Set(Gf.Vec3d((end_x + x1) / 2, y0, P.BELT_Z - .006))
        shape = UsdGeom.Cube.Define(stage, root + "/Body/Shape")       # 크기는 형상에만(몸체 프레임은 회전·축척 없음)
        shape.CreateSizeAttr(1.0)
        shape.AddScaleOp().Set(Gf.Vec3f(x1 - end_x, .62, .012))
        shape.CreateDisplayColorAttr([Gf.Vec3f(.06, .06, .07)])
        for k, x in enumerate((end_x, x1)):                 # 양 끝 드럼
            drum = UsdGeom.Cylinder.Define(stage, root + f"/Drum_{k}")
            drum.CreateAxisAttr("Y")
            drum.CreateRadiusAttr(.045)
            drum.CreateHeightAttr(.64)
            drum.AddTranslateOp().Set(Gf.Vec3d(x, y0, P.BELT_Z - .045))
            drum.CreateDisplayColorAttr([Gf.Vec3f(.06, .06, .07)])
        plate = UsdGeom.Cube.Define(stage, root + "/EndPlate")          # 정상 동작에서는 닿지 않는 끝 막이
        plate.CreateSizeAttr(1.0)
        plate.AddTranslateOp().Set(Gf.Vec3d(end_x - .02, y0, P.BELT_Z + .05))
        plate.AddScaleOp().Set(Gf.Vec3f(.02, .66, .10))
        plate.CreateDisplayColorAttr([Gf.Vec3f(.85, .75, .1)])


def _cut_box_x(prim, x0):
    """x 방향 상자(translate·scale)를 -x 끝이 x0이 되게 줄인다(+x 끝은 그대로)."""
    from pxr import Gf
    t = prim.GetAttribute("xformOp:translate").Get()
    sc = prim.GetAttribute("xformOp:scale").Get()
    if t is None or sc is None:
        return
    x1 = t[0] + sc[0] / 2
    if x1 <= x0:
        prim.SetActive(False)
        return
    prim.GetAttribute("xformOp:translate").Set(Gf.Vec3d((x0 + x1) / 2, t[1], t[2]))
    prim.GetAttribute("xformOp:scale").Set(type(sc)(x1 - x0, sc[1], sc[2]))


_ORIGINAL = {}
_SIDES = {}


def pre_build(stage):
    """Before the cell builds its factory and stations: on our copy, swap the pick zone for the end stop and
    shorten the side guides. On any other stage restore the team modules (a Kit session can open both)."""
    from ..cell import conveyor
    from ..cell import handling
    _ORIGINAL.setdefault("PickZone", handling.PickZone)
    _ORIGINAL.setdefault("FEED_START_X", conveyor.FEED_START_X)
    _ORIGINAL.setdefault("PICK_X", conveyor.PICK_X)
    _SIDES.clear()
    global FLAT, PICK_X, GUIDE_START_X
    FLAT = bool(flat_belt(stage))
    if FLAT:
        # 평벨트가 정한 정지점(author_flat_belt의 cell:pickX): 레일 셀 RAIL_PICK_X, 단독 벤치 MOUNT_BASE_X+PICK_DX
        attr = flat_belt(stage).GetAttribute("cell:pickX")
        PICK_X = float(attr.Get()) if attr and attr.Get() is not None else RAIL_PICK_X
    else:
        PICK_X = MOUNT_BASE_X+PICK_DX
    GUIDE_START_X = PICK_X+.30
    if active(stage):
        handling.PickZone = EndStopZone
        conveyor.FEED_START_X = GUIDE_START_X
        # conveyor.py leaves the belt rollers at x <= PICK_X+0.33 without physics (the pick zone brings its own);
        # with no pick zone every roller down to the end stop must convey
        conveyor.PICK_X = -1e9
    else:
        handling.PickZone = _ORIGINAL["PickZone"]
        conveyor.FEED_START_X = _ORIGINAL["FEED_START_X"]
        conveyor.PICK_X = _ORIGINAL["PICK_X"]
    return active(stage)


def post_build(stage, stations):
    """After the stations exist: put the tires on the belt in queue order (front wheel first, it is mounted
    first, from P+), upstream of the stop so they convey in and accumulate."""
    if not active(stage):
        return
    from pxr import Gf
    for side in (1, -1):
        queue = sorted((s for s in stations if s.side == side), key=lambda s: -s.hub[0])
        for i, unit in enumerate(queue):
            x = PICK_X+FIRST_AHEAD+i*QUEUE_GAP
            for path in (unit.wheel, unit.tire):
                op = stage.GetPrimAtPath(path).GetAttribute("xformOp:translate")
                p = op.Get()
                op.Set(Gf.Vec3d(x, p[1], p[2]))
        _SIDES[side].order = [unit.wheel for unit in queue]
        if FIXED_SPIN is not None:
            # fixed setup (MOUNT_FIXED=1, no vision): every tire is put on the belt at the same spin, so the
            # taught grip yaw puts a hole on a stud (hub parked stud-at-top, cell_config)
            q = Gf.Quatd(cos(radians(FIXED_SPIN)/2), 0., 0., sin(radians(FIXED_SPIN)/2))
            for unit in queue:
                for path in (unit.wheel, unit.tire):
                    op = stage.GetPrimAtPath(path).GetAttribute("xformOp:orient")
                    op.Set(Gf.Quatf(q) if op.GetTypeName() == "quatf" else q)
        if FLAT:
            # flat belt: a tire waiting on the stopped belt falls asleep, and a kinematic surface velocity does not
            # wake it when the belt runs again (2026-11-30: the rear tire stayed in place after the front one was
            # taken). Roller drives woke it; here the tires on the belt never sleep.
            from pxr import PhysxSchema
            for unit in queue:
                for path in (unit.wheel, unit.tire):
                    PhysxSchema.PhysxRigidBodyAPI.Apply(stage.GetPrimAtPath(path)).CreateSleepThresholdAttr(0.)
        for unit in queue:
            # station.py holds an 'arriving' station until its tire passes the pick-zone inlet (axle+START_AHEAD);
            # the end stop has no inlet and steps every tire on its belt from the start
            unit.phase = "queued"


class _EndStop:
    """One per belt: the fixed V stop (UHMW plates from the USD copy, made colliders) and a diffuse photo-eye
    in the V that sees the head tire (the PLC's 'tire at pick' signal)."""

    def __init__(self, stage, side, guide_material, belt_material=None):
        from ..cell.conveyor import collider
        from ..cell.handling import PhotoEye
        self.side = side
        label = "Left" if side > 0 else "Right"
        self.order = []
        self.picked = set()
        if FLAT:
            self._flat(stage, label, belt_material, collider, PhotoEye)
            return
        self.path = f"/World/Factory/{label}AccumEnd"
        for k in range(2):
            prim = stage.GetPrimAtPath(f"{self.path}/Plate_{k}")
            collider(prim, guide_material)
        bracket = stage.GetPrimAtPath(f"{self.path}/Bracket")
        if bracket:
            collider(bracket)
        seated = TIRE_R/sin(radians(V_HALF_ANGLE))-TIRE_R     # apex to tread of a seated tire
        root = f"/World/Live/AccumEnd{label}"
        self.eye = PhotoEye(stage, root+"/PhotoEye", (APEX_X+.01, side*LINE_Y, PLATE["z"]), (1, 0, 0),
                            seated-.01+.003, ignore=(self.path,))
        # the belt's roller drives (team feed rollers + our extension): the PLC stops them while the head tire sits
        # in the stop and restarts them when it is taken (accumulation conveyor 'zone full' logic). Rollers running
        # under a standing queue only rub the treads; stopped, the tires come to rest (and PhysX lets them sleep).
        from pxr import UsdPhysics
        self.drives = []
        factory = stage.GetPrimAtPath("/World/Factory")
        for prim in factory.GetChildren():
            n = prim.GetName()
            if n.startswith(label+"Feed_roller") and n.endswith("_Axle"):
                d = UsdPhysics.DriveAPI(prim, "angular")
                self.drives.append((d.GetTargetVelocityAttr(), d.GetTargetVelocityAttr().Get()))
        self.running = True

    def _flat(self, stage, label, material, collider, PhotoEye):
        """Flat belt: kinematic body (overlay prim .../Body with its Shape) carrying the tires by PhysX surface
        velocity, an end plate that never touches in normal use, and a through-beam eye across the belt end."""
        from pxr import Gf, PhysxSchema, UsdPhysics
        self.path = f"/World/Factory/{label}FlatBelt"
        body = stage.GetPrimAtPath(self.path+"/Body")
        UsdPhysics.RigidBodyAPI.Apply(body).CreateKinematicEnabledAttr(True)
        collider(stage.GetPrimAtPath(self.path+"/Body/Shape"), material)
        sv = PhysxSchema.PhysxSurfaceVelocityAPI.Apply(body)
        self.velocity = sv.CreateSurfaceVelocityAttr(Gf.Vec3f(-FLAT_SPEED, 0., 0.))   # flow to -x (body frame = world)
        collider(stage.GetPrimAtPath(self.path+"/EndPlate"))
        y0 = self.side*LINE_Y
        x_eye = PICK_X-TIRE_R+FLAT_EYE_LEAD
        self.eye = PhotoEye(stage, f"/World/Live/FlatBelt{label}/PhotoEye", (x_eye, y0-.42, BELT_Z+.05), (0, 1, 0), .84,
                            ignore=(self.path,))
        self.drives = []
        self.running = True

    def run(self, on):
        if on != self.running:
            if FLAT:
                from pxr import Gf
                self.velocity.Set(Gf.Vec3f(-FLAT_SPEED if on else 0., 0., 0.))
            for attr, rate in self.drives:
                attr.Set(rate if on else 0.)
            self.running = on

    def head(self):
        return next((w for w in self.order if w not in self.picked), None)


class EndStopZone:
    """Takes the place of handling.PickZone for one station (same constructor and the attributes the cell
    uses). Stations of one side share the belt end; a station is pick_ready when its tire is the head of the
    queue, the eye in the V is blocked and the tire has stopped for SEATED_TIME."""

    def __init__(self, stage, root, axle, side, roller_material, guide_material):
        if side not in _SIDES:
            _SIDES[side] = _EndStop(stage, side, guide_material, roller_material)
        self.end = _SIDES[side]
        self.root = root
        self.wheel = root+"/Wheel"
        self.side = side
        self.axle = PICK_X                 # reference for the team checks' along_mm (station.py, check_physics.py)
        self.state = "queued"
        self.timer = 0.
        self.still = 0.
        self.contact_bodies = []           # the stop is static; tires touching each other in the queue is intended
        self.stopper_path = self.end.path
        self.s1 = self.s2 = self.end.eye
        self._last = None

    def step(self, dt):
        import omni.physx
        self.timer += dt
        pose = omni.physx.get_physx_interface().get_rigidbody_transformation(self.wheel)
        if not pose.get("ret_val"):
            return self.state
        p = pose["position"]
        speed = 0. if self._last is None else sqrt(sum((a-b)**2 for a, b in zip(p, self._last)))/dt
        self._last = tuple(p)
        is_head = self.end.head() == self.wheel
        if not is_head:
            self.state = "queued"
            return self.state
        if self.state == "queued":
            self.state, self.timer = "arriving", 0.
        blocked = self.end.eye.read()
        if FLAT:
            # flat belt: the eye stops the whole belt at once (no V stop) and runs it again while the beam is clear
            # (a tire still being lifted out through the beam only holds the belt until it is gone)
            self.end.run(not blocked)
        self.still = self.still+dt if (blocked and speed < SEATED_SPEED) else 0.
        if self.still >= SEATED_TIME:
            self.state = "pick_ready"
            self.end.run(False)                    # zone full: stop the belt
            self.along_mm = (p[0]-PICK_X)*1000
            self.across_mm = (p[1]-self.side*LINE_Y)*1000
        elif self.timer > FEED_TIMEOUT:
            self.state = "feed_failed"
        return self.state

    def picked(self):
        """Control calls this once the robot has lifted the tire off the belt: the next tire becomes the head."""
        self.end.picked.add(self.wheel)
        self.end.run(True)                         # head taken: run the belt, the next tire moves into the stop
