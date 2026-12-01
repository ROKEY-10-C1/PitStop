"""Put the wheel_mount_sim mount robots and mount physics into the live wheel cell (wheel_cell/cell.py).

The cell layout stays as built (robot bases, pick zone, hubs, conveyors). Only mount-related physics is
replaced by the models validated in this folder (docs/GOALS.md, params.py):

- mount robots: RS080N articulation + SCHUNK PHL-W 63-080-S tread clamp (synchronised jaws, PU shoes 10 deg
  under the horizontal), on the cell's fixed bases, starting in the cell's PARK pose. The keyframed visual
  arms of the same place are switched off in the live stage only.
- hub: 144-gon pilot prism (the native cylinder made false contacts), face radius 69 mm (params.FLANGE_R,
  assets/README.md; the cell's fitment.FLANGE_RADIUS is 79 mm), contact offsets from the clearances,
  preloaded bearing (no play, 0.75 N m drag), suspension wheel rate from the ride frequency, steel/alloy friction.
- wheel: mounting pad as Delaunay triangles with the hub-side bore chamfer; ring-tire stiffness from the
  measured-average literature values.

Call `install(stage, stations)` after the stations exist; it returns the arm paths for control.
"""
import os
import sys
from math import cos, pi, sin, tau

import os as _os

import numpy as np

from ..paths import MOUNT_DATA as HERE   # 데이터(티칭·설정·자산·출력)는 원래 폴더 (cn7_common/paths.py)

from . import params as P  # noqa: E402
from . import scene as S  # noqa: E402
from .geom import circle, extrude, limit, look, material, per_deg, prism  # noqa: E402
from pxr import PhysxSchema, UsdGeom, UsdPhysics, UsdShade  # noqa: E402

PARK = np.deg2rad([0, -30, -65, 0, -130, 0])   # wheel_cell/cell_motion.PARK (same joint convention)
ROOT = "/World/Live"


def _materials(stage, root):
    M = dict(pu=material(stage, root+"/Mat/PU", *P.MU_SHOE_TREAD),
             steel=material(stage, root+"/Mat/Steel", 1.5, 1.5),
             alloy=material(stage, root+"/Mat/Alloy", *P.MU_ALU_STEEL))
    V = dict(blue=look(stage, root+"/Look/Schunk", (.10, .30, .62), .45, .2),
             alu=look(stage, root+"/Look/Alu", (.75, .76, .78), .35, .8),
             dark=look(stage, root+"/Look/Dark", (.12, .12, .13), .6, .3),
             pu=look(stage, root+"/Look/PU", (.90, .55, .10), .7),
             steel=look(stage, root+"/Look/Steel", (.55, .56, .58), .35, .9))
    return M, V


def _bind_physics(prim, mat):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.weakerThanDescendants, "physics")


def _offset(prim, value):
    api = PhysxSchema.PhysxCollisionAPI.Apply(prim)
    api.CreateContactOffsetAttr(value)
    api.CreateRestOffsetAttr(0.)


STUD_TIP_FASTEN = os.environ.get("MOUNT_STUD_TIP", "fasten") == "fasten"   # "cell" keeps the cell's 2.0/1.5 mm


def _stud_tip(stage, tip):
    """Re-shape the stud end like the fastening side's stud (params.STUD_TIP): shank cylinder up to the dog point,
    cone over the last 1.2 mm from the 6.0 mm crest to 4.7 mm."""
    length, step = P.STUD_TIP
    pts = np.array(UsdGeom.Mesh(tip).GetPointsAttr().Get(), float)
    z_top = pts[:, 2].max()
    xy = (pts[:, :2].max(axis=0)+pts[:, :2].min(axis=0))/2
    r = float(np.max(np.hypot(*(pts[:, :2]-xy).T)))
    n = len(pts)//2
    new = [(xy[0]+rr*np.cos(i*2*pi/n), xy[1]+rr*np.sin(i*2*pi/n), z) for z, rr in ((z_top-length, r), (z_top, r-step))
           for i in range(n)]
    from pxr import Gf
    UsdGeom.Mesh(tip).GetPointsAttr().Set([Gf.Vec3f(*map(float, q)) for q in new])
    shank = stage.GetPrimAtPath(str(tip.GetPath())[:-3])
    if shank and shank.IsA(UsdGeom.Cylinder):
        cyl = UsdGeom.Cylinder(shank)
        op = shank.GetAttribute("xformOp:translate")
        t = op.Get()
        base = t[2]-cyl.GetHeightAttr().Get()/2
        h = z_top-length-base
        cyl.GetHeightAttr().Set(h)
        op.Set(Gf.Vec3d(t[0], t[1], base+h/2))


def _hub(stage, station, M, V):
    hub = station.hub_path
    pilot = stage.GetPrimAtPath(hub+"/Pilot")
    radius = P.PILOT/2           # params.PILOT (0.15 mm radial clearance, 2026-11-28) instead of the cell's fitment value
    for name in ("Pilot", "PilotTip"):
        if stage.GetPrimAtPath(hub+"/"+name):
            stage.GetPrimAtPath(hub+"/"+name).SetActive(False)
    z0, L = P.OFFSET, P.PILOT_LEN
    po = P.PILOT_CONTACT_OFFSET
    # 파일럿은 부채꼴 조각 PILOT_WEDGES개로 나눈다(조각마다 중심 + 원호 점 19개의 볼록 형상). 2026-12-01 레이저 허브 탐침:
    # 한 덩어리 144각은 PhysX convexHull 쿠킹이 불규칙하게 줄여 끝면 반경 31.88–32.50 mm(설계 32.47)였고, 조각으로 나누면
    # 꼭짓점이 줄지 않아 원이 그대로 남는다(레이저 상대 오차 1/4, 벤치 T_wedge·L_base 20/20). PhysX 시간은 접촉 중에만 +30 %
    n, wedges = P.PILOT_SIDES, P.PILOT_WEDGES
    m = n//wedges
    zb, zm, zt = z0, z0+L-.0015, z0+L
    for k in range(wedges):
        arc = [(k*m+i)*tau/n for i in range(m+1)]
        loop = [(0., 0.)]+[(radius*cos(a), radius*sin(a)) for a in arc]
        extrude(stage, hub+f"/MountSimPilot_{k}", loop, zb, zm, phys=M["steel"], vis=V["steel"], offset=po)
    # 끝 모따기(1 mm)는 조각을 따로 나눈다(2026-12-01 레이저 회전 시험): 45° 조각 하나에 원호 점 19개를 줘도 PhysX 쿠킹이 거의 평평한
    # 비스듬한 면을 합쳐 조각마다 면 약 2개(약 22°)가 되고, 레이저가 그 면 위에서 파일럿 경계를 찾아 현 중점이 회전각에 따라 톱니처럼
    # ±0.2 mm 치우쳤다. 조각을 tip_w개로 나누면 면이 360/tip_w°보다 넓어질 수 없다(MOUNT_PILOT_TIP_WEDGES, 기본 72: 레이저 상대 오차 평균 0.10 → 0.025 mm)
    tip_w = int(_os.environ.get("MOUNT_PILOT_TIP_WEDGES", "72"))
    mt = max(n//tip_w, 1)
    for k in range(tip_w):
        arc = [(k*mt+i)*tau/(mt*tip_w) for i in range(mt+1)]
        loop = [(0., 0.)]+[(radius*cos(a), radius*sin(a)) for a in arc]
        prism(stage, hub+f"/MountSimPilotTip_{k}", [(x, y, zm) for x, y in loop],
              [(0., 0., zt)]+[((radius-.001)*cos(a), (radius-.001)*sin(a), zt) for a in arc],
              phys=M["steel"], vis=V["steel"], offset=po)
    for child in stage.GetPrimAtPath(hub).GetChildren():
        n = child.GetName()
        if n == "Face":
            _offset(child, P.FACE_CONTACT_OFFSET)
            if child.IsA(UsdGeom.Cylinder):
                UsdGeom.Cylinder(child).GetRadiusAttr().Set(P.FLANGE_R)            # 69 mm (assets/README.md)
        if n == "Face" or n.startswith("Stud"):
            _bind_physics(child, M["steel"])
        if STUD_TIP_FASTEN and n.startswith("Stud") and n.endswith("Tip") and child.IsA(UsdGeom.Mesh):
            _stud_tip(stage, child)
    name = station.name
    brg = stage.GetPrimAtPath(f"{ROOT}/{name}/Bearing")
    if brg:
        UsdPhysics.DriveAPI(brg, "rotZ").GetDampingAttr().Set(P.BEARING_DRAG/.5)   # 0.75 N m at 0.5 deg/s
        j = UsdPhysics.Joint(brg)
        for dof in ("transX", "transY"):
            limit(j, dof, 1., -1.)                                                  # preloaded: no radial play
    susp = stage.GetPrimAtPath(f"{ROOT}/{name}/Suspension")
    if susp:
        d = UsdPhysics.DriveAPI(susp, "transZ")
        d.GetStiffnessAttr().Set(P.WHEEL_RATE)
        d.GetTargetPositionAttr().Set(-P.DROOP_PRELOAD/P.WHEEL_RATE)


def _wheel(stage, station, M, V):
    """Keep the cell's CAD pad triangles; add the hub-side bore chamfer, our alloy friction and contact offset."""
    wheel = stage.GetPrimAtPath(station.wheel)
    ch, rb = P.BORE_CHAMFER, P.BORE/2
    # The CAD triangles have 72 points on the 67.1 mm bore. With the points on the circle the chords sit 0.03 mm
    # inside it and leave 0.06 of the 0.09 mm radial pilot clearance (the bore jammed on the pilot at 9 mm), so the
    # points are moved out until the chords lie on the bore circle (vertices +0.03 mm). A ring of 144 thin sectors
    # (chords on the circle) was tried instead: PhysX gave 1e5 N contact impulses between the 2.5 deg sectors and
    # the pilot and pushed a released wheel 62 mm into the hub (fastB3), so it is not used.
    angles = set()
    for child in wheel.GetChildren():
        if child.GetName().startswith("Web_") and child.IsA(UsdGeom.Mesh):
            for q in UsdGeom.Mesh(child).GetPointsAttr().Get():
                if abs(np.hypot(q[0], q[1])-rb) < 2e-5:
                    angles.add(round(float(np.arctan2(q[1], q[0])), 5))
    n_bore = max(len(angles), 3)
    rb_v = rb/np.cos(np.pi/n_bore)
    for child in list(wheel.GetChildren()):
        name = child.GetName()
        if not name.startswith("Web_") or not child.IsA(UsdGeom.Mesh):
            continue
        pts = UsdGeom.Mesh(child).GetPointsAttr().Get()
        n = len(pts)//2
        tri = [(float(p[0]), float(p[1])) for p in pts[:n]]
        child.SetActive(False)
        on_bore = [abs(np.hypot(x, y)-rb) < 2e-5 for x, y in tri]
        tri = [((x*rb_v/np.hypot(x, y), y*rb_v/np.hypot(x, y)) if f else (x, y)) for (x, y), f in zip(tri, on_bore)]
        z0 = P.OFFSET
        if any(on_bore):
            def out(o):                                    # bore vertices pushed out by o (other vertices stay)
                return [((x*(rb_v+o)/np.hypot(x, y), y*(rb_v+o)/np.hypot(x, y)) if f else (x, y))
                        for (x, y), f in zip(tri, on_bore)]
            # 모따기 1.5×45°. 모깎기(3단 조각)는 2026-12-01 20회 중 7회 안착 전에 멈춰(bench K_fil) 쓰지 않는다
            p = prism(stage, station.wheel+f"/{name}MSCh", [(x, y, P.OFFSET) for x, y in out(ch)],
                      [(x, y, P.OFFSET+ch) for x, y in tri], phys=M["alloy"], offset=P.PAD_CONTACT_OFFSET)
            UsdGeom.Imageable(p).CreatePurposeAttr("guide")
            z0 = P.OFFSET+ch
        p = extrude(stage, station.wheel+f"/{name}MS", tri, z0, P.OFFSET+P.WEB_T, phys=M["alloy"],
                    offset=P.PAD_CONTACT_OFFSET)
        UsdGeom.Imageable(p).CreatePurposeAttr("guide")
    for body in (station.wheel, station.tire):          # push-out speed cap (params.WHEEL_MAX_DEPEN)
        PhysxSchema.PhysxRigidBodyAPI.Apply(stage.GetPrimAtPath(body)).CreateMaxDepenetrationVelocityAttr(P.WHEEL_MAX_DEPEN)
    # ring tire on its sidewall springs (cell joint, our rates)
    mount = stage.GetPrimAtPath(station.tire+"Mount")
    if mount:
        z = P.TIRE_ZETA
        r_i, r_o = P.RIM_R, P.TIRE_R
        I_ax = (r_i**2+r_o**2)/2*P.TIRE_MASS
        for dof, k in (("transX", P.TIRE_K_RADIAL), ("transY", P.TIRE_K_RADIAL), ("transZ", P.TIRE_K_LAT)):
            d = UsdPhysics.DriveAPI(mount, dof)
            d.GetStiffnessAttr().Set(k)
            d.GetDampingAttr().Set(2*z*np.sqrt(k*P.TIRE_MASS))
        for dof, k, inertia in (("rotZ", P.TIRE_K_TORSION, I_ax), ("rotX", P.TIRE_K_TILT, I_ax/2),
                                ("rotY", P.TIRE_K_TILT, I_ax/2)):
            d = UsdPhysics.DriveAPI(mount, dof)
            d.GetStiffnessAttr().Set(per_deg(k))
            d.GetDampingAttr().Set(per_deg(2*z*np.sqrt(k*inertia)))


def install(stage, stations, base_x, base_y, arms=True):
    """Mount physics of wheel_mount_sim into the live cell. Returns {side label: paths} of the mount arms."""
    root = ROOT+"/MountSim"
    UsdGeom.Scope.Define(stage, root)
    M, V = _materials(stage, root)
    for station in stations:
        _hub(stage, station, M, V)
        _wheel(stage, station, M, V)
    out = {}
    if not arms:
        return out
    if not S.ROBOT_USD.exists():
        raise FileNotFoundError(f"{S.ROBOT_USD} missing: run wheel_mount_sim/tools/fetch_assets.sh")
    for side, label in ((1, "Left"), (-1, "Right")):
        # The cell turns its arm 180 deg on the left (URDF world2base 0); this USD carries world2base -90 deg.
        yaw = (180. if side > 0 else 0.)+90.
        prefix = f"{root}/{label}"
        rp = prefix+"/Arm"
        base = np.array([base_x, side*base_y, 0.])
        S.robot(stage, M, V, True, rp=rp, base=base, yaw=yaw, prefix=prefix, q0=PARK)
        visual = stage.GetPrimAtPath(f"/World/Factory/{label}MountRobot")
        if visual:
            visual.SetActive(False)                       # live stage only: the physics arm stands in its place
        out[label] = dict(root=rp, prefix=prefix, side=side, base=base, yaw=yaw,
                          tool=prefix+"/Tool", jaw_slide=prefix+"/JawRSlide")
    return out
