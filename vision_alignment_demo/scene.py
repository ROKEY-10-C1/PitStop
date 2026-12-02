"""Assemble a stage from the production robot and selected visual meshes."""

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics
from scipy.spatial.transform import Rotation

from cn7_common.cell.fitment import OFFSET, WEB_THICKNESS
from cn7_common.cell.robot import Arm
from wheel_fasten_sim.config import CAMERA_HEIGHT_M, COUNT, HUB_TO_STUD_CENTER, OBSERVATION_TOOL_STAND_OFF_M, PATTERN
from wheel_fasten_sim.fastening import FastenTask, Pose, author_phase_zero_home, phase_zero_rotation
from wheel_fasten_sim.vision_session import CAMERA_ASSET, add_bracket

from vision_alignment_demo import settings as cfg

SOURCE = CAMERA_ASSET.parent.parent / "wheel_fasten_compact.usda"
ARM_URDF = CAMERA_ASSET.parent / "rs080n.urdf"
CORNER = "/World/Live/FL"
WHEEL_VISUAL = CORNER + "/Wheel/Visual"
HUB_VISUAL = CORNER + "/Hub/Visual"
HUB_PARTS = ("HubFlange", "Pilot")
OUTWARD = np.array([0., 1., 0.])
# FL wheel origin in hub coordinates when pre-assembled (wheel_fasten_compact.usda, no rotation).
MOUNTED_WHEEL_OFFSET = (0., 0., .0003)


def socket_phase_offset(stage):
    bearings = [UsdPhysics.RevoluteJoint.Get(stage, f"{cfg.ROBOT}/Head/Axis_{i}/Bearing")
                for i in range(COUNT)]
    offsets = np.array([list(bearing.GetLocalPos0Attr().Get()) for bearing in bearings])
    radial = offsets[0] - offsets.mean(axis=0)
    return float(np.arctan2(radial[1], radial[0]))


def attach_camera(stage, resolution):
    flange = stage.GetPrimAtPath(cfg.FLANGE)
    rotation = phase_zero_rotation(1)
    mount = UsdGeom.Xform.Define(stage, cfg.FLANGE + "/WristD455Mount")
    translation = mount.AddTranslateOp()
    roll = np.degrees(np.arctan2(-rotation[2, 0], rotation[2, 1]))
    mount.AddRotateZOp().Set(float(roll))
    body = UsdGeom.Xform.Define(stage, str(mount.GetPath()) + "/D455").GetPrim()
    body.GetReferences().AddReference(str(CAMERA_ASSET), "/D455")
    camera = UsdGeom.Camera.Get(stage, str(body.GetPath()) + "/ColorOptics")
    cache = UsdGeom.XformCache()
    authored_lens = cache.ComputeRelativeTransform(camera.GetPrim(), flange)[0]
    tcp = cache.ComputeRelativeTransform(stage.GetPrimAtPath(cfg.FLANGE + "/TCP"), flange)[0]
    # Match the standalone observation mount: the camera and TCP axes are parallel.
    optical_axis = authored_lens.TransformDir(Gf.Vec3d(0., 0., -1.)).GetNormalized()
    tool_axis = tcp.TransformDir(Gf.Vec3d(0., 0., 1.)).GetNormalized()
    if (optical_axis - tool_axis).GetLength() > 1e-6:
        raise RuntimeError("D455 optical axis must be parallel to the tool axis")
    lens_from_tcp_world = (OUTWARD * (cfg.DEFAULT_OBSERVATION_DISTANCE - OBSERVATION_TOOL_STAND_OFF_M)
                           + np.array([0., 0., CAMERA_HEIGHT_M]))
    lens = np.asarray(tcp.ExtractTranslation()) + rotation.T @ lens_from_tcp_world
    translation.Set(Gf.Vec3d(*(lens - np.asarray(authored_lens.ExtractTranslation()))))
    point = lens + cfg.DEFAULT_OBSERVATION_DISTANCE * np.asarray(optical_axis)

    add_bracket(stage, flange, body)
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
    box = bounds.ComputeUntransformedBound(body).ComputeAlignedRange()
    proxy = UsdGeom.Cube.Define(stage, str(body.GetPath()) + "/CollisionEnvelope")
    proxy.CreateSizeAttr(1.)
    proxy.AddTranslateOp().Set(box.GetMidpoint())
    proxy.AddScaleOp().Set(Gf.Vec3f(box.GetSize()))
    proxy.MakeInvisible()
    UsdPhysics.CollisionAPI.Apply(proxy.GetPrim())
    width, height = resolution
    camera.GetVerticalApertureAttr().Set(camera.GetHorizontalApertureAttr().Get() * height / width)
    camera.GetClippingRangeAttr().Set(Gf.Vec2f(.015, 20.))
    return camera, point


def copy_fixture(stage):
    studs = tuple(name for i in range(COUNT) for name in (f"Stud_{i}", f"Thread_{i}"))
    hub_parts = [f"{HUB_VISUAL}/{name}" for name in (*HUB_PARTS, *studs)]
    paths = [cfg.ROBOT, cfg.PHYSICS, "/World/Floor", "/Looks", WHEEL_VISUAL, *hub_parts]
    source = Usd.Stage.OpenMasked(str(SOURCE), Usd.StagePopulationMask(paths))
    source.SetEditTarget(source.GetSessionLayer())
    source.GetPrimAtPath(WHEEL_VISUAL).SetInstanceable(False)
    source.GetPrimAtPath(WHEEL_VISUAL + "/Tire").SetInstanceable(False)
    flat = source.Flatten()
    layer = stage.GetRootLayer()
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    for path in paths[:4]:
        if not Sdf.CopySpec(flat, path, layer, path):
            raise RuntimeError(f"Fixture prim is missing: {path}")
    hub = cfg.TARGETS["hub"]
    tire = cfg.TARGETS["wheel"]
    UsdGeom.Xform.Define(stage, hub)
    UsdGeom.Xform.Define(stage, tire)
    Sdf.CopySpec(flat, WHEEL_VISUAL, layer, tire + "/Wheel")
    Sdf.CopySpec(flat, WHEEL_VISUAL + "/Tire", layer, tire + "/Tire")
    stage.RemovePrim(tire + "/Wheel/Tire")
    for name in HUB_PARTS:
        Sdf.CopySpec(flat, f"{HUB_VISUAL}/{name}", layer, f"{hub}/{name}")
    for i in range(COUNT):
        stud = f"{hub}/Stud_{i}"
        UsdGeom.Xform.Define(stage, stud)
        Sdf.CopySpec(flat, f"{HUB_VISUAL}/Stud_{i}", layer, stud + "/Shank")
        Sdf.CopySpec(flat, f"{HUB_VISUAL}/Thread_{i}", layer, stud + "/Thread")
    for path in cfg.TARGETS.values():
        for prim in Usd.PrimRange(stage.GetPrimAtPath(path)):
            # Preserve visual material links and strip physics opinions from all visual parts.
            for schema in prim.GetAppliedSchemas():
                if schema.startswith(("Physics", "Physx")):
                    prim.RemoveAppliedSchema(schema)
            for prop in prim.GetAuthoredProperties():
                name = prop.GetName()
                if name.startswith(("physics:", "physx", "material:binding:physics")):
                    prim.RemoveProperty(name)
            if prim.IsA(UsdPhysics.Joint):
                raise RuntimeError(f"Unexpected joint in visual assembly: {prim.GetPath()}")


def place_target(prim, feature_height):
    rotation = phase_zero_rotation(1) @ np.diag([1., -1., -1.])
    w, x, y, z = Rotation.from_matrix(rotation).as_quat(scalar_first=True)
    target = UsdGeom.Xformable(prim)
    target.AddTranslateOp().Set(Gf.Vec3d(*(np.array(cfg.START_CENTER) - OUTWARD * feature_height)))
    target.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(w, x, y, z))


def mount_wheel(stage):
    """Copy the wheel under the hub so it moves with every hub pose, as in FASTEN_MODE."""
    hub, tire = cfg.TARGETS["hub"], cfg.TARGETS["wheel"]
    layer = stage.GetRootLayer()
    mounted = UsdGeom.Xform.Define(stage, hub + "/MountedWheel")
    mounted.AddTranslateOp().Set(Gf.Vec3d(*MOUNTED_WHEEL_OFFSET))
    for name in ("Wheel", "Tire"):
        if not Sdf.CopySpec(layer, f"{tire}/{name}", layer, f"{hub}/MountedWheel/{name}"):
            raise RuntimeError(f"Wheel visual is missing: {tire}/{name}")


def set_mode(stage, mode):
    for name, path in cfg.TARGETS.items():
        visibility = UsdGeom.Imageable.Get(stage, path).GetVisibilityAttr()
        visibility.Set(UsdGeom.Tokens.inherited if name == mode else UsdGeom.Tokens.invisible)


def build(stage, mode, resolution, wheel_on_hub=False):
    copy_fixture(stage)
    if wheel_on_hub:
        mount_wheel(stage)
    for name, height in (("hub", HUB_TO_STUD_CENTER[2]), ("wheel", OFFSET + WEB_THICKNESS)):
        place_target(stage.GetPrimAtPath(cfg.TARGETS[name]), height)
    set_mode(stage, mode)

    arm = Arm(ARM_URDF)
    socket_phase = socket_phase_offset(stage)
    camera, view_point = attach_camera(stage, resolution)
    base_matrix = UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath(cfg.ROBOT + "/base_link"))
    base = Pose(np.array(base_matrix.ExtractTranslation()), FastenTask._rotation_matrix(base_matrix))
    rotation = phase_zero_rotation(1)
    flange_goal = np.array(cfg.START_CENTER) - rotation @ view_point
    joints = arm.solve(np.zeros(3), base.rotation.T @ (flange_goal - base.xyz), 1,
                       previous=np.deg2rad(cfg.START_SEED_DEG), fallback=False, rotation=base.rotation.T @ rotation)
    if joints is None:
        raise RuntimeError("Demo starting view is outside the RS080N workspace")
    author_phase_zero_home(stage, cfg.ROBOT, 1, np.rad2deg(joints))
    # HOME reuses the production assembly, including the loaded-tool placement logic.
    # Remove its loose nuts and retention joints for the observation-only demo.
    for i in range(COUNT):
        axis = f"{cfg.ROBOT}/Head/Axis_{i}"
        stage.RemovePrim(axis + "/SocketRetention")
        stage.RemovePrim(axis + "/Nut")
        bearing = stage.GetPrimAtPath(axis + "/Bearing")
        UsdPhysics.DriveAPI(bearing, "angular").GetTargetVelocityAttr().Set(0.)

    UsdLux.DomeLight.Define(stage, "/World/Lighting").CreateIntensityAttr(700.)
    return arm, base, camera, socket_phase, view_point


def reset_hub(stage):
    # Restore the original gizmo transform even if the user added transform ops.
    hub = stage.GetPrimAtPath(cfg.TARGETS["hub"])
    transform = UsdGeom.Xformable(hub)
    transform.ClearXformOpOrder()
    for prop in hub.GetAuthoredProperties():
        if prop.GetName().startswith("xformOp:"):
            hub.RemoveProperty(prop.GetName())
    place_target(hub, HUB_TO_STUD_CENTER[2])


def hub_ground_truth(stage):
    cache = UsdGeom.XformCache()
    path = cfg.TARGETS["hub"]
    hub = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path))
    # The Shank prims sit at the hub origin (their offset is in the mesh points), so use
    # the asset's stud layout: PCD 114.3 mm, stud 0 on hub +X, tips at HUB_TO_STUD_CENTER.
    points = [list(hub.Transform(Gf.Vec3d(*(local + HUB_TO_STUD_CENTER)))) for local in PATTERN]
    return np.array(hub.ExtractTranslation()), FastenTask._rotation_matrix(hub), points


def set_hub_pose(stage, pose):
    # The replay stage has an identity /World transform.
    translate, orient = UsdGeom.Xformable(stage.GetPrimAtPath(cfg.TARGETS["hub"])).GetOrderedXformOps()
    translate.Set(Gf.Vec3d(*pose["xyz_m"]))
    x, y, z, w = pose["quaternion_xyzw"]
    orient.Set(Gf.Quatd(w, x, y, z))
