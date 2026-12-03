"""통합 셀 체결 로봇 손목 D455 고정구(브래킷·카메라) 준비 — isaac/cell_runtime/fasten/vision_fasten.py가 쓴다."""

from pathlib import Path

import numpy as np

from control.cell.fitment import WHEELBASE, half_track
from control.cell.layout import LAYOUT
from control.fasten.config import (
    CAMERA_HEIGHT_M, DEFAULT_OBSERVATION_DISTANCE, HUB_TO_STUD_CENTER, OBSERVATION_TOOL_STAND_OFF_M, VISION_RESOLUTION,
)

HERE = Path(__file__).resolve().parents[2] / "isaac" / "data" / "fasten"
CAMERA_ASSET = HERE / "assets/RealSense_D455.usd"
WORLD_UP = np.array([0., 0., 1.])


def add_bracket(stage, flange, body):
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    receiver = body.GetChild("quick_changer_7")
    if not receiver:
        raise RuntimeError("Missing D455 mounting plate")
    bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    bounds = bbox.ComputeRelativeBound(receiver, flange).ComputeAlignedRange()
    x, y, _ = bounds.GetMidpoint()
    radius = np.hypot(x, y)
    back = bounds.GetMin()[2] - .008
    # Extrude a single L-shaped section from the flange adapter to the D455 receiver.
    profile = [(.044, .006), (radius - .018, .006), (radius - .018, back),
               (radius + .018, back), (radius + .018, .024), (.044, .024)]
    radial = np.array([x, y, 0.]) / radius
    tangent = np.cross(WORLD_UP, radial)
    points = [Gf.Vec3f(*(r * radial + t * tangent + z * WORLD_UP))
              for t in (-.018, .018) for r, z in profile]
    # Split the concave profile into two quads on each end.
    faces = [(0, 1, 4, 5), (1, 2, 3, 4), (11, 10, 7, 6), (10, 9, 8, 7)]
    faces += [(i, i + 6, (i + 1) % 6 + 6, (i + 1) % 6) for i in range(6)]
    mesh = UsdGeom.Mesh.Define(stage, flange.GetPath().AppendChild("D455WristBracket"))
    mesh.CreatePointsAttr(points)
    mesh.CreateFaceVertexCountsAttr([4] * len(faces))
    mesh.CreateFaceVertexIndicesAttr([index for face in faces for index in face])
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateDoubleSidedAttr(True)
    mesh.CreateDisplayColorAttr([Gf.Vec3f(.20, .22, .25)])
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("convexHull")
    return mesh.GetPrim()


def setup_observation(task):
    from pxr import Gf, Usd, UsdGeom, UsdPhysics
    from cell_runtime.fasten.fastening import phase_zero_rotation

    stage = task.stage
    flange = task.prim(task.flange)
    cache = UsdGeom.XformCache()
    tcp = cache.ComputeRelativeTransform(task.prim(task.tcp), flange)[0]
    rotation = phase_zero_rotation(task.side)
    outward = np.array([0., float(task.side), 0.])
    axle_x = WHEELBASE / 2 if task.corner.startswith("F") else -WHEELBASE / 2
    nominal_hub = Gf.Vec3d(LAYOUT.dock_x + axle_x, task.side * half_track(axle_x), LAYOUT.work_hub_z)
    # The fixture root accounts for clone placement. The live AMR and hub are not inputs.
    root = cache.GetLocalToWorldTransform(task.prim(task.root))
    target = np.asarray(root.Transform(nominal_hub)) + outward * HUB_TO_STUD_CENTER[2]
    position = (target + outward * OBSERVATION_TOOL_STAND_OFF_M
                - rotation @ np.array(tcp.ExtractTranslation()) - WORLD_UP * CAMERA_HEIGHT_M)
    lens_world = target + outward * DEFAULT_OBSERVATION_DISTANCE

    mount = UsdGeom.Xform.Define(stage, flange.GetPath().AppendChild("WristD455Mount"))
    translate = mount.AddTranslateOp()
    roll = np.degrees(np.arctan2(-rotation[2, 0], rotation[2, 1]))
    mount.AddRotateZOp().Set(float(roll))
    body = UsdGeom.Xform.Define(stage, mount.GetPath().AppendChild("D455")).GetPrim()
    body.GetReferences().AddReference(str(CAMERA_ASSET), "/D455")
    camera = UsdGeom.Camera.Get(stage, body.GetPath().AppendChild("ColorOptics"))
    lens = cache.ComputeRelativeTransform(camera.GetPrim(), flange)[0]
    axis = lens.TransformDir(Gf.Vec3d(0., 0., -1.)).GetNormalized()
    entry = tcp.TransformDir(Gf.Vec3d(0., 0., 1.)).GetNormalized()
    if (axis - entry).GetLength() > 1e-6:
        raise RuntimeError("D455 optical axis must match the fastening axis")
    translate.Set(Gf.Vec3d(*(rotation.T @ (lens_world - position) - np.array(lens.ExtractTranslation()))))
    bracket = add_bracket(stage, flange, body)
    bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    bounds = bbox.ComputeUntransformedBound(body).ComputeAlignedRange()
    proxy = UsdGeom.Cube.Define(stage, body.GetPath().AppendChild("CollisionEnvelope"))
    proxy.CreateSizeAttr(1.)
    proxy.AddTranslateOp().Set(bounds.GetMidpoint())
    proxy.AddScaleOp().Set(Gf.Vec3f(bounds.GetSize()))
    proxy.MakeInvisible()
    UsdPhysics.CollisionAPI.Apply(proxy.GetPrim())
    boxes = [bbox.ComputeRelativeBound(prim, flange).ComputeAlignedRange() for prim in (body, bracket)]
    task.wrist_boxes = tuple((np.array(box.GetMidpoint()), np.array(box.GetSize()) / 2) for box in boxes)
    width, height = VISION_RESOLUTION
    camera.GetVerticalApertureAttr().Set(camera.GetHorizontalApertureAttr().Get() * height / width)
    return camera.GetPath(), position, rotation
