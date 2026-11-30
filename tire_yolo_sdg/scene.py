"""배출구 카메라와 같은 자세로 보는 작은 타이어 장면을 만든다.

Isaac 없이도 pxr로 검사할 수 있도록 `omni`는 import하지 않는다. 실제 캡처는
`tire_yolo_sdg/generate.py`가 이 모듈의 장면에 Replicator annotator만 붙여 수행한다.

카메라 위치·화각의 원천은 셀 장면 생성기(`wheel_cell/build.py`의 `supply_bridge()`)다.
좌표는 공용 `process`·`layout`에서 가져오고, 2 m 위에서 내려다보며 화면 위쪽이
진행 방향(-x)이 되도록 하는 식만 그대로 옮겼다. 렌즈 18 mm도 같은 값이다.
"""
from __future__ import annotations

import math
import sys
from dataclasses import dataclass, asdict
from pathlib import Path

from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdSemantics, UsdShade

REPO = Path(__file__).resolve().parents[1]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from cn7_common.cell import process  # noqa: E402
from cn7_common.cell.layout import LAYOUT  # noqa: E402

# YOLO 클래스 순서. 정상 프레임은 빈 라벨 파일로 둔다(오탐 학습 방지).
CLASSES = ("scratch", "hole", "wrong_material", "deformation")

TIRE_ASSET = REPO / "wheel_cell" / "assets" / "tire_example.usda"
# 림·스포크·센터웹이 포함된 실제 R16 휠 조립체(assets/build_assets.py 결과).
WHEEL_ASSET = REPO / "assets" / "vehicle" / "CN7_Wheel_205-55R16.usd"
WHEEL_VISUALS = "/Wheel_205_55R16/Visuals"
CAMERA_PATH = "/World/TireOutletCam"
CAMERA_FOCAL_LENGTH = 18.0  # wheel_cell/build.py: cam.CreateFocalLengthAttr(18)

BELT_TOP_Z = process.belt_height(LAYOUT.supply_x)      # 2.900 m
OUTLET_X = process.TIRE_OUTLET_X                       # 10.600 m
MOUTH_X = process.TIRE_OUTLET_MOUTH_X                  # 10.200 m
CAMERA_X = (OUTLET_X + MOUTH_X) / 2                    # 10.400 m
BELT_X0 = LAYOUT.supply_x + 0.335                      # build.py: x+.335
BELT_X1 = LAYOUT.supply_x + 1.30                       # build.py: OUTLET_END

TIRE_PATH = "/World/Tire"
NORMAL_ROOT = TIRE_PATH + "/Normal"
DEFORM_ROOT = TIRE_PATH + "/Deformed"
SCRATCH_PATH = TIRE_PATH + "/Scratch"
HOLE_PATH = TIRE_PATH + "/Hole"
WRONG_PATH = TIRE_PATH + "/WrongMaterial"
RIM_PATH = TIRE_PATH + "/Rim"
DOME_PATH = "/World/Fill"
KEY_PATH = "/World/KeyLight"

R_REF = process.CN7_R16.radius
W_REF = process.CN7_R16.width
RIM_R_REF = process.CN7_R16.inner
WHEELS = {f"R{w.inches}": w for w in process.WHEELS}

RUBBER = (.016, .019, .023)
BRUSHED = (.30, .306, .312)
ZINC = (.48, .49, .50)
CONCRETE = (.26, .267, .27)
ALLOY = (.62, .64, .67)
SCRATCH = (.72, .74, .75)
HOLE = (.0, .0, .0)
WRONG = (.84, .18, .42)
RED = (.73, .10, .08)

_SOURCE_MESHES = ("MoldedRubber", "SidewallRibsRight", "SidewallRibsLeft",
                  "PositiveSize", "NegativeSize")
_SOURCE_CACHE = {}


@dataclass
class FrameParams:
    """한 프레임에서 바꾸는 모든 값. metadata.jsonl에 그대로 기록한다."""

    frame: int = 0
    wheel: str = "R16"
    defect: str | None = None
    x: float = CAMERA_X
    y: float = 0.0
    yaw: float = 0.0
    roll: float = 0.0
    pitch: float = 0.0
    defect_angle: float = 0.0
    scratch_radius: float = 0.26
    scratch_length: float = 0.10
    scratch_width: float = 0.009
    hole_radius_pos: float = 0.26
    hole_radius: float = 0.015
    material_span: float = 70.0
    deform_amp: float = 0.008
    deform_phase: float = 0.0
    dome_intensity: float = 260.0
    key_intensity: float = 400.0
    light_rgb: tuple[float, float, float] = (1.0, 1.0, 1.0)
    key_x: float = CAMERA_X
    key_y: float = 0.0

    def as_dict(self):
        return asdict(self)


def _material(stage, name, rgb, roughness=0.75, metallic=0.0):
    path = f"/World/Looks/{name}"
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metallic))
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def _bind(prim, material):
    if prim and material:
        UsdShade.MaterialBindingAPI.Apply(prim.GetPrim()).Bind(material)


def _cube(stage, path, pos, size, material):
    item = UsdGeom.Cube.Define(stage, path)
    item.CreateSizeAttr(1)
    hx, hy, hz = (v / 2 for v in size)
    item.CreateExtentAttr([(-hx, -hy, -hz), (hx, hy, hz)])
    _set_pose(item, pos, scale=size)
    _bind(item, material)
    return item


def _cylinder(stage, path, pos, radius, height, material, axis="Z"):
    item = UsdGeom.Cylinder.Define(stage, path)
    item.CreateRadiusAttr(radius)
    item.CreateHeightAttr(height)
    item.CreateAxisAttr(axis)
    extent = tuple(height / 2 if d == axis else radius for d in "XYZ")
    item.CreateExtentAttr([tuple(-v for v in extent), extent])
    _set_pose(item, pos)
    _bind(item, material)
    return item


def _mesh(stage, path, points, counts, indices, material, double=True, normals=None):
    item = UsdGeom.Mesh.Define(stage, path)
    item.CreatePointsAttr([Gf.Vec3f(p) for p in points])
    item.CreateFaceVertexCountsAttr(list(counts))
    item.CreateFaceVertexIndicesAttr(list(indices))
    item.CreateSubdivisionSchemeAttr("none")
    item.CreateDoubleSidedAttr(bool(double))
    item.CreateExtentAttr(UsdGeom.PointBased.ComputeExtent(item.GetPointsAttr().Get()))
    if normals:
        item.CreateNormalsAttr([Gf.Vec3f(n) for n in normals])
    _bind(item, material)
    return item


def _update_points(item, points):
    pts = [Gf.Vec3f(p) for p in points]
    item.GetPointsAttr().Set(pts)
    item.CreateExtentAttr(UsdGeom.PointBased.ComputeExtent(pts))


def _set_pose(prim, translate, rotate_deg=(0.0, 0.0, 0.0), scale=(1.0, 1.0, 1.0)):
    xf = UsdGeom.Xformable(prim)
    ops = {op.GetOpName(): op for op in xf.GetOrderedXformOps()}
    if "xformOp:translate" not in ops:
        xf.AddTranslateOp()
    if "xformOp:rotateXYZ" not in ops:
        xf.AddRotateXYZOp()
    if "xformOp:scale" not in ops:
        xf.AddScaleOp()
    ops = {op.GetOpName(): op for op in xf.GetOrderedXformOps()}
    ops["xformOp:translate"].Set(Gf.Vec3d(*translate))
    ops["xformOp:rotateXYZ"].Set(Gf.Vec3d(*rotate_deg))
    ops["xformOp:scale"].Set(Gf.Vec3d(*scale))


def _visible(prim, value):
    item = UsdGeom.Imageable(prim)
    attr = item.GetVisibilityAttr()
    if not attr:
        attr = item.CreateVisibilityAttr()
    attr.Set(UsdGeom.Tokens.visible if value else UsdGeom.Tokens.invisible)


def _label(prim, name):
    """Isaac 5.1의 LabelsAPI와 Replicator semantics를 함께 붙인다."""
    api = UsdSemantics.LabelsAPI.Apply(prim.GetPrim(), "class")
    api.CreateLabelsAttr().Set([name])
    try:
        import omni.replicator.core.functional as rep_functional
        rep_functional.modify.semantics(prim.GetPrim(), {"class": [name]}, mode="replace")
    except Exception:
        pass  # pxr만 있는 검사 환경에서는 Replicator가 없다.


def _camera(stage):
    cam = UsdGeom.Camera.Define(stage, CAMERA_PATH)
    cam.CreateFocalLengthAttr(CAMERA_FOCAL_LENGTH)
    cam.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(
        Gf.Vec3d(CAMERA_X, 0, BELT_TOP_Z + 2.0),
        Gf.Vec3d(CAMERA_X, 0, BELT_TOP_Z),
        Gf.Vec3d(-1, 0, 0)).GetInverse())
    return cam


def _belt(stage, mats):
    length = BELT_X1 - BELT_X0
    mid = (BELT_X0 + BELT_X1) / 2
    _cube(stage, "/World/OutletBelt/Bed", (mid, 0, BELT_TOP_Z - 0.030),
          (length, 0.670, 0.060), mats["rubber"])
    for sign in (-1, 1):
        _cube(stage, f"/World/OutletBelt/Edge_{sign+1}", (mid, sign * 0.347, BELT_TOP_Z + 0.040),
              (length, 0.040, 0.120), mats["brushed"])
    # 셀 장면의 투과 센서 한 쌍: 실제 영상과 같은 기준점을 남긴다.
    for sign in (-1, 1):
        _cube(stage, f"/World/OutletBelt/OutletSensor_{sign+1}",
              (MOUTH_X, sign * 0.40, BELT_TOP_Z + 0.10), (0.04, 0.04, 0.12), mats["red"])
    _cube(stage, "/World/Backdrop", (CAMERA_X, 0, BELT_TOP_Z - 0.34),
          (2.4, 2.4, 0.02), mats["concrete"])


def _lights(stage):
    dome = UsdLux.DomeLight.Define(stage, DOME_PATH)
    dome.CreateIntensityAttr(260)
    key = UsdLux.RectLight.Define(stage, KEY_PATH)
    key.AddTranslateOp().Set(Gf.Vec3d(CAMERA_X, 0, BELT_TOP_Z + 1.6))
    key.CreateWidthAttr(1.2)
    key.CreateHeightAttr(1.2)
    key.CreateIntensityAttr(400)
    key.CreateColorAttr(Gf.Vec3f(1, 1, 1))
    return dome, key


def _source_wheel():
    """타이어와 림(배럴·센터웹·스포크) 메시를 한 번만 읽어 캐시한다.

    R16 휠 조립체 USD를 쓰므로 이미 Z축이 휠 축이고 R16 기준 크기다.
    `tire_example.usda`에는 림이 없어서 쓸 수 없다.
    """
    if "wheel" in _SOURCE_CACHE:
        return _SOURCE_CACHE["wheel"]
    if not WHEEL_ASSET.is_file():
        raise FileNotFoundError(f"Wheel assembly asset is missing: {WHEEL_ASSET}")
    stage = Usd.Stage.Open(str(WHEEL_ASSET))
    tires = [(name, stage.GetPrimAtPath(f"{WHEEL_VISUALS}/Tire/{name}"))
             for name in _SOURCE_MESHES]
    rims = [stage.GetPrimAtPath(f"{WHEEL_VISUALS}/{name}") for name in
            ("Barrel", "CenterWeb")] + [
                stage.GetPrimAtPath(f"{WHEEL_VISUALS}/Spoke_{i}/Blade_{j}")
                for i in range(5) for j in range(2)]
    if any(p is None or not p.IsA(UsdGeom.Mesh) for _, p in tires):
        raise RuntimeError(f"Unexpected tire mesh layout in {WHEEL_ASSET}")
    if any(p is None or not p.IsA(UsdGeom.Mesh) for p in rims):
        raise RuntimeError(f"Unexpected rim mesh layout in {WHEEL_ASSET}")
    rubber = UsdGeom.Mesh(tires[0][1])
    pts = [[float(v) for v in p] for p in rubber.GetPointsAttr().Get()]
    width = max(p[2] for p in pts) - min(p[2] for p in pts)
    radius = max(math.hypot(p[0], p[1]) for p in pts)
    data = dict(stage=stage, tires=tires, rims=rims, width=width, radius=radius)
    _SOURCE_CACHE["wheel"] = data
    return data


def _reference_matrix():
    """R16 기준 휠 좌표계는 그대로 두고 규격 비율만 맞춘다(변형 메시용)."""
    src = _source_wheel()
    rr = R_REF / src["radius"]
    rw = W_REF / src["width"]
    return Gf.Matrix4d().SetScale(Gf.Vec3d(rr, rr, rw))


def _copy_tire_mesh(stage, path, name, matrix, material, deform=None):
    src = _source_wheel()
    prim = dict(src["tires"])[name]
    old = UsdGeom.Mesh(prim)
    points, normals = [], []
    normal_matrix = matrix.GetInverse().GetTranspose()
    for p in old.GetPointsAttr().Get():
        v = matrix.Transform(Gf.Vec3d(p))
        if deform:
            v = deform(v)
        points.append(v)
    for n in old.GetNormalsAttr().Get() or []:
        normals.append(normal_matrix.TransformDir(Gf.Vec3d(n)).GetNormalized())
    return _mesh(stage, path, points, old.GetFaceVertexCountsAttr().Get(),
                 old.GetFaceVertexIndicesAttr().Get(), material,
                 bool(old.GetDoubleSidedAttr().Get()), normals)


def _copy_rim(stage, root, material):
    """셀 휠의 배럴·센터웹·스포크를 그대로 옮긴다(원판 하나가 아닌 실제 림)."""
    src = _source_wheel()
    for index, prim in enumerate(src["rims"]):
        old = UsdGeom.Mesh(prim)
        _mesh(stage, f"{root}/Part_{index:02d}", old.GetPointsAttr().Get(),
              old.GetFaceVertexCountsAttr().Get(), old.GetFaceVertexIndicesAttr().Get(),
              material, bool(old.GetDoubleSidedAttr().Get()),
              old.GetNormalsAttr().Get() or None)


def _deform(amp, angle_deg, phase):
    """불량 각도 주변만 부풀린다(변형 메시)."""
    a0 = math.radians(angle_deg)
    width = 0.45

    def apply(v):
        r = math.hypot(v.x, v.y)
        if r < 1e-6:
            return v
        a = math.atan2(v.y, v.x)
        d = math.atan2(math.sin(a - a0), math.cos(a - a0))
        factor = math.exp(-((d / width) ** 2))
        nr = r + amp * factor * math.cos(3.0 * d + phase)
        return Gf.Vec3d(v.x * nr / r, v.y * nr / r, v.z)

    return apply


def _sector_points(a0_deg, span_deg, r0, r1, z, segments=16):
    pts = []
    for i in range(segments + 1):
        a = math.radians(a0_deg + span_deg * i / segments)
        pts.append((r0 * math.cos(a), r0 * math.sin(a), z))
        pts.append((r1 * math.cos(a), r1 * math.sin(a), z))
    counts = [4] * segments
    indices = [2 * i + k for i in range(segments) for k in (0, 1, 3, 2)]
    return pts, counts, indices


def build_scene(stage=None):
    """작은 배출 벨트 + 타이어 + 조명 + 카메라를 만들고 stage를 돌려준다."""
    stage = stage or Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.Xform.Define(stage, "/World")
    UsdGeom.Scope.Define(stage, "/World/Looks")
    mats = {
        "rubber": _material(stage, "Rubber", RUBBER, 0.78),
        "brushed": _material(stage, "Brushed", BRUSHED, 0.55, 0.4),
        "zinc": _material(stage, "Zinc", ZINC, 0.45, 0.6),
        "concrete": _material(stage, "Concrete", CONCRETE, 0.52),
        "alloy": _material(stage, "Alloy", ALLOY, 0.28, 0.88),
        "scratch": _material(stage, "Scratch", SCRATCH, 0.65),
        "hole": _material(stage, "Hole", HOLE, 0.95),
        "wrong": _material(stage, "Wrong", WRONG, 0.35),
        "red": _material(stage, "Red", RED, 0.50),
    }
    _belt(stage, mats)
    _camera(stage)
    _lights(stage)

    matrix = _reference_matrix()
    for name in _SOURCE_MESHES:
        _copy_tire_mesh(stage, f"{NORMAL_ROOT}/{name}", name, matrix, mats["rubber"])
        deform = _deform(0.010, 0.0, 0.0)
        prim = _copy_tire_mesh(stage, f"{DEFORM_ROOT}/{name}", name, matrix, mats["rubber"], deform)
        if name == "MoldedRubber":
            _label(prim, "deformation")  # 스크래치·구멍처럼 박스가 필요한 메시 하나만 라벨

    top_z = W_REF / 2
    _copy_rim(stage, RIM_PATH, mats["alloy"])

    scratch = _cube(stage, SCRATCH_PATH, (0, 0, top_z + 0.001), (0.1, 0.009, 0.002), mats["scratch"])
    hole = _cylinder(stage, HOLE_PATH, (0, 0, top_z + 0.002), 0.02, 0.004, mats["hole"])
    pts, counts, indices = _sector_points(0, 70, RIM_R_REF * 0.28, RIM_R_REF * 0.96, top_z + 0.007)
    wrong = _mesh(stage, WRONG_PATH, pts, counts, indices, mats["wrong"])
    for prim, name in ((scratch, "scratch"), (hole, "hole"), (wrong, "wrong_material")):
        _label(prim, name)

    tire = UsdGeom.Xform.Define(stage, TIRE_PATH)
    _set_pose(tire, (CAMERA_X, 0, BELT_TOP_Z + W_REF / 2))
    apply_frame(stage, FrameParams())  # 정상 1장 상태로 초기화
    return stage


def apply_frame(stage, p: FrameParams):
    """프레임 파라미터를 USD에 반영한다(물리 스텝 없이 곧바로 렌더)."""
    wheel = WHEELS[p.wheel]
    sx = sy = wheel.radius / R_REF
    sz = wheel.width / W_REF
    top_z = W_REF / 2
    _set_pose(stage.GetPrimAtPath(TIRE_PATH),
              (p.x, p.y, BELT_TOP_Z + wheel.width / 2 + 0.004),
              (p.roll, p.pitch, p.yaw), (sx, sy, sz))
    for path in (SCRATCH_PATH, HOLE_PATH, WRONG_PATH):
        _visible(stage.GetPrimAtPath(path), False)
    _visible(stage.GetPrimAtPath(DEFORM_ROOT), p.defect == "deformation")
    _visible(stage.GetPrimAtPath(NORMAL_ROOT), p.defect != "deformation")

    angle = math.radians(p.defect_angle)
    if p.defect == "scratch":
        r = p.scratch_radius
        _set_pose(stage.GetPrimAtPath(SCRATCH_PATH),
                  (r * math.cos(angle), r * math.sin(angle), top_z + 0.001),
                  (0, 0, math.degrees(angle) + 90),
                  (p.scratch_length, p.scratch_width, 0.002))
        _visible(stage.GetPrimAtPath(SCRATCH_PATH), True)
    elif p.defect == "hole":
        r = p.hole_radius_pos
        scale = p.hole_radius / 0.02
        _set_pose(stage.GetPrimAtPath(HOLE_PATH),
                  (r * math.cos(angle), r * math.sin(angle), top_z + 0.002),
                  scale=(scale, scale, 1))
        _visible(stage.GetPrimAtPath(HOLE_PATH), True)
    elif p.defect == "wrong_material":
        pts, counts, indices = _sector_points(
            p.defect_angle, p.material_span, RIM_R_REF * 0.28, RIM_R_REF * 0.96, top_z + 0.007)
        item = UsdGeom.Mesh(stage.GetPrimAtPath(WRONG_PATH))
        _update_points(item, pts)
        item.GetFaceVertexCountsAttr().Set(counts)
        item.GetFaceVertexIndicesAttr().Set(indices)
        _visible(stage.GetPrimAtPath(WRONG_PATH), True)
    elif p.defect == "deformation":
        deform = _deform(p.deform_amp, p.defect_angle, p.deform_phase)
        matrix = _reference_matrix()
        src = dict(_source_wheel()["tires"])["MoldedRubber"]
        old = UsdGeom.Mesh(src)
        points = [deform(matrix.Transform(Gf.Vec3d(v))) for v in old.GetPointsAttr().Get()]
        _update_points(UsdGeom.Mesh(stage.GetPrimAtPath(f"{DEFORM_ROOT}/MoldedRubber")), points)

    dome = UsdLux.DomeLight(stage.GetPrimAtPath(DOME_PATH))
    dome.GetIntensityAttr().Set(float(p.dome_intensity))
    key = UsdLux.RectLight(stage.GetPrimAtPath(KEY_PATH))
    key.GetIntensityAttr().Set(float(p.key_intensity))
    key.GetColorAttr().Set(Gf.Vec3f(*p.light_rgb))
    _set_pose(key, (p.key_x, p.key_y, BELT_TOP_Z + 1.6))
