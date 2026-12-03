"""배출구 카메라와 같은 자세로 보는 작은 타이어 장면을 만든다.

Isaac 없이도 pxr로 검사할 수 있도록 `omni`는 import하지 않는다. 실제 캡처는
`isaac/tire_station/generate.py`가 이 모듈의 장면에 Replicator annotator만 붙여 수행한다.

카메라 위치·화각의 원천은 셀 장면 생성기(`isaac/scene_build/build.py`의 `supply_bridge()`)다.
좌표는 공용 `process`·`layout`에서 가져오고, 2 m 위에서 내려다보며 화면 위쪽이
진행 방향(-x)이 되도록 하는 식만 그대로 옮겼다. 렌즈 18 mm도 같은 값이다.
"""
from __future__ import annotations

import math
import sys
from collections import defaultdict
from dataclasses import dataclass, asdict
from pathlib import Path

from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdSemantics, UsdShade, Vt

REPO = Path(__file__).resolve().parents[2]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from control.cell import process  # noqa: E402
from control.cell.layout import LAYOUT  # noqa: E402

# YOLO 클래스 순서. 정상 프레임은 빈 라벨 파일로 둔다(오탐 학습 방지).
CLASSES = ("scratch", "hole", "wrong_material", "deformation")

TIRE_ASSET = REPO / "isaac" / "scene_build" / "assets" / "tire_example.usda"
# 림·스포크·센터웹이 포함된 실제 R16 휠 조립체(isaac/assets/build_assets.py 결과).
WHEEL_ASSET = REPO / "isaac" / "assets" / "vehicle" / "CN7_Wheel_205-55R16.usd"
WHEEL_VISUALS = "/Wheel_205_55R16/Visuals"
# CC0(ambientCG Rubber004) 러버 재질. 실사 사진이 아니라 절차적 PBR 텍스처다.
TEXTURE_DIR = Path(__file__).resolve().parent / "assets" / "textures"
RUBBER_COLOR_MAP = TEXTURE_DIR / "rubber_color.jpg"
RUBBER_NORMAL_MAP = TEXTURE_DIR / "rubber_normal.jpg"
RUBBER_ROUGH_MAP = TEXTURE_DIR / "rubber_roughness.jpg"
CAMERA_PATH = "/World/TireOutletCam"
CAMERA_FOCAL_LENGTH = 18.0  # isaac/scene_build/build.py: cam.CreateFocalLengthAttr(18)
# 검사용 확대. 같은 위치에서 초점거리만 늘린다. 1080p에서 x±0.10 m, R17까지 화면 안에 든다.
INSPECT_FOCAL_LENGTH = 23.0

BELT_TOP_Z = process.belt_height(LAYOUT.supply_x)      # 2.900 m
OUTLET_X = process.TIRE_OUTLET_X                       # 11.200 m (2026-12-01: 0.6 m 상류로)
MOUTH_X = process.TIRE_OUTLET_MOUTH_X                  # 10.500 m, 카메라 중심 아래 센서
CAMERA_X = process.TIRE_CAMERA_X                       # 10.500 m (2026-11-30 데이터는 10.400: 벨트 기준 상대 배치는 같다)
BELT_X0 = LAYOUT.supply_x + 0.335                      # build.py: x+.335
BELT_X1 = LAYOUT.supply_x + 1.90                       # build.py: OUTLET_END

TIRE_PATH = "/World/Tire"
NORMAL_ROOT = TIRE_PATH + "/Normal"
DEFORM_ROOT = TIRE_PATH + "/Deformed"
SCRATCH_PATH = TIRE_PATH + "/Scratch"
HOLE_PATH = TIRE_PATH + "/Hole"
WRONG_PATH = TIRE_PATH + "/WrongMaterial"
DEFORM_PATCH_PATH = DEFORM_ROOT + "/DeformPatch"
RIM_PATH = TIRE_PATH + "/Rim"
DOME_PATH = "/World/Fill"
KEY_PATH = "/World/KeyLight"
RIM_LIGHT_PATH = "/World/RimLight"

R_REF = process.CN7_R16.radius
W_REF = process.CN7_R16.width
RIM_R_REF = process.CN7_R16.inner
WHEELS = {f"R{w.inches}": w for w in process.WHEELS}
# 이질 재질은 림 플랜지 바로 바깥 옆면 고무 띠에 둔다(휠 안쪽 금속 위가 아니다).
# 플랜지가 반경 약 0.22 m까지 덮으므로 그 바깥에서 시작한다.
WRONG_R0 = RIM_R_REF * 1.12
WRONG_R1 = RIM_R_REF + (R_REF - RIM_R_REF) * 0.75
# 변형 폭(rad)과 deformation bbox를 만들 패치 반각(rad). 패치 밖 변위는 약 15% 미만이다.
DEFORM_WIDTH = 0.30
DEFORM_LABEL_HALF = DEFORM_WIDTH * 1.4

RUBBER = (.022, .024, .028)
BRUSHED = (.24, .25, .26)
ZINC = (.40, .41, .42)
CONCRETE = (.10, .105, .11)
ALLOY = (.56, .58, .61)
SCRATCH = (.20, .20, .21)     # 벗겨진 안쪽 고무: 표면보다 밝은 회색(은빛 스티커는 아니다)
HOLE = (.003, .003, .003)
WRONG = (.28, .22, .15)       # 이질 고무: 갈색 톤(형광 분홍이 아니다), 검은 고무와 구분될 만큼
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
    deform_amp: float = 0.025
    deform_phase: float = 0.0
    dome_intensity: float = 260.0
    key_intensity: float = 400.0
    light_rgb: tuple[float, float, float] = (1.0, 1.0, 1.0)
    key_x: float = CAMERA_X
    key_y: float = 0.0
    focal_length: float = CAMERA_FOCAL_LENGTH
    rake_azimuth: float = 210.0     # 낮게 비추는 조명의 방위(도, 타이어 중심 기준)
    rake_elevation: float = 20.0    # 벨트 면에서 올려다본 각(도)
    rake_intensity: float = 900.0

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


def _uv_texture(stage, material_path, name, filename, colorspace):
    """UsdUVTexture + PrimvarReader(st) 노드를 붙이고 rgb/r를 반환한다."""
    tex_path = f"{material_path}/{name}"
    tex = UsdShade.Shader.Define(stage, tex_path)
    tex.CreateIdAttr("UsdUVTexture")
    tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(str(filename)))
    tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set(colorspace)
    tex.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
    tex.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("repeat")
    reader = UsdShade.Shader.Define(stage, tex_path + "_UV")
    reader.CreateIdAttr("UsdPrimvarReader_float2")
    reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
    tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(
        reader.ConnectableAPI(), "result")
    return tex


def _textured_material(stage, name, color_map, normal_map, rough_map):
    """CC0 러버 PBR 재질. 색·법선·거칠기 맵을 모두 연결한다."""
    path = f"/World/Looks/{name}"
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    color = _uv_texture(stage, path, "Color", color_map, "sRGB")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(
        color.ConnectableAPI(), "rgb")
    rough = _uv_texture(stage, path, "Rough", rough_map, "raw")
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).ConnectToSource(
        rough.ConnectableAPI(), "r")
    normal = _uv_texture(stage, path, "Normal", normal_map, "raw")
    shader.CreateInput("normal", Sdf.ValueTypeNames.Normal3f).ConnectToSource(
        normal.ConnectableAPI(), "rgb")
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
          (length, 0.670, 0.060), mats["belt"])
    for sign in (-1, 1):
        _cube(stage, f"/World/OutletBelt/Edge_{sign+1}", (mid, sign * 0.347, BELT_TOP_Z + 0.040),
              (length, 0.040, 0.120), mats["brushed"])
    # 셀 장면의 투과 센서 한 쌍: 실제 영상과 같은 기준점을 남긴다.
    for sign in (-1, 1):
        _cube(stage, f"/World/OutletBelt/OutletSensor_{sign+1}",
              (MOUTH_X, sign * 0.40, BELT_TOP_Z + 0.10), (0.04, 0.04, 0.12), mats["red"])
    _cube(stage, "/World/Backdrop", (CAMERA_X, 0, BELT_TOP_Z - 0.34),
          (2.4, 2.4, 0.02), mats["concrete"])


RAKE_DISTANCE = 0.9


def _rake_matrix(cx, cy, azimuth_deg, elevation_deg):
    """타이어 중심(cx, cy)을 향하는 낮은 각도 광원의 변환."""
    az, el = math.radians(azimuth_deg), math.radians(elevation_deg)
    target = Gf.Vec3d(cx, cy, BELT_TOP_Z + 0.2)  # 옆면(윗면) 높이
    eye = target + Gf.Vec3d(RAKE_DISTANCE * math.cos(el) * math.cos(az),
                            RAKE_DISTANCE * math.cos(el) * math.sin(az),
                            RAKE_DISTANCE * math.sin(el))
    return Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1)).GetInverse()


def _lights(stage):
    dome = UsdLux.DomeLight.Define(stage, DOME_PATH)
    dome.CreateIntensityAttr(260)
    key = UsdLux.RectLight.Define(stage, KEY_PATH)
    key.AddTranslateOp().Set(Gf.Vec3d(CAMERA_X, 0, BELT_TOP_Z + 1.6))
    key.CreateWidthAttr(1.2)
    key.CreateHeightAttr(1.2)
    key.CreateIntensityAttr(400)
    key.CreateColorAttr(Gf.Vec3f(1, 1, 1))
    # 흠집·구멍의 그림자와 반사가 살도록 낮은 각도로 비추는 광원(검사 설비의 사광 조명).
    # 위치·세기는 apply_frame이 프레임마다 바꾼다.
    rim = UsdLux.RectLight.Define(stage, RIM_LIGHT_PATH)
    rim.AddTransformOp().Set(_rake_matrix(CAMERA_X, 0.0, 210.0, 20.0))
    rim.CreateWidthAttr(0.5)
    rim.CreateHeightAttr(0.12)
    rim.CreateIntensityAttr(900)
    rim.CreateColorAttr(Gf.Vec3f(1.0, 0.96, 0.90))
    return dome, key, rim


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
    item = _mesh(stage, path, points, old.GetFaceVertexCountsAttr().Get(),
                 old.GetFaceVertexIndicesAttr().Get(), material,
                 bool(old.GetDoubleSidedAttr().Get()), normals)
    _set_uv(item, points)
    return item


def _set_uv(item, points):
    """원본 메시에 UV가 없어 위에서 내려다보는 평면 투영으로 st를 만든다.

    카메라가 옆면을 보므로 이 투영이 트레드보다 옆면에 잘 맞는다.
    """
    uvs = [Gf.Vec2f(float(v[0]) / (2 * R_REF) + 0.5,
                     float(v[1]) / (2 * R_REF) + 0.5) for v in points]
    pv = UsdGeom.PrimvarsAPI(item.GetPrim()).CreatePrimvar(
        "st", Sdf.ValueTypeNames.Float2Array, UsdGeom.Tokens.vertex)
    pv.Set(uvs)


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
    """불량 각도 주변만 바깥(+) 또는 안쪽(-)으로 밀고 윗면을 눌러 찌그러뜨린다.

    위에서 보는 카메라에 윤곽 돌출과 옆면 음영 변화가 함께 보이도록 한다.
    """
    a0 = math.radians(angle_deg)
    width = DEFORM_WIDTH
    half_w = W_REF / 2

    def apply(v):
        # Isaac 내장 pxr의 Vec3d는 .x/.y/.z가 없는빌드가 있어 인덱스로 읽는다.
        vx, vy, vz = v[0], v[1], v[2]
        r = math.hypot(vx, vy)
        if r < 1e-6:
            return v
        a = math.atan2(vy, vx)
        d = math.atan2(math.sin(a - a0), math.cos(a - a0))
        factor = math.exp(-((d / width) ** 2))
        nr = r + amp * factor * (0.75 + 0.25 * math.cos(2.0 * d + phase))
        nz = vz - 0.6 * abs(amp) * factor * max(vz, 0.0) / half_w
        return Gf.Vec3d(vx * nr / r, vy * nr / r, nz)

    return apply


_SURFACE_TRIS = None
_SURFACE_RANGE = None      # 삼각형별 (최소, 최대) 반경
# 결함이 올라탈 수 있는 윗면 메시(크기 표기 글자는 좁아서 제외).
_SURFACE_MESHES = ("MoldedRubber", "SidewallRibsRight", "SidewallRibsLeft")


def _surface_tris():
    """윗면(z>0) 삼각형을 (N,3,3) 배열로 만든다. 기준 R16 좌표."""
    global _SURFACE_TRIS
    if _SURFACE_TRIS is None:
        import numpy as np

        matrix = _reference_matrix()
        tris = []
        for name, prim in _source_wheel()["tires"]:
            if name not in _SURFACE_MESHES:
                continue
            mesh = UsdGeom.Mesh(prim)
            pts = [matrix.Transform(Gf.Vec3d(v)) for v in mesh.GetPointsAttr().Get()]
            pts = np.array([[v[0], v[1], v[2]] for v in pts])
            cursor = 0
            indices = list(mesh.GetFaceVertexIndicesAttr().Get())
            for n in mesh.GetFaceVertexCountsAttr().Get():
                face = indices[cursor:cursor + n]
                cursor += n
                for k in range(1, n - 1):
                    tris.append((face[0], face[k], face[k + 1]))
            arr = pts[np.array(tris)]
            tris = []
            keep = arr[:, :, 2].min(axis=1) > 0.0
            _SURFACE_TRIS = arr[keep] if _SURFACE_TRIS is None else np.concatenate(
                (_SURFACE_TRIS, arr[keep]))
    return _SURFACE_TRIS


def _surface_z(x, y):
    """(x, y)에서 위로 쏜 수직 광선이 만나는 가장 높은 타이어 윗면 z.

    옆면 메시는 반경 방향으로 성겨서 반경별 꼭짓점 최댓값으로는 면 사이 높이를 못 맞춘다
    (안쪽 공동 벽 꼭짓점이 섞여 결함이 고무 속에 묻혔다). 실제 삼각형과 교차시킨다.
    """
    import numpy as np

    tri = _surface_tris()
    # 반경이 맞는 삼각형만 먼저 고른다(71k개 전부 교차 검사하면 점 하나에 약 8 ms).
    global _SURFACE_RANGE
    if _SURFACE_RANGE is None:
        rr = np.hypot(tri[:, :, 0], tri[:, :, 1])
        _SURFACE_RANGE = (rr.min(axis=1) - 1e-6, rr.max(axis=1) + 1e-6)
    radius = math.hypot(x, y)
    tri = tri[(_SURFACE_RANGE[0] <= radius) & (_SURFACE_RANGE[1] >= radius)]
    if len(tri) == 0:
        tri = _surface_tris()
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    v0x, v0y = c[:, 0] - a[:, 0], c[:, 1] - a[:, 1]
    v1x, v1y = b[:, 0] - a[:, 0], b[:, 1] - a[:, 1]
    v2x, v2y = x - a[:, 0], y - a[:, 1]
    den = v0x * v1y - v1x * v0y
    ok = np.abs(den) > 1e-14
    den = np.where(ok, den, 1.0)
    u = (v2x * v1y - v1x * v2y) / den
    v = (v0x * v2y - v2x * v0y) / den
    hit = ok & (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9)
    if not hit.any():
        # 메시 틈(극히 드묾)은 가장 가까운 꼭짓점 높이로 메운다.
        pts = tri.reshape(-1, 3)
        i = np.argmin((pts[:, 0] - x) ** 2 + (pts[:, 1] - y) ** 2)
        return float(pts[i, 2])
    z = a[:, 2] + u * (c[:, 2] - a[:, 2]) + v * (b[:, 2] - a[:, 2])
    return float(z[hit].max())


def _deformed_tire(name, amp, angle_deg, phase):
    """변형된 타이어 메시 점과 면(기준 R16 좌표)."""
    deform = _deform(amp, angle_deg, phase)
    matrix = _reference_matrix()
    old = UsdGeom.Mesh(dict(_source_wheel()["tires"])[name])
    points = [deform(matrix.Transform(Gf.Vec3d(v))) for v in old.GetPointsAttr().Get()]
    return points, list(old.GetFaceVertexCountsAttr().Get()), list(old.GetFaceVertexIndicesAttr().Get())


def _split_deform_patch(points, counts, indices, angle_deg):
    """불량 각도 주변 면만 떼어 라벨 패치로 만든다.

    deformation bbox가 타이어 전체가 아니라 찌그러진 구간만 감싸도록 한다.
    반환: (본체 counts, 본체 indices), (패치 points, counts, indices)
    """
    a0 = math.radians(angle_deg)
    main_c, main_i, patch_c, patch_raw = [], [], [], []
    cursor = 0
    for n in counts:
        face = indices[cursor:cursor + n]
        cursor += n
        cx = sum(points[i][0] for i in face) / n
        cy = sum(points[i][1] for i in face) / n
        a = math.atan2(cy, cx)
        d = abs(math.atan2(math.sin(a - a0), math.cos(a - a0)))
        if d <= DEFORM_LABEL_HALF:
            patch_c.append(n)
            patch_raw.extend(face)
        else:
            main_c.append(n)
            main_i.extend(face)
    remap = {}
    patch_pts = []
    for i in patch_raw:
        if i not in remap:
            remap[i] = len(patch_pts)
            patch_pts.append(points[i])
    return (main_c, main_i), (patch_pts, patch_c, [remap[i] for i in patch_raw])


def _scratch_points(radius, length, width, angle_deg, seed):
    """호를 따라가며 폭이 흔들리는 긁힘 띠(곡면 밀착)."""
    half = length / (2 * radius)
    points, counts, indices = [], [], []
    segments = 14
    for i in range(segments + 1):
        angle = math.radians(angle_deg) - half + 2 * half * i / segments
        jag = 0.62 + 0.38 * abs(math.sin(i * 2.7 + seed))
        for rr in (radius - width * jag / 2, radius + width * jag / 2):
            px, py = rr * math.cos(angle), rr * math.sin(angle)
            points.append((px, py, _surface_z(px, py) + 0.0012))
        if i < segments:
            base = 2 * i
            counts.append(4)
            indices.extend((base, base + 1, base + 3, base + 2))
    return points, counts, indices


def _hole_points(radius, hole_radius, angle_deg, seed):
    """불규칙한 가장자리의 구멍(곡면 밀착)."""
    angle = math.radians(angle_deg)
    cx, cy = radius * math.cos(angle), radius * math.sin(angle)
    points = [(cx, cy, _surface_z(cx, cy) + 0.0015)]
    counts, indices = [], []
    segments = 16
    for i in range(segments):
        a = 2 * math.pi * i / segments
        jag = 0.74 + 0.26 * abs(math.sin(i * 3.1 + seed))
        x, y = cx + hole_radius * jag * math.cos(a), cy + hole_radius * jag * math.sin(a)
        points.append((x, y, _surface_z(x, y) + 0.0010))
    for i in range(segments):
        counts.append(3)
        indices.extend((0, 1 + i, 1 + (i + 1) % segments))
    return points, counts, indices


def _wrong_points(a0_deg, span_deg, r0, r1, seed):
    """이질 재질 부채꼴도 곡면을 따라간다."""
    # 옆면은 반경 방향으로 볼록하다. 안·밖 두 점만 이은 면은 가운데가 고무 속에 묻혀 가장자리 선만 보였다
    # (2026-11-30 run_v2). 반경 방향으로 RINGS칸 나눠 각 점을 표면에 붙인다.
    points, counts, indices = [], [], []
    segments, rings = 24, 8
    cols = rings + 1
    for i in range(segments + 1):
        a = math.radians(a0_deg + span_deg * i / segments)
        inner = r0 * (0.95 + 0.05 * abs(math.sin(i * 1.7 + seed)))
        outer = r1 * (0.95 + 0.05 * abs(math.sin(i * 2.3 + seed + 1)))
        for k in range(cols):
            rr = inner + (outer - inner) * k / rings
            px, py = rr * math.cos(a), rr * math.sin(a)
            points.append((px, py, _surface_z(px, py) + 0.0012))
        if i < segments:
            for k in range(rings):
                base = i * cols + k
                counts.append(4)
                indices.extend((base, base + 1, base + cols + 1, base + cols))
    return points, counts, indices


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
    if all(p.is_file() for p in (RUBBER_COLOR_MAP, RUBBER_NORMAL_MAP, RUBBER_ROUGH_MAP)):
        tire_rubber = _textured_material(
            stage, "TireRubber", RUBBER_COLOR_MAP, RUBBER_NORMAL_MAP, RUBBER_ROUGH_MAP)
    else:
        tire_rubber = _material(stage, "TireRubber", RUBBER, 0.82)
    mats = {
        "rubber": tire_rubber,
        "belt": _material(stage, "BeltRubber", (.055, .058, .062), 0.88),
        "brushed": _material(stage, "Brushed", BRUSHED, 0.55, 0.4),
        "zinc": _material(stage, "Zinc", ZINC, 0.45, 0.6),
        "concrete": _material(stage, "Concrete", CONCRETE, 0.62),
        "alloy": _material(stage, "Alloy", ALLOY, 0.28, 0.88),
        "scratch": _material(stage, "Scratch", SCRATCH, 0.60),
        "hole": _material(stage, "Hole", HOLE, 0.95),
        "wrong": _material(stage, "Wrong", WRONG, 0.30, 0.08),
        "red": _material(stage, "Red", RED, 0.50),
    }
    _belt(stage, mats)
    _camera(stage)
    _lights(stage)

    matrix = _reference_matrix()
    for name in _SOURCE_MESHES:
        _copy_tire_mesh(stage, f"{NORMAL_ROOT}/{name}", name, matrix, mats["rubber"])
        deform = _deform(0.010, 0.0, 0.0)
        _copy_tire_mesh(stage, f"{DEFORM_ROOT}/{name}", name, matrix, mats["rubber"], deform)
    # 변형 본체는 라벨 없이 두고, 찌그러진 구간 패치에만 deformation 라벨을 붙인다.
    src_mesh = UsdGeom.Mesh(dict(_source_wheel()["tires"])["MoldedRubber"])
    patch = _mesh(stage, DEFORM_PATCH_PATH, [(0, 0, 0)], [], [], mats["rubber"],
                  bool(src_mesh.GetDoubleSidedAttr().Get()))
    _label(patch, "deformation")

    _copy_rim(stage, RIM_PATH, mats["alloy"])

    # 초기 상태는 모두 숨김. apply_frame이 곡면을 따라 다시 만든다.
    scratch_pts, scratch_counts, scratch_idx = _scratch_points(0.26, 0.10, 0.009, 0.0, 0.0)
    hole_pts, hole_counts, hole_idx = _hole_points(0.26, 0.02, 0.0, 0.0)
    wrong_pts, wrong_counts, wrong_idx = _wrong_points(0.0, 70.0, WRONG_R0, WRONG_R1, 0.0)
    scratch = _mesh(stage, SCRATCH_PATH, scratch_pts, scratch_counts, scratch_idx, mats["scratch"])
    hole = _mesh(stage, HOLE_PATH, hole_pts, hole_counts, hole_idx, mats["hole"])
    wrong = _mesh(stage, WRONG_PATH, wrong_pts, wrong_counts, wrong_idx, mats["wrong"])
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
    _set_pose(stage.GetPrimAtPath(TIRE_PATH),
              (p.x, p.y, BELT_TOP_Z + wheel.width / 2 + 0.004),
              (p.roll, p.pitch, p.yaw), (sx, sy, sz))
    for path in (SCRATCH_PATH, HOLE_PATH, WRONG_PATH):
        _visible(stage.GetPrimAtPath(path), False)
    # Replicator bbox annotator는 조상 Xform의 visibility를 상속하지 않는 버전이 있어
    # 라벨이 붙은 자식 메시에도 직접 적용한다.
    for root, visible in ((DEFORM_ROOT, p.defect == "deformation"),
                          (NORMAL_ROOT, p.defect != "deformation")):
        parent = stage.GetPrimAtPath(root)
        _visible(parent, visible)
        for child in parent.GetChildren():
            _visible(child, visible)

    if p.defect == "scratch":
        pts, counts, indices = _scratch_points(
            p.scratch_radius, p.scratch_length, p.scratch_width,
            p.defect_angle, p.frame * 0.7)
        item = UsdGeom.Mesh(stage.GetPrimAtPath(SCRATCH_PATH))
        _update_points(item, pts)
        item.GetFaceVertexCountsAttr().Set(counts)
        item.GetFaceVertexIndicesAttr().Set(indices)
        _visible(stage.GetPrimAtPath(SCRATCH_PATH), True)
    elif p.defect == "hole":
        pts, counts, indices = _hole_points(
            p.hole_radius_pos, p.hole_radius, p.defect_angle, p.frame * 1.3)
        item = UsdGeom.Mesh(stage.GetPrimAtPath(HOLE_PATH))
        _update_points(item, pts)
        item.GetFaceVertexCountsAttr().Set(counts)
        item.GetFaceVertexIndicesAttr().Set(indices)
        _visible(stage.GetPrimAtPath(HOLE_PATH), True)
    elif p.defect == "wrong_material":
        pts, counts, indices = _wrong_points(
            p.defect_angle, p.material_span, WRONG_R0, WRONG_R1, p.frame * 0.9)
        item = UsdGeom.Mesh(stage.GetPrimAtPath(WRONG_PATH))
        _update_points(item, pts)
        item.GetFaceVertexCountsAttr().Set(counts)
        item.GetFaceVertexIndicesAttr().Set(indices)
        _visible(stage.GetPrimAtPath(WRONG_PATH), True)
    elif p.defect == "deformation":
        for name in _SOURCE_MESHES:
            points, counts, indices = _deformed_tire(
                name, p.deform_amp, p.defect_angle, p.deform_phase)
            item = UsdGeom.Mesh(stage.GetPrimAtPath(f"{DEFORM_ROOT}/{name}"))
            _update_points(item, points)
            if name != "MoldedRubber":
                continue
            (main_c, main_i), (patch_pts, patch_c, patch_i) = _split_deform_patch(
                points, counts, indices, p.defect_angle)
            item.GetFaceVertexCountsAttr().Set(main_c)
            item.GetFaceVertexIndicesAttr().Set(main_i)
            patch = UsdGeom.Mesh(stage.GetPrimAtPath(DEFORM_PATCH_PATH))
            _update_points(patch, patch_pts)
            patch.GetFaceVertexCountsAttr().Set(patch_c)
            patch.GetFaceVertexIndicesAttr().Set(patch_i)
            _set_uv(patch, patch_pts)

    dome = UsdLux.DomeLight(stage.GetPrimAtPath(DOME_PATH))
    dome.GetIntensityAttr().Set(float(p.dome_intensity))
    key = UsdLux.RectLight(stage.GetPrimAtPath(KEY_PATH))
    key.GetIntensityAttr().Set(float(p.key_intensity))
    key.GetColorAttr().Set(Gf.Vec3f(*p.light_rgb))
    _set_pose(key, (p.key_x, p.key_y, BELT_TOP_Z + 1.6))
    rake = UsdLux.RectLight(stage.GetPrimAtPath(RIM_LIGHT_PATH))
    UsdGeom.Xformable(rake).GetOrderedXformOps()[0].Set(
        _rake_matrix(p.x, p.y, p.rake_azimuth, p.rake_elevation))
    rake.GetIntensityAttr().Set(float(p.rake_intensity))
    UsdGeom.Camera(stage.GetPrimAtPath(CAMERA_PATH)).GetFocalLengthAttr().Set(float(p.focal_length))


# ---------------------------------------------------------------- 라이브 셀 배출구용 결함
def sample_defect(rng, defect=None, frame=0):
    """라이브 배출구 타이어 하나의 결함 모양(generate.make_params와 같은 범위). defect=None이면 종류도 고른다."""
    return FrameParams(
        frame=frame,
        defect=defect or rng.choice(CLASSES),
        defect_angle=rng.uniform(0.0, 360.0),
        scratch_radius=rng.uniform(WRONG_R0 + 0.008, R_REF * 0.95),
        scratch_length=rng.uniform(0.06, 0.14),
        scratch_width=rng.uniform(0.005, 0.014),
        hole_radius_pos=rng.uniform(WRONG_R0 + 0.008, R_REF * 0.95),
        hole_radius=rng.uniform(0.008, 0.025),
        material_span=rng.uniform(45.0, 120.0),
        deform_amp=rng.choice((-1, 1)) * rng.uniform(0.020, 0.045),
        deform_phase=rng.uniform(0.0, 2 * math.pi),
    )


def add_defect(stage, root, p: FrameParams, normal_visual=None):
    """root(타이어 중심, R16 휠 좌표계, 축 Z) 아래에 p.defect 결함을 만든다.

    scratch·hole·wrong_material은 정상 휠 위에 덧붙이는 얇은 메시다. deformation은 찌그러진 타이어와 림을
    새로 만들고 normal_visual(정상 휠 참조 prim 경로)을 숨긴다. 라벨은 붙이지 않는다(판정 노드가 맞힐 정답).
    """
    looks = {
        "scratch": ("OutletDefectScratch", SCRATCH, 0.60, 0.0),
        "hole": ("OutletDefectHole", HOLE, 0.95, 0.0),
        "wrong_material": ("OutletDefectWrong", WRONG, 0.30, 0.08),
    }
    if p.defect == "scratch":
        pts, counts, idx = _scratch_points(p.scratch_radius, p.scratch_length, p.scratch_width,
                                           p.defect_angle, p.frame * 0.7)
    elif p.defect == "hole":
        pts, counts, idx = _hole_points(p.hole_radius_pos, p.hole_radius, p.defect_angle, p.frame * 1.3)
    elif p.defect == "wrong_material":
        pts, counts, idx = _wrong_points(p.defect_angle, p.material_span, WRONG_R0, WRONG_R1, p.frame * 0.9)
    elif p.defect == "deformation":
        rubber = _material(stage, "OutletDefectRubber", RUBBER, 0.82)
        alloy = _material(stage, "OutletDefectAlloy", ALLOY, 0.28, 0.88)
        for name in _SOURCE_MESHES:
            points, counts, idx = _deformed_tire(name, p.deform_amp, p.defect_angle, p.deform_phase)
            _set_uv(_mesh(stage, f"{root}/Deformed/{name}", points, counts, idx, rubber), points)
        _copy_rim(stage, f"{root}/Deformed/Rim", alloy)
        if normal_visual:
            _visible(stage.GetPrimAtPath(normal_visual), False)
        return
    else:
        raise ValueError(f"알 수 없는 결함: {p.defect}")
    name, rgb, rough, metal = looks[p.defect]
    _mesh(stage, f"{root}/Defect", pts, counts, idx, _material(stage, name, rgb, rough, metal))
