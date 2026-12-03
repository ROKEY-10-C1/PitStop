from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest
from pxr import Gf, Usd, UsdGeom

REPO = Path(__file__).resolve().parents[3]
for _p in (REPO, REPO / "isaac"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from tire_station import generate, scene  # noqa: E402


def test_camera_matches_outlet_reference():
    stage = scene.build_scene()
    cam = UsdGeom.Camera(stage.GetPrimAtPath(scene.CAMERA_PATH))

    assert cam.GetFocalLengthAttr().Get() == pytest.approx(18.0)

    xform = cam.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    eye = xform.Transform(Gf.Vec3d(0, 0, 0))
    forward = xform.TransformDir(Gf.Vec3d(0, 0, -1))
    up = xform.TransformDir(Gf.Vec3d(0, 1, 0))

    assert (eye.x, eye.y, eye.z) == pytest.approx((10.5, 0.0, 4.9))
    assert (forward.x, forward.y, forward.z) == pytest.approx((0.0, 0.0, -1.0))
    assert (up.x, up.y, up.z) == pytest.approx((-1.0, 0.0, 0.0))


def test_scene_has_labeled_defects_only():
    stage = scene.build_scene()
    labels = {}
    for path, name in ((scene.SCRATCH_PATH, "scratch"), (scene.HOLE_PATH, "hole"),
                       (scene.WRONG_PATH, "wrong_material"),
                       (scene.DEFORM_PATCH_PATH, "deformation")):
        prim = stage.GetPrimAtPath(path)
        assert prim.IsValid(), path
        values = prim.GetAttribute("semantics:labels:class").Get() or []
        labels[name] = [str(v) for v in values]

    assert labels == {name: [name] for name in scene.CLASSES}
    assert scene.CLASSES == ("scratch", "hole", "wrong_material", "deformation")


@pytest.mark.parametrize("defect", [None, *scene.CLASSES])
def test_apply_frame_toggles_defect_visibility(defect):
    stage = scene.build_scene()
    params = scene.FrameParams(frame=3, defect=defect, wheel="R17", defect_angle=42.0)
    scene.apply_frame(stage, params)

    visible = {str(p.GetPath()): p.GetAttribute("visibility").Get()
               for p in stage.Traverse() if p.HasAttribute("visibility")}
    assert visible[str(scene.NORMAL_ROOT)] == (
        "invisible" if defect == "deformation" else "visible")
    assert visible[str(scene.DEFORM_ROOT)] == (
        "visible" if defect == "deformation" else "invisible")

    for path, name in ((scene.SCRATCH_PATH, "scratch"), (scene.HOLE_PATH, "hole"),
                       (scene.WRONG_PATH, "wrong_material")):
        assert visible[str(path)] == ("visible" if defect == name else "invisible")

    tire = UsdGeom.Xform(stage.GetPrimAtPath(scene.TIRE_PATH))
    ops = {op.GetOpName(): op for op in tire.GetOrderedXformOps()}
    assert tuple(ops["xformOp:translate"].Get()) == pytest.approx(
        (params.x, params.y, scene.BELT_TOP_Z + scene.WHEELS["R17"].width / 2 + 0.004))


def test_tire_mesh_has_uv_for_pbr_texture():
    stage = scene.build_scene()
    mesh = UsdGeom.Mesh(stage.GetPrimAtPath(f"{scene.NORMAL_ROOT}/MoldedRubber"))
    uv = UsdGeom.PrimvarsAPI(mesh.GetPrim()).GetPrimvar("st")

    assert uv is not None
    assert len(uv.Get()) == len(mesh.GetPointsAttr().Get())
    assert all(0.0 <= v[0] <= 1.0 and 0.0 <= v[1] <= 1.0 for v in uv.Get())


@pytest.mark.parametrize("defect,path", [
    ("scratch", scene.SCRATCH_PATH),
    ("hole", scene.HOLE_PATH),
    ("wrong_material", scene.WRONG_PATH),
])
def test_defect_hugs_tire_surface(defect, path):
    stage = scene.build_scene()
    params = scene.FrameParams(frame=7, defect=defect, defect_angle=40.0,
                               scratch_radius=0.30, hole_radius_pos=0.29)
    scene.apply_frame(stage, params)

    points = [tuple(float(v) for v in p)
              for p in UsdGeom.Mesh(stage.GetPrimAtPath(path)).GetPointsAttr().Get()]
    offsets = [p[2] - scene._surface_z(p[0], p[1]) for p in points]

    assert offsets
    assert min(offsets) == pytest.approx(0.001, abs=0.001)
    assert max(offsets) == pytest.approx(0.0015, abs=0.001)


def test_deformation_updates_mesh_points():
    stage = scene.build_scene()
    path = f"{scene.DEFORM_ROOT}/MoldedRubber"
    before = list(UsdGeom.Mesh(stage.GetPrimAtPath(path)).GetPointsAttr().Get())

    scene.apply_frame(stage, scene.FrameParams(defect="deformation", deform_amp=0.018,
                                               defect_angle=90.0, deform_phase=0.4))
    after = list(UsdGeom.Mesh(stage.GetPrimAtPath(path)).GetPointsAttr().Get())

    assert len(after) == len(before)
    assert any(math.dist(a, b) > 1e-5 for a, b in zip(before, after))


def test_wrong_material_sits_on_rubber_not_wheel():
    stage = scene.build_scene()
    scene.apply_frame(stage, scene.FrameParams(defect="wrong_material", defect_angle=30.0,
                                               material_span=90.0))
    pts = UsdGeom.Mesh(stage.GetPrimAtPath(scene.WRONG_PATH)).GetPointsAttr().Get()
    radii = [math.hypot(p[0], p[1]) for p in pts]

    assert min(radii) > scene.RIM_R_REF
    assert max(radii) < scene.R_REF


def test_deformation_label_covers_only_patch():
    stage = scene.build_scene()
    scene.apply_frame(stage, scene.FrameParams(defect="deformation", deform_amp=0.03,
                                               defect_angle=120.0))
    patch = UsdGeom.Mesh(stage.GetPrimAtPath(scene.DEFORM_PATCH_PATH))
    body = UsdGeom.Mesh(stage.GetPrimAtPath(f"{scene.DEFORM_ROOT}/MoldedRubber"))
    src = UsdGeom.Mesh(dict(scene._source_wheel()["tires"])["MoldedRubber"])
    pts = patch.GetPointsAttr().Get()
    angles = [math.degrees(math.atan2(p[1], p[0])) for p in pts]

    assert len(patch.GetFaceVertexCountsAttr().Get()) > 0
    assert (len(patch.GetFaceVertexCountsAttr().Get()) + len(body.GetFaceVertexCountsAttr().Get())
            == len(src.GetFaceVertexCountsAttr().Get()))
    span = math.degrees(scene.DEFORM_LABEL_HALF) + 3.0
    assert all(abs((a - 120.0 + 180) % 360 - 180) <= span for a in angles)
    assert scene.UsdSemantics.LabelsAPI(patch.GetPrim(), "class").GetLabelsAttr().Get() == ["deformation"]
    assert not body.GetPrim().HasAPI(scene.UsdSemantics.LabelsAPI)


def test_yolo_boxes_from_replicator_payload():
    raw = {
        "data": [
            {"semanticId": 7, "x_min": 100, "y_min": 200, "x_max": 300, "y_max": 500},
            {"semanticId": 9, "x_min": 640, "y_min": 360, "x_max": 640, "y_max": 500},
        ],
        "info": {"idToLabels": {"7": {"class": "scratch"}, "9": {"class": "hole"}}},
    }
    boxes = generate.yolo_boxes(raw, 1280, 720)

    assert boxes == [(0, pytest.approx(200 / 1280), pytest.approx(350 / 720),
                      pytest.approx(200 / 1280), pytest.approx(300 / 720))]


def test_parse_args_selects_defects_and_sizes():
    args = generate.parse_args(["--frames", "3", "--output", "/tmp/x",
                                "--defects", "scratch, hole", "--sizes", "R16,R17"])
    assert args.frames == 3
    assert args.defect_list == ["scratch", "hole"]
    assert args.size_list == ["R16", "R17"]

    with pytest.raises(SystemExit):
        generate.parse_args(["--output", "/tmp/x", "--defects", "unknown"])


def test_defect_mask_from_semantic_segmentation():
    import numpy as np
    raw = {
        "data": np.array([[0, 2, 3], [4, 2, 0]], dtype=np.uint32),
        "info": {"idToLabels": {"0": {"class": "BACKGROUND"}, "2": {"class": "scratch"},
                                "3": {"class": "hole"}, "4": {"class": "UNLABELLED"}}},
    }
    mask = generate.defect_mask(raw)

    assert mask.tolist() == [[False, True, True], [False, True, False]]
