"""Rebuild the 144 mm tool assets and scene overlay using USD only."""

import sys
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT / "assets"
NUT_ASSET = "CompactFastenNut.usdc"
HEAD_ASSET = "CompactFastenEndEffector.usdc"
# Fastening-arm joint drives (acceleration type, degree units, all six joints). The RS080N.usdc
# values (Kp 3500, Kd 130: wn 448 rad/s, zeta 8.3) lagged the commanded flange by ~2 mm, so the
# nuts ran down 0.6 mm off their studs. Kp x4 with zeta 1.5 (wn 896 rad/s) settles a 5 deg step in
# ~37 ms with 3% overshoot and cut the seat error to 0.09 mm in the fasten bench (2026-12-02).
ARM_DRIVE_STIFFNESS = 14000.
ARM_DRIVE_DAMPING = 46.89

sys.path.insert(0, str(ROOT.parent.parent / "scene_build"))
from compact_geometry import NUT_ROTOR_OFFSET, ROTOR_Z, TOOL_LENGTH, nut, socket
from fitment import BOLT_CENTERS
from sim_util import mass_properties, tensor_properties


def copy_layer(source, destination):
    layer = Sdf.Layer.FindOrOpen(str(source))
    if not layer or not layer.Export(str(destination)):
        raise RuntimeError(f"Could not copy {source} to {destination}")


def save_layer(layer):
    if not layer.Save():
        raise RuntimeError(f"Could not save {layer.identifier}")


def build_nut():
    old_nut = ASSETS / "FastenNut.usda"
    new_nut = ASSETS / NUT_ASSET
    copy_layer(old_nut, new_nut)
    stage = Usd.Stage.Open(str(new_nut))
    for name in ("Hex", "Cone", "InternalThread"):
        stage.RemovePrim("/Nut/Visual/" + name)
    nut(stage, "/Nut/Visual/Hex")
    save_layer(stage.GetRootLayer())


def build_head():
    old_head = ASSETS / "FastenEndEffector.usda"
    new_head = ASSETS / HEAD_ASSET
    copy_layer(old_head, new_head)
    stage = Usd.Stage.Open(str(new_head))
    head = "/FastenEndEffector"
    for i, (x, y) in enumerate(BOLT_CENTERS):
        stage.RemovePrim(f"{head}/link_6/Tool/Housing_{i}")
        axis = f"{head}/Head/Axis_{i}"
        for name, z in (("Rotor", ROTOR_Z), ("Nut", ROTOR_Z + NUT_ROTOR_OFFSET)):
            prim = stage.GetPrimAtPath(f"{axis}/{name}")
            prim.GetAttribute("xformOp:translate").Set(Gf.Vec3d(x, -y, z))
        stage.GetPrimAtPath(axis + "/Nut").GetReferences().SetReferences([
            Sdf.Reference(f"./{NUT_ASSET}", "/Nut"),
        ])
        rotor = stage.GetPrimAtPath(axis + "/Rotor")
        mass_properties(rotor, (0, 0, .010), (2.1e-5, 2.1e-5, 1.4e-5))
        UsdPhysics.RevoluteJoint.Get(stage, axis + "/Bearing").GetLocalPos0Attr().Set(Gf.Vec3f(x, -y, ROTOR_Z))
        UsdPhysics.FixedJoint.Get(stage, axis + "/SocketRetention").GetLocalPos0Attr().Set(Gf.Vec3f(0, 0, NUT_ROTOR_OFFSET))
        stage.RemovePrim(axis + "/Rotor/Socket")
        socket(stage, axis + "/Rotor/Socket")
    save_layer(stage.GetRootLayer())


def build_scene():
    base = Usd.Stage.Open(str(ROOT / "wheel_fasten.usda"))
    layer_path = ROOT / "wheel_fasten_compact.usda"
    layer = Sdf.Layer.FindOrOpen(str(layer_path)) or Sdf.Layer.CreateNew(str(layer_path))
    layer.Clear()
    layer.customLayerData = {"fastenNutAsset": NUT_ASSET}
    layer.subLayerPaths = ["./wheel_fasten.usda"]
    stage = Usd.Stage.Open(layer)
    stage.SetDefaultPrim(stage.GetPrimAtPath("/World"))
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    model = Usd.Stage.Open(str(ASSETS / "RS080N.usdc"))
    link = model.GetPrimAtPath("/RS080N/link_6")
    lo, hi = np.asarray(UsdGeom.Mesh.Get(model, str(link.GetPath()) + "/Housing").GetExtentAttr().Get())
    link_mass = UsdPhysics.MassAPI(link).GetMassAttr().Get()
    size_squared = (hi - lo)**2
    parts = [(link_mass, (lo + hi) / 2,
              link_mass * (size_squared.sum() - size_squared) / 12)]
    for mass, radius, start, end in ((.8, .055, 0., .030), (2., .081, .030, .110)):
        transverse = mass * (3 * radius**2 + (end - start)**2) / 12
        parts.append((mass, np.array([0, 0, (start + end) / 2]),
                      np.array([transverse, transverse, mass * radius**2 / 2])))
    mass = sum(m for m, _, _ in parts)
    center = sum(m * p for m, p, _ in parts) / mass
    tensor = sum(np.diag(d) + m * (np.dot(p-center, p-center)*np.eye(3) - np.outer(p-center, p-center))
                 for m, p, d in parts)
    cache = UsdGeom.XformCache()
    for side in ("Left", "Right"):
        path = f"/World/{side}FastenRobot"
        stage.GetPrimAtPath(path).GetReferences().SetReferences([
            Sdf.Reference("./assets/RS080N.usdc", "/RS080N"),
            Sdf.Reference(f"./assets/{HEAD_ASSET}", "/FastenEndEffector"),
        ])
        # Block the historical housing material overs from the base layer.
        for i in range(5):
            stage.OverridePrim(f"{path}/link_6/Tool/Housing_{i}").SetActive(False)
        for i in range(1, 7):
            drive = UsdPhysics.DriveAPI.Apply(stage.OverridePrim(f"{path}/Joints/joint_{i}"), "angular")
            drive.CreateStiffnessAttr().Set(ARM_DRIVE_STIFFNESS)
            drive.CreateDampingAttr().Set(ARM_DRIVE_DAMPING)
        flange = path + "/link_6"
        prim = stage.GetPrimAtPath(flange)
        UsdPhysics.MassAPI(prim).GetMassAttr().Set(mass)
        tensor_properties(prim, center, tensor)
        stage.GetPrimAtPath(flange + "/TCP").GetAttribute("xformOp:translate").Set(Gf.Vec3d(0, 0, TOOL_LENGTH))
        base_frame = cache.GetLocalToWorldTransform(base.GetPrimAtPath(flange))
        robot_inverse = cache.GetLocalToWorldTransform(base.GetPrimAtPath(path)).GetInverse()
        frame = base_frame * robot_inverse
        for i, (x, y) in enumerate(BOLT_CENTERS):
            axis = f"{path}/Head/Axis_{i}"
            for name, z in (("Rotor", ROTOR_Z), ("Nut", ROTOR_Z + NUT_ROTOR_OFFSET)):
                stage.GetPrimAtPath(f"{axis}/{name}").GetAttribute("xformOp:translate").Set(
                    frame.Transform(Gf.Vec3d(x, -y, z)))
            stage.OverridePrim(axis + "/Nut/Visual/Cone").SetActive(False)
    save_layer(layer)
    layer_path.write_text(layer_path.read_text().rstrip() + "\n")


if __name__ == "__main__":
    build_nut()
    build_head()
    build_scene()
