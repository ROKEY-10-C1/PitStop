"""Photo-eye used by the feed belt end (isaac/cell_runtime/mount/cell_layout.py).

The team's original mid-belt pick zone (S1 slow-down, sprung V-stop, centering arms, lift bars) was removed on
2026-11-30: every scene now ends the belt in the fixed V stop (standalone, isaac/scene/overrides/factory.usda) or the
flat belt (rail cell), both in cell_layout.EndStopZone.

Photo-eyes are PhysX ray casts (a beam that is blocked or not), not simulator ground truth.
"""
from pxr import Gf, UsdGeom


class PhotoEye:
    """Through-beam / diffuse photo-eye: a PhysX ray from the emitter; blocked when it hits
    anything within range other than the listed background prims."""

    def __init__(self, stage, path, origin, direction, length, ignore=()):
        self.origin = Gf.Vec3d(*origin)
        self.direction = Gf.Vec3d(*direction).GetNormalized()
        self.length = length
        self.ignore = tuple(ignore)
        housing = UsdGeom.Cube.Define(stage, path)
        housing.CreateSizeAttr(1.)
        housing.AddTranslateOp().Set(self.origin - self.direction*.03)
        housing.AddScaleOp().Set(Gf.Vec3d(.04, .04, .04))
        housing.CreateDisplayColorAttr([(.95, .75, .10)])
        beam = UsdGeom.BasisCurves.Define(stage, path+"_Beam")
        beam.CreateTypeAttr("linear")
        beam.CreatePointsAttr([Gf.Vec3f(self.origin), Gf.Vec3f(self.origin+self.direction*length)])
        beam.CreateCurveVertexCountsAttr([2])
        beam.CreateWidthsAttr([.002])
        beam.CreateDisplayColorAttr([(1., .2, .1)])
        self.blocked = False

    def read(self):
        from omni.physx import get_physx_scene_query_interface
        hit = get_physx_scene_query_interface().raycast_closest(
            tuple(self.origin), tuple(self.direction), self.length)
        what = str(hit.get("rigidBody") or hit.get("collision") or "")
        self.blocked = bool(hit.get("hit")) and not what.startswith(self.ignore)
        return self.blocked


