"""Run FL fastening from a stationary wrist-camera RGB-D observation."""

import argparse
import json
from pathlib import Path
import sys
import traceback
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

from config import DEFAULT_OBSERVATION_DISTANCE, HUB_TO_STUD_CENTER

REPO = Path(__file__).resolve().parents[1]
FASTEN = REPO / "wheel_fasten_sim"
OPTIMIZATION = FASTEN / "optimization"
CAMERA_ASSET = REPO / "assets/tools/RealSense_D455.usd"
NOMINAL_FL_HUB_M = np.array([3.63, .7925, .94])
WORLD_UP = np.array([0., 0., 1.])
OUTWARD = np.array([0., 1., 0.])
CAMERA_HEIGHT_M = .20
OBSERVATION_TOOL_STAND_OFF_M = .18
RESOLUTION = (960, 720)
# Socket 1 is the upper socket in the phase-zero arrangement closest to optimized HOME.
PHASE_ZERO_ROTATION = (np.column_stack((WORLD_UP, np.cross(-OUTWARD, WORLD_UP), -OUTWARD))
                       @ Rotation.from_euler("z", 72., degrees=True).as_matrix())
CAMERA_RADIAL = PHASE_ZERO_ROTATION.T @ WORLD_UP


def phase_error(flange_rotation):
    up = flange_rotation.T @ WORLD_UP
    cross = up[0] * CAMERA_RADIAL[1] - up[1] * CAMERA_RADIAL[0]
    return float(np.degrees(np.arctan2(cross, up[:2] @ CAMERA_RADIAL[:2])))


def phase_zero_home(template, optimized):
    from pxr import Usd, UsdGeom
    from fastening import ASSETS, FastenTask
    from robot import Arm

    stage = Usd.Stage.Open(template)
    base = stage.GetPrimAtPath("/World/LeftFastenRobot/base_link")
    base_rotation = FastenTask._rotation_matrix(UsdGeom.XformCache().GetLocalToWorldTransform(base))
    arm = Arm(ASSETS / "rs080n.urdf")
    joints = np.array(optimized["home_joints_deg"])
    _, flange_rotation, _ = arm.fk(np.zeros(3), np.deg2rad(joints))[-1]
    # J6 changes the roll about the flange axis. Its encoder zero is independent of tool phase.
    joints[-1] -= phase_error(base_rotation @ flange_rotation)
    return joints.tolist()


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


def setup_observation(task, origin):
    from pxr import Gf, Usd, UsdGeom, UsdPhysics
    stage = task.stage
    flange = task.prim(task.flange)
    cache = UsdGeom.XformCache()
    tcp = cache.ComputeRelativeTransform(task.prim(task.tcp), flange)[0]
    rotation = PHASE_ZERO_ROTATION
    target = origin + NOMINAL_FL_HUB_M + OUTWARD * HUB_TO_STUD_CENTER[2]
    position = (target + OUTWARD * OBSERVATION_TOOL_STAND_OFF_M
                - rotation @ np.array(tcp.ExtractTranslation()) - WORLD_UP * CAMERA_HEIGHT_M)
    lens_world = target + OUTWARD * DEFAULT_OBSERVATION_DISTANCE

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
    width, height = RESOLUTION
    camera.GetVerticalApertureAttr().Set(camera.GetHorizontalApertureAttr().Get() * height / width)
    return camera.GetPath(), position, rotation


def queue_direct_observation(controller, position, rotation):
    from pxr import UsdGeom

    task = controller.task
    base = task.get_world_pose(task.robot + "/base_link", UsdGeom.XformCache())
    robot = SimpleNamespace(base=base)
    goal = controller.solve(robot, position, rotation)
    for fraction in np.linspace(0., 1., 101):
        _, flange_rotation, _ = controller.arm.fk(np.zeros(3), controller.q + fraction * (goal - controller.q))[-1]
        if abs(phase_error(base.rotation @ flange_rotation)) > controller.config.pattern_error_deg:
            raise RuntimeError("Direct observation path leaves the phase-zero reference")
    controller.queue_motion(controller.plan_motion(robot, goal, allow_detour=False))
    return np.rad2deg(goal[[3, 5]] - controller.q[[3, 5]]).tolist()


def fixture_front_wheel(task):
    from fastening import FastenController, Pose
    from pxr import UsdGeom, UsdPhysics

    # This standalone FL fixture represents a stationary body and a pre-fitted wheel.
    for path in (task.root + "/Live/CN7", task.hub):
        UsdPhysics.RigidBodyAPI(task.prim(path)).CreateKinematicEnabledAttr(True)
    cache = UsdGeom.XformCache()
    hub, wheel = [cache.GetLocalToWorldTransform(task.prim(path)) for path in (task.hub, task.wheel)]
    task.prefit_joint = FastenController.fixed_joint(
        task.stage, task.root + "/VisionTemporaryFit", task.hub, task.wheel,
        Pose(np.array(hub.ExtractTranslation()), task._rotation_matrix(hub)),
        Pose(np.array(wheel.ExtractTranslation()), task._rotation_matrix(wheel)))
    task.prefit_joint.Set(True)


def unexpected_contacts(task, contacts, state):
    robot = task.robot + "/"
    for a, b, separation in contacts:
        paths = (str(a), str(b))
        moving = [p.startswith(robot) for p in paths]
        if not any(moving):
            continue
        if all(moving):
            accessory = any("WristD455Mount/" in p or "D455WristBracket" in p for p in paths)
            tool = all("/Head/" in p or "/link_6/" in p for p in paths)
            links = [p.split("/link_")[1].split("/")[0] if "/link_" in p else "" for p in paths]
            adjacent = all(i.isdigit() for i in links) and abs(int(links[0]) - int(links[1])) <= 1
            if not accessory and (tool or adjacent) and separation >= -.001:
                continue
        else:
            nut = any(p.startswith(robot + "Head/Axis_") and "/Nut/" in p for p in paths)
            wheel = any(p.startswith(task.root + "/Live/FL/") for p in paths)
            if nut and wheel and state in ("ENGAGE", "RUN_DOWN", "SEAT", "RETRACT", "VERIFY") and separation >= -.001:
                continue
        yield {"pair": paths, "separation_mm": float(1000 * separation)}


def run(app, headless=False):
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.utils.viewports import set_camera_view
    from omni.physx import get_physx_simulation_interface
    from pxr import PhysicsSchemaTools, PhysxSchema, UsdGeom, UsdLux
    from fasten_vision import capture_target, score, start_fastening
    from bench import PHYSICS, FastenTask, TrialController, build_batch, build_template, layout_position

    optimized = json.loads((OPTIMIZATION / "results/optimized_config.json").read_text())
    settle_s = next(sample[0] for sample in optimized["trajectory"] if sample[1] == "APPROACH")
    template, baseline = build_template()
    candidate = dict(baseline, **optimized["candidate"])
    candidate["home_deg"] = phase_zero_home(template, optimized)
    context = omni.usd.get_context()
    context.new_stage()
    stage = context.get_stage()
    root, = build_batch(stage, template, [candidate], baseline)
    task = FastenTask(stage, root=root)
    fixture_front_wheel(task)
    for i, degrees in enumerate(candidate["home_deg"], start=1):
        joint = task.prim(f"{task.robot}/Joints/joint_{i}")
        state = PhysxSchema.JointStateAPI.Apply(joint, "angular")
        state.CreatePositionAttr(degrees)
        state.CreateVelocityAttr(0.)
    camera, position, rotation = setup_observation(task, layout_position(stage, root))
    UsdLux.DomeLight.Define(stage, "/World/PreviewLight").CreateIntensityAttr(700.)
    hz = PhysxSchema.PhysxSceneAPI.Get(stage, PHYSICS).GetTimeStepsPerSecondAttr().Get()
    world = World(physics_dt=1 / hz, rendering_dt=1 / 30, physics_prim_path=PHYSICS, set_defaults=False)
    world.get_physics_context().enable_fabric(False)
    if not headless:
        set_camera_view(eye=[8., 8., 5.], target=[3., 1., 1.])
    world.reset()
    controller = TrialController(task, candidate)
    print(f"HOME {candidate['home_deg']} → OBSERVATION", flush=True)
    interval = max(1, round(hz / 30))
    settle_steps = round(settle_s * hz)
    step = 0
    last = "HOME"
    cycle_started = False
    metrics = {"observation_phase_max_deg": 0.}
    contacts = []

    def check_observation_phase():
        flange = task.get_world_pose(task.flange, UsdGeom.XformCache())
        angle = abs(phase_error(flange.rotation))
        metrics["observation_phase_max_deg"] = max(metrics["observation_phase_max_deg"], angle)
        if angle > controller.config.pattern_error_deg:
            raise RuntimeError(f"Observation phase deviated by {angle:.3f} degrees")

    def contact_report(headers, data):
        for header in headers:
            if header.num_contact_data:
                start = header.contact_data_offset
                contacts.append((PhysicsSchemaTools.intToSdfPath(header.collider0),
                                 PhysicsSchemaTools.intToSdfPath(header.collider1),
                                 min(data[i].separation for i in range(start, start + header.num_contact_data))))

    subscription = get_physx_simulation_interface().subscribe_contact_report_events(contact_report)
    status, reason = "FAILED", "Preview stopped"
    collision = []
    try:
        while app.is_running() and not world.is_stopped():
            if not world.is_playing():
                app.update()
                continue
            if cycle_started:
                state = controller.update(1 / hz)
                if state != last:
                    print(f"{state} {step / hz:.3f}s", flush=True)
                    if state == "RUN_DOWN":
                        metrics["entry_error"] = score(task, "entry")
                    if state == "RETRACT":
                        metrics["seat_error"] = score(task, "seat")
                    last = state
                if state in ("DONE", "FAILED"):
                    status, reason = state, controller.message
                    break
            elif step == settle_steps:
                metrics["observation_j4_j6_travel_deg"] = queue_direct_observation(controller, position, rotation)
            elif step / hz > controller.config.motion_timeout:
                raise RuntimeError("OBSERVATION motion timed out")
            elif step > settle_steps and controller.move(1 / hz):
                check_observation_phase()
                print(f"OBSERVATION {step / hz:.3f}s", flush=True)
                # Capture and estimate at a single physics tick. Only rendering updates here.
                target, metrics["vision_observation"] = capture_target(
                    controller, camera, RESOLUTION, round(step * 1e9 / hz))
                if target is None:
                    raise RuntimeError("RGB-D observation did not reach three-frame agreement")
                metrics["hub_xyz_m"] = target[0].xyz.tolist()
                metrics["selected_turn_deg"] = start_fastening(controller, target)
                cycle_started = True
                last = "APPROACH"
                print(f"APPROACH {step / hz:.3f}s — RGB-D FULL", flush=True)

            contacts.clear()
            world.step(render=False)
            step += 1
            collision = list(unexpected_contacts(task, contacts, last))
            if collision:
                raise RuntimeError("Unexpected contact")
            if not cycle_started and step % interval == 0:
                check_observation_phase()
            if not headless and step % interval == 0:
                world.render()
    except Exception as error:
        reason = str(error)
        traceback.print_exc(file=sys.stderr)
        sys.stderr.flush()
    finally:
        del subscription

    print("FL_VISION_RESULT", json.dumps({
        "status": status, "reason": reason, "time_s": step / hz, "collision": bool(collision),
        "contacts": collision, **metrics, "controller": controller.result(),
    }, ensure_ascii=False), flush=True)
    if not headless and app.is_running() and not world.is_stopped():
        world.pause()
        world.render()
        while app.is_running() and not world.is_stopped():
            if world.is_playing():
                world.pause()
            app.update()
    return 0 if status == "DONE" else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Capture RGB-D without the GUI")
    args = parser.parse_args()
    sys.path[:0] = [str(OPTIMIZATION), str(FASTEN), str(REPO / "wheel_cell"), str(REPO)]
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": args.headless, "multi_gpu": False, "extra_args": [
        "--/app/asyncRendering=false", "--/app/asyncRenderingLowLatency=false",
    ]})
    try:
        return run(app, args.headless)
    except Exception:
        traceback.print_exc()
        sys.stderr.flush()
        return 1
    finally:
        app.close()


if __name__ == "__main__":
    raise SystemExit(main())
