"""Prepare the D455 fixture and run one vision-guided fastening session."""

import json
from pathlib import Path
import sys
import traceback
from dataclasses import replace
from time import perf_counter
from types import SimpleNamespace

import numpy as np

from cn7_common.cell.fitment import WHEELBASE, half_track
from cn7_common.cell.layout import LAYOUT
from wheel_fasten_sim.config import (
    CAMERA_HEIGHT_M, DEFAULT_OBSERVATION_DISTANCE, GUI_RENDER_INTERVAL, HUB_TO_STUD_CENTER,
    MAX_OBSERVATION_RETRIES, OBSERVATION_MAX_SHIFT_M, OBSERVATION_MIN_SHIFT_M,
    OBSERVATION_POSITION_TOLERANCE_M, OBSERVATION_TOOL_STAND_OFF_M, VISION_RESOLUTION,
    VISION_SPINDLE_DECEL_GAIN, VISION_SPINDLE_RPM, Settings,
)

HERE = Path(__file__).resolve().parent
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
    from fastening import phase_zero_rotation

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


def queue_direct_observation(controller, position, rotation, *, recenter=False):
    from pxr import UsdGeom
    from fastening import phase_zero_error

    task = controller.task
    base = task.get_world_pose(task.robot + "/base_link", UsdGeom.XformCache())
    robot = SimpleNamespace(base=base)
    goal = controller.solve(robot, position, rotation)
    if not np.all(np.isfinite(goal) & (goal >= controller.arm.lower) & (goal <= controller.arm.upper)):
        raise RuntimeError("Observation IK exceeds joint limits")
    min_axis_dot = np.cos(np.deg2rad(controller.config.axis_error_deg))
    for fraction in np.linspace(0., 1., 101):
        _, flange_rotation, _ = controller.arm.fk(np.zeros(3), controller.q + fraction * (goal - controller.q))[-1]
        world_rotation = base.rotation @ flange_rotation
        if abs(phase_zero_error(world_rotation)) > controller.config.pattern_error_deg:
            raise RuntimeError("Direct observation path leaves the phase-zero reference")
        if recenter and world_rotation[:, 2] @ rotation[:, 2] < min_axis_dot:
            raise RuntimeError("Observation correction changes the horizontal approach axis")
    controller.queue_motion(controller.plan_motion(robot, goal, allow_detour=False))
    return np.rad2deg(goal[[3, 5]] - controller.q[[3, 5]]).tolist()


def fixture_wheel(task):
    from pxr import UsdPhysics

    # This standalone fixture represents a stationary body and a pre-fitted wheel.
    for path in (task.root + "/Live/CN7", task.hub):
        UsdPhysics.RigidBodyAPI(task.prim(path)).CreateKinematicEnabledAttr(True)
    task.retain_prefit()


def prefit_rear_fixture(stage, root, corner, gap):
    """Create the same pre-fitted wheel assembly at the selected rear hub."""
    from pxr import Sdf, UsdGeom, UsdPhysics
    from fastening import FastenTask, set_initial_pose

    front = Sdf.Path(f"{root}/Live/F{corner[1]}")
    rear = Sdf.Path(f"{root}/Live/{corner}")
    rear_prim = stage.GetPrimAtPath(rear)
    hub = stage.GetPrimAtPath(rear.AppendChild("Hub"))
    hub_matrix = UsdGeom.XformCache().ComputeRelativeTransform(hub, rear_prim)[0]
    rotation = FastenTask._rotation_matrix(hub_matrix)
    position = np.asarray(hub_matrix.ExtractTranslation()) + rotation[:, 2] * gap
    layer = stage.GetRootLayer()
    for part in ("Wheel", "Tire", "TireMount"):
        path = rear.AppendChild(part)
        if not Sdf.CopySpec(layer, front.AppendChild(part), layer, path):
            raise RuntimeError(f"Could not copy pre-fitted wheel component {part}")
        if part == "TireMount":
            joint = UsdPhysics.Joint.Get(stage, path)
            joint.GetBody0Rel().SetTargets([rear.AppendChild("Wheel")])
            joint.GetBody1Rel().SetTargets([rear.AppendChild("Tire")])
        else:
            set_initial_pose(stage.GetPrimAtPath(path), position, rotation)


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
            wheel = any(p.startswith(task.root + f"/Live/{task.corner}/") for p in paths)
            if nut and wheel and state in ("ENGAGE", "RUN_DOWN", "SEAT", "RETRACT", "VERIFY") and separation >= -.001:
                continue
        yield {"pair": paths, "separation_mm": float(1000 * separation)}


def run_session(app, context, headless, wait_for_play, corner, monitor, start_monitor=None):
    from isaacsim.core.api import World
    from isaacsim.core.utils.viewports import set_camera_view
    from omni.physx import get_physx_simulation_interface
    from pxr import PhysicsSchemaTools, PhysxSchema, UsdGeom, UsdLux
    from fastening import FastenController, FastenTask, phase_zero_error
    from wheel_fasten_sim.optimization.bench import PHYSICS, build_batch, build_template
    from wheel_fasten_sim.vision import capture_target, score, start_fastening
    from wheel_fasten_sim.main import await_play

    optimized = json.loads((HERE / "optimization" / "results/optimized_config.json").read_text())
    settle_s = next(sample[0] for sample in optimized["trajectory"] if sample[1] == "APPROACH")
    template, baseline = build_template(corner)
    candidate = dict(baseline, **optimized["candidate"])
    candidate["home_deg"] = optimized["home_joints_deg"]
    if corner.endswith("R"):
        dx, dy, dz = candidate["mag_delta_xyz_m"]
        candidate["mag_delta_xyz_m"] = [dx, -dy, dz]
        candidate["mag_yaw_deg"] *= -1
    context.new_stage()
    stage = context.get_stage()
    root, = build_batch(stage, template, [candidate], baseline, corner)
    if corner.startswith("R"):
        gap = template.GetPropertyAtPath("/World.cell:frontWheelSeatGapM").default
        prefit_rear_fixture(stage, root, corner, gap)
    task = FastenTask(stage, corner, root=root)
    fixture_wheel(task)
    camera, position, rotation = setup_observation(task)
    UsdLux.DomeLight.Define(stage, "/World/PreviewLight").CreateIntensityAttr(700.)
    monitor.state(corner, "HOME")
    if wait_for_play and not await_play(app):
        return 1, False
    hz = PhysxSchema.PhysxSceneAPI.Get(stage, PHYSICS).GetTimeStepsPerSecondAttr().Get()
    world = World(physics_dt=1 / hz, rendering_dt=GUI_RENDER_INTERVAL, physics_prim_path=PHYSICS, set_defaults=False)
    world.get_physics_context().enable_fabric(False)
    if not headless:
        set_camera_view(eye=[8., 8., 5.], target=[3., 1., 1.])
    world.reset()
    settings = replace(Settings(), reload_rise_m=candidate["reload_rise_m"],
                       spindle_deg_s=VISION_SPINDLE_RPM * 6.,
                       spindle_decel_gain=VISION_SPINDLE_DECEL_GAIN)
    controller = FastenController(task, settings, return_to_park=False)
    print(f"HOME {np.rad2deg(controller.q).tolist()} → OBSERVATION", flush=True)
    interval = max(1, round(hz * GUI_RENDER_INTERVAL))
    settle_steps = round(settle_s * hz)
    step = 0
    last = "HOME"
    cycle_started = False
    metrics = {"observation_phase_max_deg": 0.}
    observations = []
    correction = None
    observation_started = observation_finished = None
    observation_deadline = controller.config.motion_timeout
    contacts = []

    def check_observation_phase():
        flange = task.get_world_pose(task.flange, UsdGeom.XformCache())
        angle = abs(phase_zero_error(flange.rotation))
        metrics["observation_phase_max_deg"] = max(metrics["observation_phase_max_deg"], angle)
        if angle > controller.config.pattern_error_deg:
            raise RuntimeError(f"Observation phase deviated by {angle:.3f} degrees")
        if last == "RECENTER" and flange.rotation[:, 2] @ rotation[:, 2] < np.cos(
                np.deg2rad(controller.config.axis_error_deg)):
            raise RuntimeError("Observation correction changes the horizontal approach axis")
        return flange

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
                    monitor.state(corner, state, controller.message, seat_error=metrics.get("seat_error"))
                    last = state
                if state in ("DONE", "FAILED"):
                    status, reason = state, controller.message
                    break
            elif step == settle_steps:
                metrics["observation_j4_j6_travel_deg"] = queue_direct_observation(controller, position, rotation)
                monitor.state(corner, "OBSERVATION_MOVE", attempt=1)
                if start_monitor is not None and not headless:
                    start_monitor()
            elif step / hz > observation_deadline:
                raise RuntimeError("OBSERVATION motion timed out")
            elif step > settle_steps and controller.move(1 / hz):
                flange = check_observation_phase()
                if correction is not None and np.linalg.norm(flange.xyz - position) > OBSERVATION_POSITION_TOLERANCE_M:
                    raise RuntimeError("Observation correction did not settle at the target")
                attempt = len(observations) + 1
                if observation_started is None:
                    observation_started = perf_counter()
                monitor.state(corner, "OBSERVATION", attempt=attempt, correction=correction,
                              observation=None, last_detection=None)
                print(f"OBSERVATION {step / hz:.3f}s", flush=True)
                target, observation = capture_target(
                    controller, camera, VISION_RESOLUTION, round(step * 1e9 / hz), monitor.frame, attempt)
                observations.append(dict(observation, time_s=step / hz, correction=correction))
                metrics["vision_observation"] = dict(observation, attempts=attempt)
                if world.is_stopped() or not app.is_running():
                    break
                frames = observation.get("frames")
                last_detection = frames[-1] if frames else {}
                monitor.state(corner, "VALIDATE", observation={
                    key: value for key, value in observation.items() if key != "frames"
                }, last_detection={key: last_detection[key] for key in ("quality", "detected", "reason")
                                   if key in last_detection})
                if target is not None:
                    observation_finished = perf_counter()
                    metrics["hub_xyz_m"] = target[0].xyz.tolist()
                    metrics["selected_turn_deg"] = start_fastening(controller, target)
                    monitor.state(corner, "APPROACH", "Three-frame agreement accepted")
                    cycle_started = True
                    last = "APPROACH"
                    print(f"APPROACH {step / hz:.3f}s — RGB-D FULL", flush=True)
                else:
                    if attempt > MAX_OBSERVATION_RETRIES:
                        raise RuntimeError(f"RGB-D agreement failed after {attempt} attempts")
                    centering = observation["centering"]
                    if centering is None:
                        raise RuntimeError("RGB-D agreement failed and hub center is unreliable")
                    # Project onto the nominal camera plane to keep the axial stand-off unchanged.
                    shift = np.array(centering["world_shift_m"])
                    axis = rotation[:, 2]
                    shift -= (shift @ axis) * axis
                    distance = np.linalg.norm(shift)
                    if distance >= OBSERVATION_MIN_SHIFT_M:
                        shift *= min(1., OBSERVATION_MAX_SHIFT_M / distance)
                        position = position + shift
                        queue_direct_observation(controller, position, rotation, recenter=True)
                        message = "Moving to reobserve"
                    else:
                        shift[:] = 0.
                        message = "Hub already centered. Recapturing"
                    correction = {
                        "center_error_px": centering["center_error_px"],
                        "shift_xz_mm": (1000 * shift[[0, 2]]).tolist(),
                    }
                    last = "RECENTER"
                    observation_deadline = step / hz + controller.config.motion_timeout
                    monitor.state(corner, last, message, correction=correction)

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

    if observations:
        metrics["observation_attempts"] = observations
        metrics["reobservation_sim_s"] = observations[-1]["time_s"] - observations[0]["time_s"]
        metrics["observation_wall_s"] = (observation_finished or perf_counter()) - observation_started
    if world.is_stopped() and reason == "Preview stopped":
        status = "STOPPED"
    monitor.state(corner, status, reason)
    print("VISION_RESULT", json.dumps({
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
    return int(status != "DONE"), not headless and app.is_running() and world.is_stopped()
