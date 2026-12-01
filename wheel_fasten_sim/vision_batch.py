"""Standalone GridCloner benchmark for the existing CN7 D455 FL fastening flow.

Run with Isaac Sim's Python. Each clone uses its own spindle settings.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from dataclasses import replace
from pathlib import Path

HERE = Path(__file__).resolve().parent
for path in (HERE.parent, HERE):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

SCENARIOS = ("nominal", "x5", "x10", "y5", "tilt1", "tilt2", "mixed")
AXIAL_STATES = ("ENGAGE", "RUN_DOWN", "RETRACT")


def arguments():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--envs", type=int, default=4, help="clones per batch")
    p.add_argument("--trials", type=int, default=30, help="trials per selected scenario")
    p.add_argument("--scenario", choices=(*SCENARIOS, "all"), default="nominal")
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--timeout", type=float, default=80., help="maximum simulation seconds per batch")
    p.add_argument("--gui", action="store_true", help="show scene; headless by default")
    p.add_argument("--output", type=Path, default=None)
    p.add_argument("--rpm", type=float, nargs="+", help="spindle speed candidates in RPM")
    p.add_argument("--decel-gain", type=float, nargs="+", help="spindle deceleration gain candidates")
    args = p.parse_args()
    if any(not math.isfinite(x) or x <= 0 for x in (args.rpm or []) + (args.decel_gain or [])):
        p.error("--rpm and --decel-gain must be finite and positive")
    if args.envs < 1 or args.trials < 1 or args.timeout <= 0:
        p.error("--envs, --trials and --timeout must be positive")
    return args


def trial_specs(scenario, trials, seed):
    import numpy as np
    rng = np.random.default_rng(seed)
    specs = []
    for name in SCENARIOS if scenario == "all" else (scenario,):
        signs = np.array([1 if i % 2 == 0 else -1 for i in range(trials)])
        rng.shuffle(signs)
        for i, sign in enumerate(signs):
            x = y = tilt = 0.
            if name in ("x5", "x10"):
                x = float(sign * int(name[1:]))
            elif name == "y5":
                y = float(sign * 5)
            elif name in ("tilt1", "tilt2"):
                tilt = float(sign * int(name[-1]))
            elif name == "mixed":
                x, y, tilt = map(float, rng.uniform([-10, -5, -2], [10, 5, 2]))
            specs.append(dict(trial_id=len(specs), scenario=name, repetition=i,
                              dx_mm=x, dy_mm=y, tilt_x_deg=tilt))
    rng.shuffle(specs)
    return specs


def json_default(value):
    import numpy as np
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(type(value).__name__)


def json_safe(value):
    import math
    import numpy as np
    if isinstance(value, dict):
        return {str(k): json_safe(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)):
        return [json_safe(v) for v in value]
    if isinstance(value, np.ndarray):
        return json_safe(value.tolist())
    if isinstance(value, np.generic):
        return json_safe(value.item())
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def angle_deg(a, b):
    import numpy as np
    a, b = np.asarray(a), np.asarray(b)
    scale = np.linalg.norm(a) * np.linalg.norm(b)
    if scale < 1e-12:
        return None
    return float(np.degrees(np.arccos(np.clip(a @ b / scale, -1., 1.))))


def path_metrics(points, vision_normal, truth_normal, direction):
    import numpy as np
    points = np.asarray(points, dtype=float)
    if len(points) < 2:
        return {"samples": len(points)}
    relative = points - points[0]
    chord = relative[-1]
    distance = np.linalg.norm(chord)
    def off_axis(n):
        n = np.array(n, dtype=float, copy=True)
        n /= np.linalg.norm(n)
        return float(1000 * np.max(np.linalg.norm(relative - np.outer(relative @ n, n), axis=1)))
    out = dict(samples=len(points), tcp_path_mm=float(1000 * np.linalg.norm(np.diff(points, axis=0), axis=1).sum()),
               displacement_mm=float(1000 * distance),
               vision_axis_max_deviation_mm=off_axis(vision_normal),
               gt_axis_max_deviation_mm=off_axis(truth_normal))
    if distance > 1e-8:
        out.update(chord_max_deviation_mm=off_axis(chord),
                   vision_direction_error_deg=angle_deg(chord, direction * vision_normal),
                   gt_direction_error_deg=angle_deg(chord, direction * truth_normal))
    return out


def perturb_fixture(stage, root, spec):
    """Transform complete rigid assemblies before reset. Verify authored pose changes.

    Tilt is a synthetic rotation of the FL assembly about its hub centre, not a
    vehicle dynamics model. A failure to apply a transform is never silently ignored.
    """
    import numpy as np
    from pxr import Gf, UsdGeom
    from fastening import FastenTask
    from scipy.spatial.transform import Rotation

    def translate(v):
        return Gf.Matrix4d(1.).SetTranslate(Gf.Vec3d(*map(float, v)))

    def world_matrix(path):
        prim = stage.GetPrimAtPath(path)
        if not prim or not UsdGeom.Xformable(prim):
            raise RuntimeError(f"Fixture is not transformable: {path}")
        return UsdGeom.XformCache().GetLocalToWorldTransform(prim)

    def set_world_matrix(path, wanted):
        prim = stage.GetPrimAtPath(path)
        xf = UsdGeom.Xformable(prim)
        if not xf:
            raise RuntimeError(f"Fixture is not transformable: {path}")
        parent = UsdGeom.XformCache().GetParentToWorldTransform(prim)
        reset = xf.GetResetXformStack()
        local = wanted if reset else wanted * parent.GetInverse()
        # Keep the authored translate/orient stack on physical bodies where
        # possible, instead of replacing it with a matrix op.
        ops = xf.GetOrderedXformOps()
        names = [str(op.GetOpName()) for op in ops]
        if names in (["xformOp:translate", "xformOp:orient"],
                     ["xformOp:translate", "xformOp:orient", "xformOp:scale"]):
            transform = Gf.Transform(local)
            xyz = transform.GetTranslation()
            quat = transform.GetRotation().GetQuat()
            old_t, old_q = ops[0].Get(), ops[1].Get()
            if not ops[0].Set(type(old_t)(*map(float, xyz))):
                raise RuntimeError(f"Cannot set translation: {path}")
            imag = type(old_q.GetImaginary())(*map(float, quat.GetImaginary()))
            if not ops[1].Set(type(old_q)(float(quat.GetReal()), imag)):
                raise RuntimeError(f"Cannot set orientation: {path}")
        else:
            if not xf.MakeMatrixXform().Set(local):
                raise RuntimeError(f"Cannot set transform: {path}")
            xf.SetResetXformStack(reset)

    # FL may be a Scope (not Xformable). Transform the actual rigid bodies
    # individually, using the same world-space transform for all three.
    parts = [root + "/Live/FL/" + name for name in ("Hub", "Wheel", "Tire")]
    before = {path: world_matrix(path) for path in parts}
    hub_path = parts[0]
    before_xyz = np.array(before[hub_path].ExtractTranslation())
    before_rot = FastenTask._rotation_matrix(before[hub_path])
    shift = np.array([spec["dx_mm"], spec["dy_mm"], 0.]) / 1000
    tilt = float(spec["tilt_x_deg"])
    if np.any(shift):
        from pxr import Usd
        live = root + "/Live"
        # Reset-stack descendants do not inherit the Live transform. Shift
        # them explicitly using their original world poses, once each.
        reset_bodies = []
        for prim in Usd.PrimRange(stage.GetPrimAtPath(live)):
            if str(prim.GetPath()) == live:
                continue
            xf = UsdGeom.Xformable(prim)
            if xf and xf.GetResetXformStack():
                reset_bodies.append((str(prim.GetPath()), world_matrix(str(prim.GetPath()))))
        delta = translate(shift)
        set_world_matrix(live, world_matrix(live) * delta)
        for path, matrix in reset_bodies:
            set_world_matrix(path, matrix * delta)
    delta = translate(shift)
    if tilt:
        pivot = before_xyz + shift
        rotate = Gf.Matrix4d(1.).SetRotate(Gf.Rotation(Gf.Vec3d(1, 0, 0), tilt))
        delta = delta * translate(-pivot) * rotate * translate(pivot)
        for path in parts:
            set_world_matrix(path, before[path] * delta)
    # Check all three authored rigid-body poses, not just the hub.
    for path in parts:
        wanted = before[path] * delta
        after = world_matrix(path)
        if (np.linalg.norm(np.array(after.ExtractTranslation()) - np.array(wanted.ExtractTranslation())) > 1e-5 or
                np.linalg.norm(FastenTask._rotation_matrix(after) - FastenTask._rotation_matrix(wanted)) > 1e-4):
            raise RuntimeError(f"Requested fixture offset/tilt was not applied: {path}")
    expected_xyz = before_xyz + shift
    expected_rot = Rotation.from_euler("x", tilt, degrees=True).as_matrix() @ before_rot
    return expected_xyz, expected_rot


def vision_score(task, target):
    import numpy as np
    from scipy.optimize import linear_sum_assignment
    from wheel_fasten_sim.vision_geometry import angular_errors
    gt = task.observe(truth=True)
    hub, tips = target
    distances = np.linalg.norm(np.asarray(tips)[:, None] - gt.tips[None, :], axis=2)
    rows, cols = linear_sum_assignment(distances)
    errors = distances[rows, cols] * 1000
    tilt, phase = angular_errors(hub.rotation, gt.hub.rotation)
    return dict(hub_center_error_mm=float(1000 * np.linalg.norm(hub.xyz - gt.hub.xyz)),
                hub_xyz_error_mm=(1000 * (hub.xyz - gt.hub.xyz)).tolist(),
                stud_errors_mm=errors.tolist(), stud_max_error_mm=float(errors.max()),
                stud_rmse_mm=float(np.sqrt(np.mean(errors**2))),
                axis_error_deg=float(tilt), phase_error_deg=float(phase),
                vision_normal=hub.rotation[:, 2].tolist(), gt_normal=gt.hub.rotation[:, 2].tolist())


class Trial:
    def __init__(self, spec, root, task, controller, camera, position, rotation,
                 articulation, indices, origin, expected, settle_s):
        import numpy as np
        self.spec, self.root, self.task, self.ctrl = spec, root, task, controller
        self.camera, self.position, self.rotation = camera, position, rotation
        self.articulation, self.indices, self.origin = articulation, indices, origin
        self.expected, self.settle_s = expected, settle_s
        self.state, self.status, self.reason = "HOME", None, ""
        self.deadline = controller.config.motion_timeout
        self.transitions = [("HOME", 0.)]
        self.observations, self.contacts = [], []
        self.correction, self.vision, self.entry, self.seat = None, None, None, None
        self.observation_phase_max_deg = 0.
        self.selected_turn_deg = None
        self.vision_capture_wall_s = 0.
        self.tcp_distance = 0.
        self.previous_tcp = None
        self.previous_q = None
        self.joint_travel = np.zeros(6)
        self.points = {state: [] for state in AXIAL_STATES}
        self.trajectory = []
        self.last_sim_s = 0.
        self.record = None
        self.spindle_samples = []
        self.peak_overshoot = np.zeros(5)
        self.ctrl.run_down_sample = self.sample_run_down

    def sample_run_down(self, elapsed, command, turns, feed_error):
        import numpy as np

        measured = None
        if self.spindle_samples:
            previous = self.spindle_samples[-1]
            measured = (60 * (turns - previous["turns"]) / (elapsed - previous["elapsed_s"])).tolist()
        self.spindle_samples.append(dict(elapsed_s=elapsed, command_rpm=(command / 6.).tolist(),
                                         measured_rpm=measured, turns=turns.tolist(),
                                         feed_lag_mm=(1000 * feed_error).tolist()))

    def transition(self, state, sim_s, tcp=None):
        if state == self.state:
            return
        self.state = state
        self.transitions.append((state, sim_s))
        if state in self.points and tcp is not None:
            self.points[state].append(tcp.copy())

    def sample(self, sim_s, step):
        import numpy as np
        from pxr import UsdGeom
        q = np.asarray(self.articulation.get_dof_positions()[0][self.indices], float)
        tcp = self.task.get_world_pose(self.task.tcp, UsdGeom.XformCache()).xyz
        if self.previous_q is not None:
            self.joint_travel += np.rad2deg(np.abs(q - self.previous_q))
        if self.previous_tcp is not None:
            self.tcp_distance += float(np.linalg.norm(tcp - self.previous_tcp))
        self.previous_q, self.previous_tcp = q.copy(), tcp.copy()
        if self.state in self.points:
            self.points[self.state].append(tcp.copy())
        if step % 8 == 0:
            self.trajectory.append([sim_s, self.state, (tcp - self.origin).tolist(), np.rad2deg(q).tolist()])
        if np.any(q < self.ctrl.arm.lower - 1e-4) or np.any(q > self.ctrl.arm.upper + 1e-4):
            raise RuntimeError("Measured joint limit violation")
        return tcp

    def check_observation(self, recenter=False):
        import numpy as np
        from pxr import UsdGeom
        from fastening import phase_zero_error
        pose = self.task.get_world_pose(self.task.flange, UsdGeom.XformCache())
        angle = abs(phase_zero_error(pose.rotation))
        self.observation_phase_max_deg = max(self.observation_phase_max_deg, angle)
        if angle > self.ctrl.config.pattern_error_deg:
            raise RuntimeError(f"Observation phase deviated by {angle:.3f} degrees")
        if recenter and pose.rotation[:, 2] @ self.rotation[:, 2] < np.cos(
                np.deg2rad(self.ctrl.config.axis_error_deg)):
            raise RuntimeError("Observation correction changes the horizontal approach axis")
        return pose

    def advance(self, sim_s, dt, step, world):
        import numpy as np
        from wheel_fasten_sim.config import (MAX_OBSERVATION_RETRIES, OBSERVATION_MAX_SHIFT_M,
            OBSERVATION_MIN_SHIFT_M, OBSERVATION_POSITION_TOLERANCE_M, VISION_RESOLUTION)
        from wheel_fasten_sim.vision_session import queue_direct_observation
        from wheel_fasten_sim.vision import capture_target, score, start_fastening

        self.last_sim_s = sim_s
        tcp = self.sample(sim_s, step)
        if self.state not in ("HOME", "OBSERVATION_MOVE", "RECENTER"):
            state = self.ctrl.update(dt)
            if self.state in ("RUN_DOWN", "SEAT"):
                self.peak_overshoot = np.maximum(self.peak_overshoot, self.ctrl.turns - self.ctrl.required)
            if state != self.state:
                if state == "RUN_DOWN":
                    self.entry = score(self.task, "entry")
                elif state == "RETRACT":
                    self.seat = score(self.task, "seat")
                self.transition(state, sim_s, tcp)
            if state in ("DONE", "FAILED"):
                self.finish(state, self.ctrl.message, sim_s)
            return

        if self.state == "HOME":
            if step >= round(self.settle_s / dt):
                queue_direct_observation(self.ctrl, self.position, self.rotation)
                self.transition("OBSERVATION_MOVE", sim_s, tcp)
            return
        if sim_s > self.deadline:
            raise RuntimeError("OBSERVATION motion timed out")
        if not self.ctrl.move(dt):
            if step % 8 == 0:
                self.check_observation(self.state == "RECENTER")
            return
        flange = self.check_observation(self.state == "RECENTER")
        if self.correction is not None and np.linalg.norm(flange.xyz - self.position) > OBSERVATION_POSITION_TOLERANCE_M:
            raise RuntimeError("Observation correction did not settle at the target")
        attempt = len(self.observations) + 1
        before = clock(world)
        t0 = time.perf_counter()
        try:
            target, observation = capture_target(self.ctrl, self.camera, VISION_RESOLUTION,
                round(sim_s * 1e9), lambda *args, **kwargs: None, attempt)
        finally:
            self.vision_capture_wall_s += time.perf_counter() - t0
            after = clock(world)
            if clock_changed(before, after):
                raise SharedClockError(f"RGB-D capture advanced shared physics time: {before} -> {after}")
        self.observations.append(dict(observation, time_s=sim_s, correction=self.correction))
        if target is not None:
            # GT is read for scoring only, not for the following target/IK selection.
            self.vision = vision_score(self.task, target)
            self.selected_turn_deg = start_fastening(self.ctrl, target)
            self.transition("APPROACH", sim_s, tcp)
            return
        if attempt > MAX_OBSERVATION_RETRIES:
            raise RuntimeError(f"RGB-D agreement failed after {attempt} attempts")
        centering = observation["centering"]
        if centering is None:
            raise RuntimeError("RGB-D agreement failed and hub center is unreliable")
        shift = np.array(centering["world_shift_m"], dtype=float)
        axis = self.rotation[:, 2]
        shift -= (shift @ axis) * axis
        distance = np.linalg.norm(shift)
        if distance >= OBSERVATION_MIN_SHIFT_M:
            shift *= min(1., OBSERVATION_MAX_SHIFT_M / distance)
            self.position = self.position + shift
            queue_direct_observation(self.ctrl, self.position, self.rotation, recenter=True)
        else:
            shift[:] = 0.
        self.correction = dict(center_error_px=centering["center_error_px"],
                               shift_xz_mm=(1000 * shift[[0, 2]]).tolist())
        self.transition("RECENTER", sim_s, tcp)
        self.deadline = sim_s + self.ctrl.config.motion_timeout

    def finish(self, status, reason, sim_s):
        if self.status is not None:
            return
        self.status, self.reason, self.last_sim_s = status, reason, sim_s
        if status != "DONE":
            import numpy as np
            try:
                self.ctrl.speed(np.zeros(5))
                # Hold measured configuration rather than leave a failed trajectory running.
                if self.previous_q is not None:
                    self.ctrl.command_arm(self.previous_q)
            except Exception as exc:
                reason += f"; failed to hold controller: {exc}"
                self.reason = reason
        durations = {}
        for (state, start), (_, end) in zip(self.transitions, self.transitions[1:] + [(status, sim_s)]):
            durations[state] = durations.get(state, 0.) + max(0., end - start)
        controller = self.ctrl.result()
        axial = {}
        if self.vision:
            import numpy as np
            vn = np.asarray(self.vision["vision_normal"])
            gn = np.asarray(self.vision["gt_normal"])
            for state, points in self.points.items():
                axial[state] = path_metrics(points, vn.copy(), gn.copy(), 1 if state == "RETRACT" else -1)
        thresholds = self.ctrl.config
        def meets(score, position_limit):
            return bool(score and score["max_position_mm"] <= 1000 * position_limit
                        and score["axis_deg"] <= thresholds.axis_error_deg
                        and score["max_phase_deg"] <= thresholds.pattern_error_deg)
        quality = bool(status == "DONE" and not self.contacts and controller.get("attached_nuts") == 5
                       and meets(self.entry, thresholds.entry_error) and meets(self.seat, thresholds.seat_error))
        self.record = dict(**self.spec, env=self.root, status=status, reason=reason,
            quality_pass=quality, sim_time_s=sim_s, state_times_s=durations,
            transitions=self.transitions, vision_capture_wall_s=self.vision_capture_wall_s,
            observation_attempt_count=len(self.observations),
            vision_first_attempt_ok=bool(self.vision and len(self.observations) == 1),
            observation_phase_max_deg=self.observation_phase_max_deg, observations=self.observations,
            selected_turn_deg=self.selected_turn_deg, vision=self.vision, entry=self.entry, seat=self.seat,
            contacts=self.contacts, controller=controller, axial_paths=axial,
            run_down_samples=self.spindle_samples,
            spindle_overshoot_turns=self.peak_overshoot.tolist() if self.spindle_samples else None,
            tcp_path_mm=1000 * self.tcp_distance, joint_travel_deg=self.joint_travel.tolist(),
            trajectory_columns=["sim_s", "state", "tcp_xyz_env_m", "joint_deg"], trajectory=self.trajectory)


class SharedClockError(RuntimeError):
    pass


def clock(world):
    # Replicator uses delta_time=0 in the existing capture_target(). Check its
    # effect on the shared Core clock when the API exposes these properties.
    return tuple(getattr(world, name, None) for name in ("current_time_step_index", "current_time"))


def clock_changed(before, after):
    return any(a is not None and b is not None and abs(float(a) - float(b)) > 1e-9
               for a, b in zip(before, after))


def run_batch(app, specs, args, batch_id):
    import numpy as np
    import omni.usd
    import omni.physics.tensors as tensors
    from isaacsim.core.api import World
    from omni.physx import get_physx_simulation_interface
    from pxr import PhysicsSchemaTools, PhysxSchema, UsdGeom, UsdLux
    from scipy.spatial.transform import Rotation
    from fastening import FastenTask, FastenController
    from wheel_fasten_sim.config import Settings, GUI_RENDER_INTERVAL
    from wheel_fasten_sim.optimization.bench import PHYSICS, build_batch, build_template, layout_position
    from wheel_fasten_sim.vision_session import setup_observation, fixture_wheel, unexpected_contacts

    started = time.perf_counter()
    context = omni.usd.get_context()
    world = subscription = simulator = None
    runs, records, reports = [], [], []
    fatal = None
    step = 0
    dt = 0.
    def setup_failure(spec, reason):
        return dict(**spec, status="SETUP_FAILED", reason=reason, quality_pass=False)
    try:
        optimized = json.loads((HERE / "optimization/results/optimized_config.json").read_text())
        settle_s = next(sample[0] for sample in optimized["trajectory"] if sample[1] == "APPROACH")
        template, baseline = build_template("FL")
        candidate = {**baseline, **optimized["candidate"], "home_deg": optimized["home_joints_deg"]}
        context.new_stage()
        stage = context.get_stage()
        roots = build_batch(stage, template, [dict(candidate) for _ in specs], baseline, "FL")
        prepared = []
        for root, spec in zip(roots, specs):
            # If setup fails, abort the batch: partially initialized rigid bodies
            # must not be allowed to perturb a shared benchmark scene.
            expected = perturb_fixture(stage, root, spec)
            task = FastenTask(stage, "FL", root=root)
            fixture_wheel(task)
            camera, position, rotation = setup_observation(task)
            prepared.append((spec, root, task, camera, position, rotation, expected))
        UsdLux.DomeLight.Define(stage, "/World/PreviewLight").CreateIntensityAttr(700.)
        hz = PhysxSchema.PhysxSceneAPI.Get(stage, PHYSICS).GetTimeStepsPerSecondAttr().Get()
        dt = 1. / hz
        world = World(physics_dt=dt, rendering_dt=GUI_RENDER_INTERVAL,
                      physics_prim_path=PHYSICS, set_defaults=False)
        world.get_physics_context().enable_fabric(False)
        if args.gui:
            from isaacsim.core.utils.viewports import set_camera_view
            set_camera_view(eye=[8., 8., 5.], target=[3., 1., 1.])
        world.reset()
        simulator = tensors.create_simulation_view("numpy")
        for spec, root, task, camera, position, rotation, expected in prepared:
            settings = replace(Settings(), reload_rise_m=candidate["reload_rise_m"],
                               spindle_deg_s=spec["rpm"] * 6., spindle_decel_gain=spec["decel_gain"])
            controller = FastenController(task, settings, return_to_park=False)
            art = simulator.create_articulation_view(task.robot)
            if art.count != 1:
                raise RuntimeError(f"Missing articulation: {task.robot}")
            indices = [art.shared_metatype.dof_names.index(f"joint_{i}") for i in range(1, 7)]
            run = Trial(spec, root, task, controller, camera, position, rotation, art, indices,
                        layout_position(stage, root), expected, settle_s)
            runs.append(run)
            hub = task.get_world_pose(task.hub, UsdGeom.XformCache())
            if (np.linalg.norm(hub.xyz - expected[0]) > .0001 or
                    Rotation.from_matrix(expected[1].T @ hub.rotation).magnitude() > np.deg2rad(.05)):
                run.finish("SETUP_FAILED", "Initial hub perturbation differs from PhysX pose", 0.)
        # Match the existing contact-report logic, including D455 collisions.
        def on_contacts(headers, data):
            for h in headers:
                if h.num_contact_data:
                    start = h.contact_data_offset
                    reports.append((PhysicsSchemaTools.intToSdfPath(h.collider0),
                                    PhysicsSchemaTools.intToSdfPath(h.collider1),
                                    min(data[i].separation for i in range(start, start + h.num_contact_data))))
        subscription = get_physx_simulation_interface().subscribe_contact_report_events(on_contacts)
        limit = round(args.timeout / dt)
        for step in range(limit + 1):
            sim_s = step * dt
            if not app.is_running() or world.is_stopped():
                raise RuntimeError("Isaac simulation stopped")
            for run in runs:
                if run.status is not None:
                    continue
                try:
                    run.advance(sim_s, dt, step, world)
                except SharedClockError:
                    raise
                except Exception as exc:
                    run.finish("FAILED", f"{run.state}: {exc}", sim_s)
            if all(run.status is not None for run in runs):
                break
            if step == limit:
                for run in runs:
                    run.finish("FAILED", "Batch simulation timeout", sim_s)
                break
            reports.clear()
            world.step(render=False)
            for run in runs:
                if run.status is None:
                    collisions = list(unexpected_contacts(run.task, reports, run.state))
                    if collisions:
                        run.contacts.extend(collisions)
                        run.finish("FAILED", "Unexpected contact", (step + 1) * dt)
            if args.gui and step % max(1, round(GUI_RENDER_INTERVAL / dt)) == 0:
                world.render()
    except Exception as exc:
        fatal = f"Batch setup/runtime error: {type(exc).__name__}: {exc}"
        print(fatal, file=sys.stderr, flush=True)
        for run in runs:
            run.finish("ABORTED", fatal, step * dt)
    finally:
        for run in runs:
            if run.record is None:
                run.finish("ABORTED", fatal or "Batch ended before trial completion", step * dt)
            records.append(run.record)
        existing = {r["trial_id"] for r in records}
        records.extend(setup_failure(spec, fatal or "Trial not initialized") for spec in specs
                       if spec["trial_id"] not in existing)
        subscription = None
        simulator = None
        # Drop views/controllers before closing the stage and starting another batch.
        runs.clear()
        try:
            if world is not None:
                world.stop()
            World.clear_instance()
            if context.get_stage():
                context.close_stage()
            app.update()
        except Exception as exc:
            fatal = fatal or f"Shared scene cleanup failed: {exc}"
    elapsed = time.perf_counter() - started
    for record in records:
        record.update(batch_id=batch_id, batch_size=len(specs), batch_wall_s=elapsed, physics_hz=(1/dt if dt else None))
    return records, elapsed, fatal


def flat_record(r):
    row = {key: r.get(key) for key in ("trial_id", "scenario", "repetition", "dx_mm", "dy_mm", "tilt_x_deg",
           "rpm", "decel_gain", "spindle_stop_turns", "env", "batch_id", "batch_size", "batch_wall_s", "physics_hz", "status", "reason", "quality_pass",
           "sim_time_s", "vision_capture_wall_s", "observation_attempt_count", "vision_first_attempt_ok",
           "observation_phase_max_deg", "selected_turn_deg", "tcp_path_mm")}
    samples = r.get("run_down_samples", [])
    for key in ("command_rpm", "measured_rpm", "feed_lag_mm"):
        row["run_down_peak_abs_" + key] = max(
            (abs(value) for sample in samples for value in (sample[key] or [])), default=None)
    row["run_down_peak_overshoot_turns"] = max(r.get("spindle_overshoot_turns") or [], default=None)
    row["vision_ok"] = bool(r.get("vision"))
    row["unexpected_contact"] = bool(r.get("contacts")) if "contacts" in r else None
    row["attached_nuts"] = r.get("controller", {}).get("attached_nuts")
    row["nut_drift_mm"] = r.get("controller", {}).get("nut_drift_mm")
    for key in ("hub_center_error_mm", "stud_max_error_mm", "stud_rmse_mm", "axis_error_deg", "phase_error_deg"):
        row["vision_" + key] = (r.get("vision") or {}).get(key)
    for kind in ("entry", "seat"):
        for key in ("max_position_mm", "axis_deg", "max_phase_deg"):
            row[kind + "_" + key] = (r.get(kind) or {}).get(key)
    for state in AXIAL_STATES:
        for key in ("samples", "tcp_path_mm", "displacement_mm", "chord_max_deviation_mm",
                    "vision_axis_max_deviation_mm", "gt_axis_max_deviation_mm",
                    "vision_direction_error_deg", "gt_direction_error_deg"):
            row[state.lower() + "_" + key] = r.get("axial_paths", {}).get(state, {}).get(key)
    for state in ("HOME", "OBSERVATION_MOVE", "RECENTER", "APPROACH", "ALIGN", "ENGAGE", "RUN_DOWN", "SEAT", "RETRACT", "VERIFY"):
        row["time_" + state.lower() + "_s"] = r.get("state_times_s", {}).get(state)
    travel = r.get("joint_travel_deg")
    for i in range(6):
        row[f"j{i+1}_travel_deg"] = travel[i] if travel is not None else None
    row["total_joint_travel_deg"] = sum(travel) if travel is not None else None
    return row


def summarize(records, batches, requested):
    import numpy as np
    out = dict(requested_trials=requested, recorded_trials=len(records), batches=batches,
               batch_wall_total_s=sum(b["wall_s"] for b in batches), scenarios={})
    if out["batch_wall_total_s"]:
        out["trials_per_minute"] = 60 * len(records) / out["batch_wall_total_s"]
    for scenario in ("ALL", *SCENARIOS):
        subset = [r for r in records if scenario == "ALL" or r["scenario"] == scenario]
        if not subset:
            continue
        invalid = sum(r["status"] not in ("DONE", "FAILED") for r in subset)
        subset = [r for r in subset if r["status"] in ("DONE", "FAILED")]
        n = len(subset)
        if not n:
            out["scenarios"][scenario] = dict(trials=0, invalid_trials=invalid, success_rate_pct=None, statistics={})
            continue
        successes = sum(r["status"] == "DONE" for r in subset)
        quality = sum(bool(r["quality_pass"]) for r in subset)
        ok = [r for r in subset if r["status"] == "DONE"]
        rows = [flat_record(r) for r in subset]
        success_rows = [flat_record(r) for r in ok]
        stats = {}
        # Successful cycle-time distributions are not mixed with early failures.
        # Other metrics retain all available samples (including failed trials).
        for key in rows[0]:
            if key.startswith(("vision_", "entry_", "seat_", "engage_", "run_down_", "retract_", "time_", "j")) or key in (
                    "sim_time_s", "tcp_path_mm", "total_joint_travel_deg", "nut_drift_mm", "observation_attempt_count"):
                source = success_rows if key == "sim_time_s" or key.startswith("time_") else rows
                values = [r[key] for r in source if isinstance(r[key], (int, float)) and not isinstance(r[key], bool) and np.isfinite(r[key])]
                if values:
                    a = np.asarray(values, dtype=float)
                    stats[key] = dict(n=len(a), mean=float(a.mean()), min=float(a.min()), max=float(a.max()),
                                      std=float(a.std(ddof=1)) if len(a)>1 else None,
                                      rmse=float(np.sqrt(np.mean(a*a))), p95=float(np.percentile(a,95)))
        out["scenarios"][scenario] = dict(trials=n, invalid_trials=invalid, done=successes, success_rate_pct=100*successes/n,
             quality_pass_count=quality, quality_pass_pct=100*quality/n,
             vision_success_pct=100*sum(bool(r.get("vision")) for r in subset)/n,
             first_observation_success_pct=100*sum(bool(r.get("vision_first_attempt_ok")) for r in subset)/n,
             unexpected_contact_trials=sum(bool(r.get("contacts")) for r in subset),
             contact_unmeasured_trials=sum("contacts" not in r for r in subset), statistics=stats)
    return out


def main():
    args = arguments()
    from wheel_fasten_sim.config import Settings

    defaults = Settings()
    base_specs = trial_specs(args.scenario, args.trials, args.seed)
    speeds = dict.fromkeys(args.rpm or [defaults.spindle_deg_s / 6.])
    gains = dict.fromkeys(args.decel_gain or [defaults.spindle_decel_gain])
    specs = []
    for spec in base_specs:
        for rpm in speeds:
            for gain in gains:
                specs.append(dict(spec, trial_id=len(specs), rpm=rpm, decel_gain=gain,
                                  spindle_stop_turns=defaults.spindle_stop_turns))
    folder = "spindle_benchmark_results" if args.rpm or args.decel_gain else "benchmark_results"
    stamp = time.strftime("%Y%m%d_%H%M%S")
    if args.rpm or args.decel_gain:
        stamp += f"_{next(iter(speeds)):g}rpm_g{next(iter(gains)):g}"
    output = args.output or HERE / folder / stamp
    output.mkdir(parents=True, exist_ok=True)
    # Avoid overwriting results from a previous run.
    for name in ("trials.jsonl", "trials.csv", "summary.json", "manifest.json"):
        if (output / name).exists():
            raise FileExistsError(output / name)
    manifest = dict(vars(args), output=str(output), requested_trials=len(specs), trials=specs)
    (output / "manifest.json").write_text(json.dumps(manifest, default=str, indent=2), encoding="utf-8")
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": not args.gui, "multi_gpu": False,
                         "extra_args": ["--/app/asyncRendering=false", "--/app/asyncRenderingLowLatency=false"]})
    all_records, batches = [], []
    try:
        with (output / "trials.jsonl").open("x", encoding="utf-8") as raw, \
             (output / "trials.csv").open("x", encoding="utf-8", newline="") as csvfile:
            writer = csv.DictWriter(csvfile, fieldnames=list(flat_record({}).keys()))
            writer.writeheader()
            for offset in range(0, len(specs), args.envs):
                batch_id = offset // args.envs
                batch = specs[offset:offset + args.envs]
                records, elapsed, fatal = run_batch(app, batch, args, batch_id)
                all_records.extend(records)
                batches.append(dict(batch_id=batch_id, trials=len(batch), wall_s=elapsed, error=fatal))
                for r in records:
                    raw.write(json.dumps(json_safe(r), ensure_ascii=False, allow_nan=False) + "\n")
                    writer.writerow(json_safe(flat_record(r)))
                    print(f"TRIAL {r['trial_id']} {r['scenario']} {r['status']} {r.get('sim_time_s', '-')}s {r['reason']}", flush=True)
                raw.flush()
                csvfile.flush()
                summary = summarize(all_records, batches, len(specs))
                if args.rpm or args.decel_gain:
                    candidates = []
                    for rpm in speeds:
                        for gain in gains:
                            group = [r for r in all_records if (r["rpm"], r["decel_gain"]) == (rpm, gain)]
                            stats = summarize(group, [], len(base_specs))["scenarios"]
                            overall = stats.get("ALL", {})
                            eligible = (len(group) == len(base_specs)
                                        and overall.get("quality_pass_count") == len(base_specs))
                            candidates.append(dict(rpm=rpm, decel_gain=gain, eligible=eligible,
                                                   scenarios=stats))
                    summary["spindle_candidates"] = candidates
                    eligible = [c for c in candidates if c["eligible"]]
                    def cycle(candidate):
                        return candidate["scenarios"]["ALL"]["statistics"]["sim_time_s"]["mean"]
                    best = min(eligible, key=cycle, default=None)
                    summary["best_spindle_candidate"] = (
                        dict(rpm=best["rpm"], decel_gain=best["decel_gain"], mean_cycle_s=cycle(best),
                             cycle_improvement_pct=100 * (1 - cycle(best) / 11.771),
                             run_down_improvement_pct=100 * (1 - best["scenarios"]["ALL"]["statistics"]
                                                             ["time_run_down_s"]["mean"] / 4.471))
                        if best else None)
                (output / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False, allow_nan=False), encoding="utf-8")
                print(f"BATCH {batch_id}: {len(records)} trials in {elapsed:.2f}s", flush=True)
                if fatal:
                    print("Stopping after fatal shared-scene error; partial results saved.", file=sys.stderr)
                    break
    finally:
        app.close()
    print(f"Results: {output.resolve()}", flush=True)
    return int(len(all_records) != len(specs) or any(not r["quality_pass"] for r in all_records))


if __name__ == "__main__":
    raise SystemExit(main())