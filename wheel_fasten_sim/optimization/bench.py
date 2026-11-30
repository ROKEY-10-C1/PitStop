"""One Isaac process, one physics scene, independent front fastening trials."""
from dataclasses import replace
import math
from pathlib import Path
import time

import numpy as np
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics
from scipy.spatial.transform import Rotation

from fastening import FastenCell, FastenController, FastenTask, Settings, set_initial_pose

FASTEN_DIR = Path(__file__).resolve().parents[1]
SOURCE = FASTEN_DIR / "wheel_fasten_compact.usda"
ROBOT = "/LeftFastenRobot"
MAG = "/LeftNutMagazine"
CARRIAGE = "/RailLeft/Carriage"
RAIL_X = (-4.2, 6.4)
HUB = "/Live/FL/Hub"
PHYSICS = "/World/Physics"
TIMEOUT_S = 40.0
BASELINE = {"offset_m": None, "mag_delta_xyz_m": [0., 0., 0.], "mag_yaw_deg": 0.,
            "home_deg": None, "phase_index": None, "reload_rise_m": .12, "ik_seed_deg": None}


def layout_position(stage, path):
    prim = stage.GetPrimAtPath(path)
    return np.asarray(UsdGeom.XformCache().GetLocalToWorldTransform(prim).ExtractTranslation())


def build_template():
    # Flatten captures the compact overlay, collider settings and joint relationships.
    source = Usd.Stage.Open(str(SOURCE))
    stage = Usd.Stage.Open(source.Flatten())
    if UsdGeom.GetStageMetersPerUnit(stage) != 1 or UsdGeom.GetStageUpAxis(stage) != "Z":
        raise ValueError("Expected a metre-based Z-up template")
    # Preserve the fixed left rail fixture used for the Phase 1 measurements.
    rail = "/World/RailLeft"
    UsdGeom.Xform.Define(stage, rail)
    for i, dy in enumerate((-.32, .32)):
        beam = UsdGeom.Cube.Define(stage, f"{rail}/Beam_{i}")
        beam.CreateSizeAttr(1.)
        beam.AddTranslateOp().Set(Gf.Vec3d(sum(RAIL_X)/2, 2.50+dy, .03))
        beam.AddScaleOp().Set(Gf.Vec3f(RAIL_X[1]-RAIL_X[0], .12, .06))
        beam.CreateDisplayColorAttr([Gf.Vec3f(.35, .36, .38)])
    carriage = UsdGeom.Xform.Define(stage, "/World" + CARRIAGE)
    carriage.AddTranslateOp().Set(Gf.Vec3d(-.33, 2.50, 0.))
    UsdPhysics.RigidBodyAPI.Apply(carriage.GetPrim()).CreateKinematicEnabledAttr(True)
    magazine_prim = stage.OverridePrim("/World" + MAG)
    magazine_prim.SetTypeName("Xform")
    magazine = UsdGeom.Xformable(magazine_prim)
    if not magazine.GetOrderedXformOps():
        magazine.AddTranslateOp()
    magazine.GetOrderedXformOps()[0].Set(Gf.Vec3d(0., .75, 0.))
    for name in ("RightFastenRobot", "RightNutMagazine", "RailRight", "Camera", "Lighting",
                 "Live/MountSim"):
        stage.RemovePrim("/World/" + name)
    UsdPhysics.RigidBodyAPI(stage.GetPrimAtPath("/World/Live/DockedAMR")).CreateKinematicEnabledAttr(True)
    hub_x = layout_position(stage, "/World" + HUB)[0]
    robot_x = layout_position(stage, "/World" + ROBOT)[0]
    baseline = dict(BASELINE, offset_m=float(robot_x - hub_x))
    return stage.GetRootLayer(), baseline


def authored_home(stage, root, config):
    q_deg = config["home_deg"]
    if q_deg is None:
        return
    from fastening import ASSETS
    from robot import Arm
    arm = Arm(ASSETS / "rs080n.urdf")
    q = np.deg2rad(q_deg)
    if np.any(q < arm.lower) or np.any(q > arm.upper):
        raise ValueError("HOME exceeds joint limits")
    robot = root + ROBOT
    cache = UsdGeom.XformCache()
    pose = lambda name: cache.GetLocalToWorldTransform(stage.GetPrimAtPath(robot + name))
    inverse = pose("/link_6").GetInverse()
    # The loaded rotors and nuts are sibling rigid bodies, so move them with the flange.
    relative = {name: pose(name)*inverse for name in
                (f"/Head/Axis_{i}/{part}" for i in range(5) for part in ("Rotor", "Nut"))}
    for i, (p, r, _) in enumerate(arm.fk(np.zeros(3), q), 1):
        set_initial_pose(stage.GetPrimAtPath(f"{robot}/link_{i}"), p, r)
        stage.GetPrimAtPath(f"{robot}/Joints/joint_{i}").GetAttribute(
            "drive:angular:physics:targetPosition").Set(float(q_deg[i-1]))
    cache.Clear()
    flange = pose("/link_6")
    for name, transform in relative.items():
        prim = stage.GetPrimAtPath(robot + name)
        local = transform * flange * cache.GetLocalToWorldTransform(prim.GetParent()).GetInverse()
        set_initial_pose(prim, np.asarray(local.ExtractTranslation()), FastenTask._rotation_matrix(local))


def installation_error(config):
    if abs(config["mag_delta_xyz_m"][2]) > 1e-6:
        return "Fixed-height magazine stand must rest on the floor; vertical offset is infeasible"
    return ""


def place_candidate(stage, root, config, baseline):
    if reason := installation_error(config):
        raise ValueError(reason)
    dx = config["offset_m"] - baseline["offset_m"]
    for suffix in (ROBOT, CARRIAGE):
        attr = stage.GetPrimAtPath(root + suffix).GetAttribute("xformOp:translate")
        value = attr.Get()
        x = float(value[0]) + dx
        if suffix == CARRIAGE and not RAIL_X[0] + .30 <= x <= RAIL_X[1] - .30:
            raise ValueError("Carriage extends beyond the rail")
        attr.Set(Gf.Vec3d(x, value[1], value[2]))
    magazine = UsdGeom.Xformable(stage.GetPrimAtPath(root + MAG))
    translate = magazine.GetOrderedXformOps()[0]
    translate.Set(translate.Get() + Gf.Vec3d(*config["mag_delta_xyz_m"]))
    if config["mag_yaw_deg"]:
        # Rotate the assembly around its cassette centre, preserving the authored port pattern.
        cassette = stage.GetPrimAtPath(root + MAG + "/Cassette")
        pivot = cassette.GetAttribute("xformOp:translate").Get()
        magazine.AddTranslateOp(opSuffix="pivot").Set(Gf.Vec3d(*pivot))
        magazine.AddRotateZOp().Set(config["mag_yaw_deg"])
        magazine.AddTranslateOp(opSuffix="pivot", isInverseOp=True)
    # Carriage is stationary in this bench. Anchor at its exact production attachment pose.
    # A world anchor avoids applying a dynamic fixed constraint while the clone is initialized.
    joint = UsdPhysics.FixedJoint.Get(stage, root + ROBOT + "/Joints/root_joint")
    joint.GetBody0Rel().SetTargets([])
    joint.GetExcludeFromArticulationAttr().Set(False)
    joint.GetLocalPos0Attr().Set(Gf.Vec3f(*layout_position(stage, root + ROBOT + "/base_link")))
    authored_home(stage, root, config)


def localize(stage, root, old):
    root_path, old_path = Sdf.Path(root), Sdf.Path(old)
    for prim in Usd.PrimRange(stage.GetPrimAtPath(root)):
        for rel in prim.GetRelationships():
            targets = rel.GetTargets()
            remapped = [path.ReplacePrefix(old_path, root_path) if path.HasPrefix(old_path) and not path.HasPrefix(root_path) else path
                        for path in targets]
            if targets != remapped:
                rel.SetTargets(remapped)


def build_batch(stage, template, configs, baseline):
    from isaacsim.core.cloner import GridCloner
    layer = stage.GetRootLayer()
    layer.customLayerData = {"fastenNutAsset": "CompactFastenNut.usdc"}
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    UsdGeom.Xform.Define(stage, "/World")
    for spec in template.rootPrims:
        if spec.name != "World":
            Sdf.CopySpec(template, spec.path, layer, spec.path)
    Sdf.CopySpec(template, PHYSICS, layer, PHYSICS)
    cloner = GridCloner(spacing=16., stage=stage)
    cloner.define_base_env("/World/envs")
    paths = cloner.generate_paths("/World/envs/env", len(configs))
    stage.DefinePrim(paths[0], "Xform")
    for name in ("Live", "Floor", "RailLeft", "LeftFastenRobot", "LeftNutMagazine"):
        Sdf.CopySpec(template, "/World/" + name, layer, paths[0] + "/" + name)
    localize(stage, paths[0], "/World")
    if len(paths) > 1:
        cloner.clone(paths[0], paths, replicate_physics=False, copy_from_source=True)
        for path in paths[1:]:
            localize(stage, path, paths[0])
        cloner.filter_collisions(PHYSICS, "/World/CollisionGroups", paths)
    for root, config in zip(paths, configs):
        for prim in Usd.PrimRange(stage.GetPrimAtPath(root)):
            if prim.IsA(UsdPhysics.Joint):
                for rel in (UsdPhysics.Joint(prim).GetBody0Rel(), UsdPhysics.Joint(prim).GetBody1Rel()):
                    for target in rel.GetTargets():
                        if not target.HasPrefix(Sdf.Path(root)) or not stage.GetPrimAtPath(target):
                            raise RuntimeError(f"Nonlocal joint {prim.GetPath()} -> {target}")
            if prim.HasAPI(UsdPhysics.RigidBodyAPI) and str(prim.GetPath()).startswith(root + ROBOT):
                PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.)
        place_candidate(stage, root, config, baseline)
    return paths


class TrialController(FastenController):
    def __init__(self, task, candidate):
        self.candidate = candidate
        super().__init__(task, replace(Settings(), reload_rise_m=candidate["reload_rise_m"]),
                         return_to_park=False)

    def target_rotation(self, obs):
        index = self.candidate["phase_index"] or 0
        super().target_rotation(obs, symmetry_index=index)
        self.metrics["symmetry_deg"] = 72 * index

    def spawn_batch(self, obs):
        nuts, holds = super().spawn_batch(obs)
        for path in nuts:
            PhysxSchema.PhysxContactReportAPI.Apply(self.task.prim(path)).CreateThresholdAttr(0.)
        return nuts, holds

    def solve(self, obs, position, rotation, fallback=False):
        seed = self.candidate["ik_seed_deg"]
        if not (fallback and seed is not None):
            return super().solve(obs, position, rotation, fallback)
        q = self.arm.solve(np.zeros(3), obs.base.rotation.T @ (position-obs.base.xyz),
                           self.task.side, previous=np.deg2rad(seed), fallback=False,
                           rotation=obs.base.rotation.T @ rotation)
        if q is None:
            raise RuntimeError("Candidate IK seed did not converge")
        return q


def record_pose(task, origin, joint_deg):
    pose = task.get_world_pose(task.tcp, UsdGeom.XformCache())
    quat = Rotation.from_matrix(pose.rotation).as_quat(scalar_first=True)
    return {"xyz_m": (pose.xyz-origin).tolist(), "quaternion_wxyz": quat.tolist(),
            "joints_deg": joint_deg.tolist()}


def run_batch(app, template, configs, baseline, gui=False, on_result=None, timeout_s=TIMEOUT_S):
    import omni.usd
    import omni.physics.tensors as tensors
    from omni.physx import get_physx_simulation_interface
    from pxr import PhysicsSchemaTools
    from isaacsim.core.api import World
    from isaacsim.core.utils.viewports import set_camera_view

    context = omni.usd.get_context()
    started = time.perf_counter()
    context.new_stage()
    stage = context.get_stage()
    roots = build_batch(stage, template, configs, baseline)
    hz = PhysxSchema.PhysxSceneAPI(stage.GetPrimAtPath(PHYSICS)).GetTimeStepsPerSecondAttr().Get()
    dt = 1. / hz
    world = World(physics_dt=dt, rendering_dt=1./30, physics_prim_path=PHYSICS, set_defaults=False)
    sim = get_physx_simulation_interface()
    reports = []
    sub = sim.subscribe_contact_report_events(lambda headers, data: reports.extend(
        (PhysicsSchemaTools.intToSdfPath(header.collider0), PhysicsSchemaTools.intToSdfPath(header.collider1),
         min((data[i].separation for i in range(header.contact_data_offset,
                    header.contact_data_offset + header.num_contact_data)), default=0.))
        for header in headers if header.num_contact_data))
    runs = []
    try:
        if gui:
            UsdLux.DomeLight.Define(stage, "/World/PreviewLight").CreateIntensityAttr(700.)
            set_camera_view(eye=[8., 8., 5.], target=[3., 1., 1.])
        world.reset()
        for root, config in zip(roots, configs):
            task = FastenTask(stage, root=root)
            controller = TrialController(task, config)
            simulator_view = tensors.create_simulation_view("numpy")
            view = simulator_view.create_articulation_view(task.robot)
            if view.count != 1:
                raise RuntimeError(f"Missing articulation view for {task.robot}")
            indices = [view.shared_metatype.dof_names.index(f"joint_{i}") for i in range(1, 7)]
            origin = layout_position(stage, root)
            q = np.rad2deg(np.asarray(view.get_dof_positions()[0][indices], float))
            probe = FastenCell.__new__(FastenCell)
            probe.stage, probe.controllers = stage, [controller]
            probe.clearances, probe.metrics = None, {}
            runs.append(dict(root=root, config=config, task=task, controller=controller, view=view,
                             clearance_probe=probe,
                             simulator_view=simulator_view, indices=indices, origin=origin, previous=q,
                             total=np.zeros(6), peak_delta=np.zeros(6), peak_speed=np.zeros(6),
                             peak_accel=np.zeros(6), previous_speed=None, tcp_distance=0.,
                             previous_tcp=None, trajectory=[], stages={}, transitions={},
                             contact_pairs={}, front=None, done=False, published=False))
        for step in range(round(timeout_s*hz) + 1):
            sim_s = step * dt
            for run in runs:
                if run["done"]:
                    continue
                sample(run, sim_s, dt)
                if step == 0:
                    probe = run["clearance_probe"]
                    try:
                        probe.reload_clearance()
                    except RuntimeError as error:
                        run["contact_pairs"][f"HOME: {error}"] = 0.
                    finally:
                        probe.metrics.clear()
                controller = run["controller"]
                name = controller.state
                run["transitions"].setdefault(name, sim_s)
                if name not in run["stages"]:
                    run["stages"][name] = record_pose(run["task"], run["origin"], run["previous"])
                if run["contact_pairs"]:
                    finish(run, sim_s, "unexpected_contact", started)
                elif name == "FAILED":
                    finish(run, sim_s, controller.message, started)
                elif name == "DONE" and controller.operation == "fasten":
                    run["front"] = controller.result()
                    run["transitions"]["FRONT_DONE"] = sim_s
                    run["stages"]["FRONT_DONE"] = run["stages"].pop("DONE")
                    del run["transitions"]["DONE"]
                    controller.request_reload()
                elif name == "DONE":
                    finish(run, sim_s, "", started)
                elif step == round(timeout_s*hz):
                    finish(run, sim_s, "timeout", started)
                else:
                    controller.update(dt)
            for index, run in enumerate(runs):
                if run["done"] and not run["published"] and on_result:
                    on_result(index, run["record"])
                    run["published"] = True
            if all(run["done"] for run in runs):
                break
            reports.clear()
            world.step(render=False)
            for a, b, separation in reports:
                pair = tuple(map(str, (a, b)))
                for run in runs:
                    if run["done"]:
                        continue
                    robot = run["task"].robot + "/"
                    reloaded = run["root"] + "/ReloadedNuts/"
                    moving = tuple(p.startswith((robot, reloaded)) for p in pair)
                    if not any(moving):
                        continue
                    allow = False
                    if all(p.startswith(run["root"] + "/") for p in pair):
                        if all(moving):
                            # Retained original/reloaded nuts and their sockets are part of the same tool.
                            tool = lambda p: p.startswith(reloaded) or "/Head/" in p or "/link_6/" in p
                            links = [p.split("/link_")[1].split("/")[0] if "/link_" in p else None
                                     for p in pair]
                            adjacent = all(link and link.isdigit() for link in links) and abs(
                                int(links[0])-int(links[1])) <= 1
                            allow = (all(tool(p) for p in pair) or adjacent) and separation >= -.001
                        else:
                            nut = any("/Head/Axis_" in p and "/Nut/" in p for p in pair)
                            seat = any(p.startswith(run["root"] + "/Live/FL/") for p in pair)
                            allow = nut and seat and run["controller"].state in (
                                "ENGAGE", "RUN_DOWN", "SEAT", "RETRACT") and separation >= -.001
                    if not allow:
                        run["contact_pairs"].setdefault("|".join(pair), separation)
            if gui and step % 8 == 0:
                world.render()
        if gui:
            world.pause()
            world.render()
            while app.is_running():
                app.update()
        return [run["record"] for run in runs], time.perf_counter() - started
    finally:
        del sub
        world.stop()
        World.clear_instance()
        context.close_stage()
        app.update()


def sample(run, sim_s, dt):
    controller = run["controller"]
    q = np.rad2deg(np.asarray(run["view"].get_dof_positions()[0][run["indices"]], float))
    delta = q - run["previous"]
    speed = delta / dt
    if sim_s > 0:
        run["total"] += np.abs(delta)
        run["peak_delta"] = np.maximum(run["peak_delta"], np.abs(delta))
        run["peak_speed"] = np.maximum(run["peak_speed"], np.abs(speed))
        if run["previous_speed"] is not None:
            run["peak_accel"] = np.maximum(run["peak_accel"], np.abs(speed-run["previous_speed"])/dt)
        run["previous_speed"] = speed
    run["previous"] = q
    pose = run["task"].get_world_pose(run["task"].tcp, UsdGeom.XformCache())
    if run["previous_tcp"] is not None:
        run["tcp_distance"] += float(np.linalg.norm(pose.xyz-run["previous_tcp"]))
    run["previous_tcp"] = pose.xyz
    if round(sim_s/dt) % 8 == 0:
        if controller.operation == "reload":
            try:
                run["clearance_probe"].reload_clearance()
            except RuntimeError as error:
                run["contact_pairs"][str(error)] = 0.
        run["trajectory"].append([round(sim_s, 6), controller.state,
                                  np.rad2deg(controller.q).tolist(), q.tolist(),
                                  (pose.xyz-run["origin"]).tolist()])
    if np.any(np.deg2rad(q) < controller.arm.lower - 1e-4) or np.any(np.deg2rad(q) > controller.arm.upper + 1e-4):
        run["contact_pairs"]["joint_limit"] = 0.


def finish(run, sim_s, reason, started):
    task, controller, origin = run["task"], run["controller"], run["origin"]
    front = run["front"] or {}
    reload = controller.result() if controller.operation == "reload" else {}
    clearance = None
    min_clearance = run["clearance_probe"].metrics.get("reload_lane_clearance_mm")
    next_approach = {}
    if not reason:
        probe = run["clearance_probe"]
        probe.metrics.clear()
        try:
            probe.reload_clearance()
            clearance = probe.metrics["reload_lane_clearance_mm"]
        except RuntimeError as error:
            reason = str(error)
        try:
            obs = task.observe()
            position, rotation = controller.flange_goal(
                obs, obs.tips + obs.hub.rotation[:, 2]*controller.config.stand_off)
            goal = controller.solve(obs, position, rotation, fallback=True)
            points = controller.plan_motion(obs, goal)
            travel = [np.abs(end-start) for start, end in zip([controller.q, *points], points)]
            next_approach = {
                "reference": "same front hub from READY, kinematic estimate",
                "predicted_s": sum(max(1.2, float(np.max(1.5*q/(.70*controller.arm.speed)))) + .35 for q in travel),
                "joint_travel_deg": np.rad2deg(np.sum(travel, axis=0)).tolist(),
            }
        except (RuntimeError, ValueError) as error:
            next_approach = {"failure": str(error)}
    if not reason and (front.get("attached_nuts") != 5 or reload.get("loaded_nuts") != 5 or
                       front.get("seat_error_mm", math.inf) > .7):
        reason = "incomplete fastening/reload or excessive seating error"
    mag = task.get_world_pose(task.magazine, UsdGeom.XformCache())
    root_path = run["root"]
    layout = {
        "magazine_xyz_m": (mag.xyz-origin).tolist(),
        "magazine_cassette_center_xyz_m": (
            layout_position(task.stage, task.magazine + "/Cassette")-origin).tolist(),
        "magazine_quaternion_wxyz": Rotation.from_matrix(mag.rotation).as_quat(scalar_first=True).tolist(),
        "robot_base_xyz_m": (layout_position(task.stage, root_path + ROBOT)-origin).tolist(),
        "carriage_xyz_m": (layout_position(task.stage, root_path + CARRIAGE)-origin).tolist(),
        "hub_xyz_m": (layout_position(task.stage, root_path + HUB)-origin).tolist(),
    }
    if not reason:
        run["stages"]["HOME"] = run["stages"]["SETTLE"]
        run["stages"]["READY"] = run["stages"]["DONE"]
    run["done"] = True
    run["record"] = dict(candidate=run["config"], success=not reason, reason=reason, sim_s=sim_s,
                         wall_s=time.perf_counter()-started, front=front, reload=reload, layout=layout,
                         transitions_s=run["transitions"], poses=run["stages"],
                         joint_travel_deg=run["total"].tolist(),
                         peak_joint_step_deg=run["peak_delta"].tolist(),
                         peak_speed_deg_s=run["peak_speed"].tolist(),
                         peak_accel_deg_s2=run["peak_accel"].tolist(), tcp_travel_m=run["tcp_distance"],
                         ready_lane_clearance_mm=clearance, min_lane_clearance_mm=min_clearance,
                         next_approach=next_approach, contacts=run["contact_pairs"],
                         trajectory=run["trajectory"])
