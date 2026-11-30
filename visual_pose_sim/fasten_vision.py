"""Single-frame RGB-D target and FL socket error measurements."""

from copy import copy

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation

import config
from evaluator import hub_position, to_world
from pose_estimator import estimate


def capture_target(controller, camera_path, resolution, timestamp):
    import omni.physics.tensors as tensors
    import omni.replicator.core as rep
    from pxr import UsdGeom

    task = controller.task
    camera = UsdGeom.Camera.Get(task.stage, camera_path)
    cache = UsdGeom.XformCache()
    relative = cache.ComputeRelativeTransform(camera.GetPrim(), task.prim(task.flange))[0]
    base = task.get_world_pose(task.robot + "/base_link", cache)
    sim_view = tensors.create_simulation_view("numpy")
    arm = sim_view.create_articulation_view(task.robot)
    indices = [arm.shared_metatype.dof_names.index(f"joint_{i}") for i in range(1, 7)]
    q = np.asarray(arm.get_dof_positions()[0], dtype=float)[indices]
    flange_xyz, flange_rotation, _ = controller.arm.fk(np.zeros(3), q)[-1]
    xyz = base.point(flange_xyz + flange_rotation @ np.array(relative.ExtractTranslation()))
    rotation = base.rotation @ flange_rotation @ task._rotation_matrix(relative) @ np.diag([1., -1., -1.])
    width, height = resolution
    f = width * camera.GetFocalLengthAttr().Get() / camera.GetHorizontalApertureAttr().Get()
    k = np.array([[f, 0., width / 2], [0., f, height / 2], [0., 0., 1.]])

    product = rep.create.render_product(str(camera_path), resolution, force_new=True)
    rgb_annotator = rep.AnnotatorRegistry.get_annotator("rgb")
    depth_annotator = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
    try:
        rgb_annotator.attach([product.path])
        depth_annotator.attach([product.path])
        rep.orchestrator.step(rt_subframes=4, delta_time=0., pause_timeline=False)
        rgb = np.asarray(rgb_annotator.get_data()).copy()
        depth = np.asarray(depth_annotator.get_data(), dtype=np.float32).copy()
    finally:
        depth_annotator.detach([product.path])
        rgb_annotator.detach([product.path])
        product.destroy()

    if (rgb.dtype != np.uint8 or rgb.shape not in ((height, width, 3), (height, width, 4))
            or depth.shape not in ((height, width), (height, width, 1))
            or not np.any(np.isfinite(depth) & (depth > 0))):
        raise RuntimeError(f"Unexpected RGB-D buffer shapes: RGB {rgb.shape}, depth {depth.shape}")
    result = estimate(config.ObservationMode.FASTEN, rgb[..., :3], depth.reshape(height, width), k, timestamp)
    return vision_geometry(to_world(result, rotation, xyz))


def vision_geometry(result):
    from fastening import Pose

    if result.quality != "FULL":
        raise RuntimeError(f"RGB-D {result.quality}: {result.failure_reason or 'Five studs required'}")
    rotation = Rotation.from_quat(result.orientation_quaternion).as_matrix()
    return Pose(hub_position(result), rotation), result.fitted_feature_points


def start_fastening(controller, target):
    from fastening import FastenController

    controller.task.vision_target = target
    obs = controller.task.observe()
    controller.wheel_ready(obs)
    for nut, rotor, offset in zip(obs.nuts, obs.rotors, controller.task.hold_offsets):
        if np.linalg.norm(nut.xyz - rotor.point(offset)) > controller.config.entry_error:
            raise RuntimeError("Loaded nut pose does not match its retention")
    planner = copy(controller)
    planner.metrics = {}
    candidates = []
    for index in range(config.COUNT):
        FastenController.target_rotation(planner, obs, symmetry_index=index)
        tips = obs.tips[planner.mapping] + obs.hub.rotation[:, 2] * controller.config.stand_off
        position, rotation = planner.flange_goal(obs, tips)
        turn = Rotation.from_matrix(obs.flange.rotation.T @ rotation).magnitude()
        candidates.append((turn, index, position, rotation))
    for turn, index, position, rotation in sorted(candidates, key=lambda item: item[0]):
        try:
            goal = controller.solve(obs, position, rotation)
            motion = controller.plan_motion(obs, goal, allow_detour=False)
        except (RuntimeError, ValueError):
            continue
        FastenController.target_rotation(controller, obs, symmetry_index=index)
        controller.queue_motion(motion)
        controller.enter("APPROACH")
        return float(np.degrees(turn))
    raise RuntimeError("No reachable direct approach among the five RGB-D fastening phases")


def score(task, kind):
    obs = task.observe(truth=True)
    outward = obs.hub.rotation[:, 2]
    tips = obs.tips if kind == "entry" else obs.seats
    sockets = np.array([nut.xyz for nut in obs.nuts])
    distances = np.linalg.norm(sockets[:, None] - tips[None, :], axis=2)
    _, indices = linear_sum_assignment(distances)
    tips = tips[indices]
    a, b = sockets - sockets.mean(axis=0), tips - tips.mean(axis=0)
    phase = np.degrees(np.arctan2(np.cross(a, b) @ outward, np.sum(a * b, axis=1)))
    return {
        "max_position_mm": float(1000 * np.max(np.linalg.norm(sockets - tips, axis=1))),
        "axis_deg": float(np.degrees(np.arccos(np.clip(-obs.tcp.rotation[:, 2] @ outward, -1., 1.)))),
        "max_phase_deg": float(np.max(np.abs(phase))),
    }
