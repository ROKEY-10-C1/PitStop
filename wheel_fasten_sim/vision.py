"""RGB-D observation consensus and socket error measurements."""

from copy import copy
from itertools import combinations
from io import BytesIO
import json
from time import perf_counter
from uuid import uuid4

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation

from wheel_fasten_sim import config
from wheel_fasten_sim.vision_geometry import angular_errors, to_world
from wheel_fasten_sim.pose_estimator import estimate, project, rigid_fit

def match_studs(points, reference):
    # The detector orders the five studs cyclically, with an arbitrary first stud.
    return min((np.roll(points, shift, axis=0) for shift in range(config.COUNT)),
               key=lambda candidate: np.max(np.linalg.norm(candidate - reference, axis=1)))


def observation_consensus(samples, settings):
    from fastening import Pose

    agreed = []
    for group in combinations(samples, config.MIN_AGREEING_FRAMES):
        spread = axis = phase = 0.
        for (_, points_a, rotation_a), (_, points_b, rotation_b) in combinations(group, 2):
            spread = max(spread, float(np.max(np.linalg.norm(match_studs(points_b, points_a) - points_a, axis=1))))
            tilt, twist = angular_errors(rotation_a, rotation_b)
            axis, phase = max(axis, float(tilt)), max(phase, float(twist))
        if (spread <= settings.entry_error and axis <= settings.axis_error_deg
                and phase <= settings.pattern_error_deg):
            agreed.append((spread, axis, phase, group))

    for spread, axis, phase, group in sorted(agreed, key=lambda item: item[:3]):
        reference, normal = group[0][1], group[0][2][:, 2]
        median = np.median([match_studs(points, reference) for _, points, _ in group], axis=0)
        fit = rigid_fit(median, config.PATTERN, normal)
        if fit is None:
            continue
        center, rotation, _ = fit
        tips = config.PATTERN @ rotation.T + center
        hub = Pose(center - rotation @ config.HUB_TO_STUD_CENTER, rotation)
        return (hub, tips), {
            "used_frames": [index for index, _, _ in group],
            "max_spread_mm": 1000 * spread,
            "max_axis_difference_deg": axis,
            "max_phase_difference_deg": phase,
        }
    return None, {}


def capture_target(controller, camera_path, resolution, timestamp, publish_frame):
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

    started = perf_counter()
    product = rep.create.render_product(str(camera_path), resolution, force_new=True)
    samples, frames, attached = [], [], []
    target, consensus = None, {}
    try:
        rgb_annotator = rep.AnnotatorRegistry.get_annotator("rgb")
        depth_annotator = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
        for annotator in (rgb_annotator, depth_annotator):
            annotator.attach([product.path])
            attached.append(annotator)
        for index in range(1, config.MAX_OBSERVATION_FRAMES + 1):
            rep.orchestrator.step(rt_subframes=config.RENDER_SUBFRAMES, delta_time=0., pause_timeline=False)
            rgb = np.asarray(rgb_annotator.get_data())
            depth = np.asarray(depth_annotator.get_data(), dtype=np.float32)
            if (rgb.dtype != np.uint8 or rgb.shape not in ((height, width, 3), (height, width, 4))
                    or depth.shape not in ((height, width), (height, width, 1))
                    or not np.any(np.isfinite(depth) & (depth > 0))):
                frames.append({"quality": "INVALID", "reason": "Missing or invalid RGB-D buffer"})
                continue
            result = estimate(config.ObservationMode.FASTEN, rgb[..., :3], depth.reshape(height, width), k, timestamp)
            frames.append({"quality": result.quality, "detected": result.detected_feature_count,
                           "diagnostics": result.diagnostics})
            optical = result
            if result.quality == "FULL":
                result = to_world(result, rotation, xyz)
                orientation = Rotation.from_quat(result.orientation_quaternion).as_matrix()
                samples.append((index, result.fitted_feature_points, orientation))
                target, consensus = observation_consensus(samples, controller.config)
            measured = project(optical.measured_feature_points, k) if optical.valid else []
            fitted = project(optical.fitted_feature_points, k) if optical.valid else []
            agreed = project((target[1] - xyz) @ rotation, k) if target is not None else []
            publish_frame(rgb[..., :3], depth.reshape(height, width), measured, fitted, agreed,
                          {"index": index, "quality": optical.quality, **consensus})
            if target is not None:
                break
    finally:
        for annotator in reversed(attached):
            annotator.detach([product.path])
        product.destroy()
    return target, {"frames": frames, **consensus, "wall_time_s": perf_counter() - started}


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


class VisionPublisher:
    """Publish the detector's own frames and results from the Isaac Jazzy process."""

    def __enter__(self):
        import rclpy
        from sensor_msgs.msg import CompressedImage
        from std_msgs.msg import String

        self.ros, self.image_type, self.state_type = rclpy, CompressedImage, String
        rclpy.init()
        try:
            self.node = rclpy.create_node("cn7_fasten_vision")
            qos = config.monitor_qos()
            self.images = self.node.create_publisher(CompressedImage, config.MONITOR_FRAME_TOPIC, qos)
            self.states = self.node.create_publisher(String, config.MONITOR_STATE_TOPIC, qos)
        except BaseException:
            if hasattr(self, "node"):
                self.node.destroy_node()
            rclpy.try_shutdown()
            raise
        return self

    def __exit__(self, *_):
        self.node.destroy_node()
        self.ros.try_shutdown()

    def state(self, corner, state, message=""):
        if state == "HOME":
            self.session = uuid4().hex
        data = json.dumps(dict(session=self.session, corner=corner, state=state, message=message))
        self.states.publish(self.state_type(data=data))

    def frame(self, rgb, depth, measured, fitted, agreed, metadata):
        packet = BytesIO()
        np.savez_compressed(packet, rgb=rgb, depth=depth, measured=measured, fitted=fitted,
                            agreed=agreed, metadata=json.dumps(dict(session=self.session, **metadata)))
        msg = self.image_type(format=config.MONITOR_FRAME_FORMAT, data=packet.getvalue())
        self.images.publish(msg)
