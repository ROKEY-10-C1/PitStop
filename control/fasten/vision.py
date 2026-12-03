"""RGB-D observation consensus and socket error measurements."""

from copy import copy
from itertools import combinations
from io import BytesIO
import json
import sys
from time import perf_counter
from uuid import uuid4

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation

from control.fasten import config
from control.fasten.vision_geometry import angular_errors, camera_intrinsics, to_world
from control.fasten.pose_estimator import estimate, project, rigid_fit

def match_studs(points, reference):
    # The detector orders the five studs cyclically, with an arbitrary first stud.
    return min((np.roll(points, shift, axis=0) for shift in range(config.COUNT)),
               key=lambda candidate: np.max(np.linalg.norm(candidate - reference, axis=1)))


def observation_consensus(samples, settings, pose_type=None):
    """pose_type: 허브 자세를 담을 (xyz, rotation) 형. 없으면 fastening.Pose(pxr 필요). 비전 노드는 같은 모양의 형을 넘긴다."""
    Pose = pose_type
    if Pose is None:
        from cell_runtime.fasten.fastening import Pose

    limits = (settings.entry_error, settings.axis_error_deg, settings.pattern_error_deg)
    diagnostic = {
        "full_frames": len(samples),
        "required_frames": config.MIN_AGREEING_FRAMES,
        "limits": [1000 * limits[0], *limits[1:]],
        "reason": "FULL 프레임 부족",
    }
    agreed = []
    closest = float("inf")
    for group in combinations(samples, config.MIN_AGREEING_FRAMES):
        spread = axis = phase = 0.
        for (_, points_a, rotation_a), (_, points_b, rotation_b) in combinations(group, 2):
            spread = max(spread, float(np.max(np.linalg.norm(match_studs(points_b, points_a) - points_a, axis=1))))
            tilt, twist = angular_errors(rotation_a, rotation_b)
            axis, phase = max(axis, float(tilt)), max(phase, float(twist))
        ratios = [value / max(limit, np.finfo(float).eps) for value, limit in zip((spread, axis, phase), limits)]
        exceeded = [name for name, value, limit in
                    zip(("위치", "축", "위상"), (spread, axis, phase), limits) if value > limit]
        if max(ratios) < closest:
            closest = max(ratios)
            diagnostic.update(
                compared_frames=[index for index, _, _ in group],
                max_spread_mm=1000 * spread, max_axis_difference_deg=axis, max_phase_difference_deg=phase,
                reason=("허용 초과 · " + ", ".join(exceeded)) if exceeded else "최종 PCD 정합 실패",
            )
        if not exceeded:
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
            **diagnostic, "reason": "합의 통과",
            "compared_frames": [index for index, _, _ in group],
            "used_frames": [index for index, _, _ in group],
            "max_spread_mm": 1000 * spread,
            "max_axis_difference_deg": axis,
            "max_phase_difference_deg": phase,
        }
    return None, diagnostic


def detection_diagnostics(optical, optical_rotation, lens, intrinsics, reference):
    """Read-only evidence for the monitor, independent of target selection."""
    report = {
        "detected": optical.detected_feature_count,
        "failure_reason": optical.failure_reason,
        "diagnostics": optical.diagnostics,
        "processing_ms": optical.processing_time * 1000.,
        "overlays": [{"ellipse": [list(map(float, feature.ellipse[0])),
                                  list(map(float, feature.ellipse[1])), float(feature.ellipse[2])],
                      "box": list(map(int, feature.search_box)) if feature.search_box is not None else None}
                     for feature in optical.features],
    }
    if reference is not None:
        report["reference_px"] = project((reference.tips - lens) @ optical_rotation, intrinsics).tolist()
    if not optical.valid:
        return report
    world = to_world(optical, optical_rotation, lens)
    estimated_rotation = Rotation.from_quat(world.orientation_quaternion)
    hub_xyz = world.position_xyz - estimated_rotation.apply(config.HUB_TO_STUD_CENTER)
    indices = list(map(int, optical.measured_indices))
    report.update(
        hub_xyz_m=hub_xyz.tolist(), quaternion_xyzw=world.orientation_quaternion.tolist(),
        phase_deg=float(world.pattern_rotation), pcd_mm=float(1000 * optical.pcd_diameter),
        plane_rmse_mm=float(1000 * optical.plane_rmse),
        pattern_rmse_mm=float(1000 * optical.pattern_rmse),
        measured_indices=indices,
        measured_fit_mm=(1000 * np.linalg.norm(
            optical.measured_feature_points - optical.fitted_feature_points[indices], axis=1)).tolist(),
    )
    if reference is not None:
        _, assignment = linear_sum_assignment(np.linalg.norm(
            world.fitted_feature_points[:, None] - reference.tips[None, :], axis=2))
        tips = reference.tips[assignment]
        tilt, phase = angular_errors(estimated_rotation.as_matrix(), reference.hub.rotation)
        report.update(
            reference_hub_xyz_m=reference.hub.xyz.tolist(),
            reference_measured_mm=(1000 * np.linalg.norm(world.measured_feature_points - tips[indices], axis=1)).tolist(),
            reference_fitted_mm=(1000 * np.linalg.norm(world.fitted_feature_points - tips, axis=1)).tolist(),
            reference_hub_error_mm=(1000 * (hub_xyz - reference.hub.xyz)).tolist(),
            reference_axis_deg=float(tilt), reference_phase_deg=float(phase),
        )
    return report


def reliable_hub_center(result):
    """Recover the hub center in optical coordinates for observation motion only."""
    if (not result.valid or result.detected_feature_count < 3
            or not 0 <= result.pattern_rmse <= config.OBSERVATION_CENTER_MAX_FIT_RMSE_M
            or not 0 <= result.plane_rmse <= config.DetectionSettings().cap_plane_rmse_limit
            or -result.normal_vector[2] < np.cos(np.deg2rad(config.OBSERVATION_CENTER_MAX_TILT_DEG))):
        return None
    center = result.position_xyz - Rotation.from_quat(result.orientation_quaternion).apply(
        config.HUB_TO_STUD_CENTER)
    expected_depth = config.DEFAULT_OBSERVATION_DISTANCE + config.HUB_TO_STUD_CENTER[2]
    if (np.all(np.isfinite(center))
            and abs(center[2] - expected_depth) <= config.OBSERVATION_CENTER_DEPTH_TOLERANCE_M):
        return center
    return None


def observation_center(centers, intrinsics, optical_rotation):
    if len(centers) < config.OBSERVATION_CENTER_MIN_FRAMES:
        return None
    spread = max(np.linalg.norm(a - b) for a, b in combinations(centers, 2))
    if spread > config.OBSERVATION_CENTER_MAX_SPREAD_M:
        return None
    center = np.median(centers, axis=0)
    error_px = project(center[None, :], intrinsics)[0] - intrinsics[:2, 2]
    return {
        "center_error_px": error_px.tolist(),
        "world_shift_m": (optical_rotation[:, :2] @ center[:2]).tolist(),
        "center_frames": len(centers),
        "center_spread_mm": float(1000 * spread),
    }


def capture_target(controller, camera_path, resolution, timestamp, publish_frame, attempt=1):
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
    k = camera_intrinsics(width, height, camera.GetFocalLengthAttr().Get(), camera.GetHorizontalApertureAttr().Get())

    samples, centers, frames, attached = [], [], [], []
    target, consensus = observation_consensus(samples, controller.config)
    try:
        reference = task.observe(truth=True)
    except RuntimeError:
        reference = None
    started = perf_counter()
    product = rep.create.render_product(str(camera_path), resolution, force_new=True)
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
            optical = result
            center = reliable_hub_center(optical)
            if center is not None:
                centers.append(center)
            if result.quality == "FULL":
                result = to_world(result, rotation, xyz)
                orientation = Rotation.from_quat(result.orientation_quaternion).as_matrix()
                samples.append((index, result.fitted_feature_points, orientation))
                target, consensus = observation_consensus(samples, controller.config)
            measured = project(optical.measured_feature_points, k) if optical.valid else []
            fitted = project(optical.fitted_feature_points, k) if optical.valid else []
            agreed = project((target[1] - xyz) @ rotation, k) if target is not None else []
            diagnostics = detection_diagnostics(optical, rotation, xyz, k, reference)
            frames.append({"quality": optical.quality, "reason": optical.failure_reason,
                           **{key: value for key, value in diagnostics.items()
                              if key not in ("overlays", "reference_px", "failure_reason")}})
            publish_frame(rgb[..., :3], depth.reshape(height, width), measured, fitted, agreed,
                          {"index": index, "attempt": attempt, "quality": optical.quality,
                           "detected": optical.detected_feature_count,
                           "hub_center_px": project(center[None, :], k)[0].tolist()
                           if center is not None else None, **consensus})
            if target is not None:
                break
    finally:
        for annotator in reversed(attached):
            annotator.detach([product.path])
        product.destroy()
    return target, {"frames": frames, **consensus, "wall_time_s": perf_counter() - started,
                    "centering": observation_center(centers, k, rotation)}


def start_fastening(controller, target):
    from cell_runtime.fasten.fastening import FastenController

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
    """Diagnose each nut in socket order at the current physics step, in millimetres."""
    obs = task.observe(truth=True)
    outward = obs.hub.rotation[:, 2]
    tips = obs.tips if kind == "entry" else obs.seats
    sockets = np.array([nut.xyz for nut in obs.nuts])
    distances = np.linalg.norm(sockets[:, None] - tips[None, :], axis=2)
    _, indices = linear_sum_assignment(distances)
    tips = tips[indices]
    a, b = sockets - sockets.mean(axis=0), tips - tips.mean(axis=0)
    phase = np.degrees(np.arctan2(np.cross(a, b) @ outward, np.sum(a * b, axis=1)))
    metrics = {
        **_nut_position_metrics(sockets - tips, outward),
        "axis_deg": float(np.degrees(np.arccos(np.clip(-obs.tcp.rotation[:, 2] @ outward, -1., 1.)))),
        "max_phase_deg": float(np.max(np.abs(phase))),
    }
    if task.vision_target is not None:
        measured = task.observe()
        vision_positions = measured.tips if kind == "entry" else measured.seats
        distances = np.linalg.norm(sockets[:, None] - vision_positions[None, :], axis=2)
        _, vision_indices = linear_sum_assignment(distances)
        metrics.update({f"vision_{name}": value for name, value in
                        _nut_position_metrics(sockets - vision_positions[vision_indices],
                                              measured.hub.rotation[:, 2]).items()})
    return metrics


def _nut_position_metrics(delta, outward):
    axial = 1000 * (delta @ outward)
    lateral = np.linalg.norm(1000 * delta - axial[:, None] * outward, axis=1)
    metrics = {
        "max_position_mm": float(np.max(np.hypot(axial, lateral))),
        "max_axial_mm": float(np.max(np.abs(axial))),
        "max_lateral_mm": float(np.max(lateral)),
    }
    for i, (along, across) in enumerate(zip(axial, lateral), start=1):
        metrics[f"nut_{i}_axial_mm"] = float(along)
        metrics[f"nut_{i}_lateral_mm"] = float(across)
    return metrics


class VisionPublisher:
    """Publish the detector's own frames and results from the Isaac Jazzy process."""

    def __enter__(self):
        self.enabled = False
        self.node = self.context = None
        try:
            import rclpy
            from rclpy.context import Context
            from sensor_msgs.msg import CompressedImage
            from std_msgs.msg import String

            self.ros, self.image_type, self.state_type = rclpy, CompressedImage, String
            self.context = Context()
            rclpy.init(context=self.context)
            self.node = rclpy.create_node("cn7_fasten_vision", context=self.context)
            qos = config.monitor_qos()
            self.images = self.node.create_publisher(CompressedImage, config.MONITOR_FRAME_TOPIC, qos)
            self.states = self.node.create_publisher(String, config.MONITOR_STATE_TOPIC, qos)
            self.enabled = True
        except Exception as error:
            self.disable(error)
        return self

    def __exit__(self, *_):
        try:
            if self.node is not None:
                self.node.destroy_node()
        except Exception as error:
            self.disable(error)
        finally:
            try:
                if self.context is not None:
                    self.ros.try_shutdown(context=self.context)
            except Exception as error:
                self.disable(error)

    def disable(self, error):
        self.enabled = False
        print(f"Vision monitor transport unavailable: {error}", file=sys.stderr, flush=True)

    def state(self, corner, state, message="", **details):
        if not self.enabled:
            return
        try:
            if state == "HOME":
                self.session = uuid4().hex
                self.observation_status = {}
            self.observation_status.update(details)
            data = json.dumps(dict(session=self.session, corner=corner, state=state, message=message,
                                   **self.observation_status))
            self.states.publish(self.state_type(data=data))
        except Exception as error:
            self.disable(error)

    def frame(self, rgb, depth, measured, fitted, agreed, metadata):
        if not self.enabled:
            return
        try:
            packet = BytesIO()
            np.savez_compressed(packet, rgb=rgb, depth=depth, measured=measured, fitted=fitted,
                                agreed=agreed, metadata=json.dumps(dict(session=self.session, **metadata)))
            msg = self.image_type(format=config.MONITOR_FRAME_FORMAT, data=packet.getvalue())
            self.images.publish(msg)
        except Exception as error:
            self.disable(error)
