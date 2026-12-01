"""Observation-only ALIGN. All target poses entering this module come from RGB-D."""

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from wheel_fasten_sim.config import COUNT, PATTERN, PERIOD_DEG
from wheel_fasten_sim.vision_geometry import angular_errors, to_world

from vision_alignment_demo import settings as cfg

FLIP_Z = np.diag([1., -1., -1.])
SYMMETRIES = Rotation.from_euler("z", np.arange(COUNT) * PERIOD_DEG, degrees=True).as_matrix()


@dataclass(frozen=True)
class Target:
    center: np.ndarray
    rotation: np.ndarray


@dataclass(frozen=True)
class Alignment:
    center_m: float
    normal_deg: float
    phase_deg: float
    distance_m: float

    def within_deadband(self):
        return (self.center_m <= cfg.CENTER_DEADBAND_M
                and max(self.normal_deg, self.phase_deg) <= cfg.ANGLE_DEADBAND_DEG
                and abs(self.distance_m - cfg.DEFAULT_OBSERVATION_DISTANCE) <= cfg.DISTANCE_DEADBAND_M)


def world_target(result, optics):
    world = to_world(result, optics.rotation, optics.xyz)
    return Target(world.position_xyz, Rotation.from_quat(world.orientation_quaternion).as_matrix())


def same_target(a, b, position_limit, angle_limit):
    return a is not None and b is not None and (
        np.linalg.norm(a.center - b.center) <= position_limit
        and max(angular_errors(a.rotation, b.rotation)) <= angle_limit)


class TargetFilter:
    def __init__(self):
        self.target = None
        self.pending = None

    def missing(self):
        self.pending = None

    def update(self, target):
        previous = self.target
        if previous is None:
            self.target = target
        else:
            near = same_target(previous, target, cfg.JUMP_M, cfg.JUMP_DEG)
            if not near and not same_target(self.pending, target, cfg.JUMP_AGREEMENT_M, cfg.JUMP_AGREEMENT_DEG):
                self.pending = target
                return None
            # Unwrap the ambiguous first vertex before blending rotations in World.
            differences = Rotation.from_matrix((target.rotation @ SYMMETRIES) @ previous.rotation.T)
            delta = differences.as_rotvec()[np.argmin(differences.magnitude())]
            weight = cfg.POSE_ALPHA if near else 1.
            center = previous.center + weight * (target.center - previous.center)
            rotation = Rotation.from_rotvec(weight * delta).as_matrix() @ previous.rotation
            self.target = Target(center, rotation)
        self.pending = None
        return self.target

    def predicted_optical(self, optics):
        if self.target is None:
            return None
        points = PATTERN @ self.target.rotation.T + self.target.center
        return (points - optics.xyz) @ optics.rotation


class Align:
    def __init__(self, arm, base, socket_phase, view_point):
        self.arm = arm
        self.base = base
        self.view_point = view_point
        self.socket_rotation = Rotation.from_euler("z", socket_phase).as_matrix()
        self.speed = np.minimum(arm.speed, np.deg2rad(cfg.ARM_SPEED_DEG_S))

    def errors(self, target, flange, optics):
        axis = optics.rotation[:, 2]
        offset = target.center - optics.xyz
        center_error = np.linalg.norm(offset - axis * (offset @ axis))
        pattern = flange.rotation @ self.socket_rotation @ FLIP_Z
        normal_error, phase_error = angular_errors(pattern, target.rotation)
        return Alignment(center_error, normal_error, phase_error, np.linalg.norm(offset))

    def solve(self, target, previous, flange):
        base = self.base
        rotations = target.rotation @ SYMMETRIES @ FLIP_Z @ self.socket_rotation.T
        angular_distance = Rotation.from_matrix(rotations @ flange.rotation.T).magnitude()
        previous = np.clip(previous, self.arm.lower, self.arm.upper)
        best, cost = None, np.inf
        for index in np.argsort(angular_distance):
            # A solution's total joint travel must at least cover the flange rotation.
            if angular_distance[index] > np.sqrt(len(previous)) * cost + .002:
                break
            rotation = rotations[index]
            position = target.center - rotation @ self.view_point
            q = self.arm.solve(np.zeros(3), base.rotation.T @ (position - base.xyz), 1,
                               previous=previous, fallback=False, rotation=base.rotation.T @ rotation)
            if q is None or not np.all(np.isfinite(q)):
                continue
            angles = q[-1] + 2 * np.pi * np.arange(-1, 2)
            angles = angles[(angles >= self.arm.lower[-1]) & (angles <= self.arm.upper[-1])]
            if len(angles):
                q[-1] = min(angles, key=lambda angle: abs(angle - previous[-1]))
            if np.any(q < self.arm.lower) or np.any(q > self.arm.upper):
                continue
            travel = np.linalg.norm(q - previous)
            if travel < cost:
                best, cost = q, travel
        return best

    def interpolate(self, command, goal, dt):
        delta = goal - command
        fraction = 1. / max(1., np.max(np.abs(delta) / (self.speed * dt)))
        return np.clip(command + fraction * delta, self.arm.lower, self.arm.upper)
