"""체결 비전 합의 뒤 체결 시작 — 합의된 허브 자세로 접근 위상을 고른다(Isaac 프로세스 전용).
순수 계산(합의·진단·중심)은 control/fasten/vision.py에 있고 비전 노드도 그것을 쓴다."""
from copy import copy

import numpy as np
from scipy.spatial.transform import Rotation

from control.fasten import config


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
