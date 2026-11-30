"""Evaluate reach and existing planner collision checks before spending a PhysX trial."""
import numpy as np
from pxr import Usd

from bench import TrialController, place_candidate
from fastening import FastenTask


class AuthoredTask(FastenTask):
    def get_world_matrix(self, path, cache):
        return cache.GetLocalToWorldTransform(self.prim(path))


def screen(stage, candidate, baseline):
    session = stage.GetSessionLayer()
    session.Clear()
    with Usd.EditContext(stage, session):
        place_candidate(stage, "/World", candidate, baseline)
        task = AuthoredTask(stage)
        controller = TrialController(task, candidate)
        obs = task.observe()
        outward = obs.hub.rotation[:, 2]
        controller.target_rotation(obs)
        approach, rotation = controller.flange_goal(obs, obs.tips + outward*controller.config.stand_off)
        q = controller.solve(obs, approach, rotation, fallback=True)
        home_path = controller.plan_motion(obs, q)
        controller.q = q
        retreat, rotation = controller.flange_goal(obs, obs.tips + outward*.27)
        controller.q = controller.solve(obs, retreat, rotation)
        controller.enter("RELOAD_PLAN")
        controller.update_reload(0.)
        reload_path = controller.motion
        travel = np.zeros(6)
        time_s = 0.
        pairs = ((controller.park, home_path), (controller.q, reload_path + [controller.reload_pre]))
        for start, waypoints in pairs:
            for goal in waypoints:
                step = np.abs(goal-start)
                travel += step
                time_s += max(1.2, float(np.max(1.5*step/(.70*controller.arm.speed)))) + .35
                start = goal
        # Jacobian singular values use the same translation/rotation scaling as Arm.solve.
        fk = controller.arm.fk(np.zeros(3), q)
        target = fk[-1][0]
        jac = np.array([np.r_[np.cross(axis, target-position), .3*axis] for position, _, axis in fk]).T
        if np.linalg.matrix_rank(jac) < 6:
            raise RuntimeError("Rank-deficient approach Jacobian")
        sigma = float(np.linalg.svd(jac, compute_uv=False)[-1])
        return {"planned_motion_s": time_s, "planned_joint_travel_deg": np.rad2deg(travel).tolist(),
                "approach_jacobian_min_singular_value": sigma}
