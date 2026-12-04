"""비전 계산 함수(2026-12-02). 비전 노드와 Isaac 안(CN7_VISION_REMOTE=0)이 같은 함수를 부른다.

입력은 (arrays: dict[str, ndarray], meta: dict), 반환은 JSON으로 보낼 수 있는 dict다.
pxr·omni 없이 돈다(체결 fastening.Pose 대신 같은 모양의 _Pose를 쓴다).

- fasten_frame: 체결 손목 D455 한 장 → 스터드 추정(estimate) → World 변환 → 지금까지 표본과 3프레임 합의
- mount_wheel:  장착 손목 D405 한 장(벨트 위 휠) → 휠 원점·회전각(WHEEL_MODE)
- mount_stud:   장착 손목 D405 한 장(허브 34 mm 앞) + 레이저 상대 측정 → 스터드 위상
"""
from __future__ import annotations

import os
import sys
from dataclasses import dataclass
from time import perf_counter
from types import SimpleNamespace

import numpy as np

_REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
_MOUNT_VISION = os.path.join(_REPO, "common", "mount", "vision")


def _paths():
    for p in (_REPO, _MOUNT_VISION):
        if p not in sys.path:
            sys.path.insert(0, p)


@dataclass(frozen=True)
class _Pose:
    xyz: np.ndarray
    rotation: np.ndarray


def fasten_frame(a, meta):
    """arrays: rgb, depth, k, rotation(광학→World), xyz(렌즈), samples_idx (n,), samples_pts (n,5,3), samples_rot (n,3,3)
    meta: time_ns, frame, limits [entry_error m, axis_error_deg, pattern_error_deg]"""
    _paths()
    from scipy.spatial.transform import Rotation
    from common.fasten import config
    from common.fasten.pose_estimator import estimate, project
    from common.fasten.vision import observation_consensus, reliable_hub_center
    from common.fasten.vision_geometry import to_world

    result = estimate(config.ObservationMode.FASTEN, a["rgb"], a["depth"], a["k"], int(meta["time_ns"]))
    out = {
        "record": {"quality": result.quality, "initial_studs": result.initial_stud_count,
                   "recovered_studs": result.recovered_stud_count,
                   "matched_studs": result.detected_feature_count if result.valid else 0,
                   "detected": result.detected_feature_count,
                   "processing_ms": round(result.processing_time * 1000, 3),
                   "failure_reason": result.failure_reason, "diagnostics": result.diagnostics},
        "center": None, "sample": None, "target": None, "consensus": None,
    }
    if meta.get("display"):
        points = result.measured_feature_points
        out["tips_px"] = [] if points is None else project(points, a["k"])
    center = reliable_hub_center(result)
    if center is not None:
        out["center"] = np.asarray(center, float)
    if result.quality != "FULL":
        return out
    world = to_world(result, a["rotation"], a["xyz"])
    orientation = Rotation.from_quat(world.orientation_quaternion).as_matrix()
    samples = [(int(i), p, r) for i, p, r in zip(a.get("samples_idx", ()), a.get("samples_pts", ()),
                                                  a.get("samples_rot", ()))]
    samples.append((int(meta["frame"]), world.fitted_feature_points, orientation))
    out["sample"] = {"pts": world.fitted_feature_points, "rot": orientation}
    lim = meta["limits"]
    settings = SimpleNamespace(entry_error=lim[0], axis_error_deg=lim[1], pattern_error_deg=lim[2])
    target, diagnostic = observation_consensus(samples, settings, pose_type=_Pose)
    out["consensus"] = {**diagnostic, "agreed": target is not None}
    if target is not None:
        hub, tips = target
        out["target"] = {"hub_xyz": hub.xyz, "hub_rot": hub.rotation, "tips": tips}
    return out


def _num(res, name, default):
    """res.<name>이 없거나 None(검출 실패)이면 default. 속성이 None이면 getattr 기본값이 안 쓰여 float(None)으로 죽었다."""
    value = getattr(res, name, None) if res is not None else None
    return default if value is None else float(value)


def mount_wheel(a, meta):
    """arrays: rgb, depth, k, R_cam, p_cam (Isaac 쪽 gripper_camera가 보내는 순서)"""
    _paths()
    from wrist_estimate import estimate_shot
    origin, spin, res = estimate_shot((a["rgb"], a["depth"], a["k"], a["R_cam"], a["p_cam"]))
    return {"origin": None if origin is None else np.asarray(origin, float),
            "spin_deg": None if spin is None else float(spin),
            "failure_reason": getattr(res, "failure_reason", "no frame") if origin is None else "",
            "detected_feature_count": int(getattr(res, "detected_feature_count", 0) or 0),
            "pattern_rmse": _num(res, "pattern_rmse", -1.),
            "processing_time": _num(res, "processing_time", 0.)}


def mount_stud(a, meta):
    """arrays: depth, k, R_cam, p_cam, RG, oG, R_GW, p_GW, e_G, n_G, studs (5,·)  meta: gap(m), tol(없으면 기본)"""
    _paths()
    import stud_phase
    kw = {"tol": meta["tol"]} if "tol" in meta else {}
    meas, diag = stud_phase.measure(a["depth"], a["k"], a["R_cam"], a["p_cam"], a["RG"], a["oG"], a["R_GW"],
                                    a["p_GW"], a["e_G"], a["n_G"], float(meta["gap"]), list(a["studs"]), **kw)
    return {"meas": None if meas is None else float(meas), "diag": diag}


FUNCTIONS = {"fasten_frame": fasten_frame, "mount_wheel": mount_wheel, "mount_stud": mount_stud}


def run(fn, arrays, meta):
    """이름으로 계산하고 걸린 시간(ms)을 같이 돌려준다."""
    t0 = perf_counter()
    result = FUNCTIONS[fn](arrays, meta)
    return result, (perf_counter() - t0) * 1000.


def warmup():
    """노드 시작 때 무거운 import를 미리 한다(첫 요청이 늦지 않게)."""
    _paths()
    import wrist_estimate  # noqa: F401
    import stud_phase  # noqa: F401
    import wheel_mode  # noqa: F401
    from common.fasten import pose_estimator, vision  # noqa: F401
