"""손목 카메라 한 장의 계산(순수 numpy·scipy, Isaac 불필요): 찍은 RGB-D → WHEEL_MODE로 잰 World 휠 원점·회전각.

캡처는 isaac/cell_runtime/mount/gripper_camera.py(Isaac 안), 이 계산은 비전 노드(services/vision/vision_service)도 쓴다."""
import math
import os

import numpy as np
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))

# USD 카메라(x 오른쪽, y 위, −z 앞) → 광학(x 오른쪽, y 아래, z 앞)
USD_FROM_OPTICAL = np.diag([1., -1., -1.])


def save_shot(shot, save):
    """확인용: 찍은 영상(시야·손가락 가림)을 save_rgb.png·save_depth.png로. 비전 노드로 계산을 보내도 그림은 셀 PC에 남긴다."""
    if shot is None:
        return
    rgb, depth = shot[0], shot[1]
    try:
        import cv2
        os.makedirs(os.path.dirname(save), exist_ok=True)
        cv2.imwrite(save + "_rgb.png", np.ascontiguousarray(np.asarray(rgb)[..., 2::-1]))
        d = np.nan_to_num(np.asarray(depth, np.float32), nan=.6, posinf=.6)
        u8 = (255 * (1 - np.clip((d - .15) / .45, 0, 1))).astype(np.uint8)
        cv2.imwrite(save + "_depth.png", cv2.applyColorMap(u8, cv2.COLORMAP_JET))
    except Exception as error:
        print("WRIST png", error, flush=True)


def estimate_shot(shot, save=None):
    """찍은 RGB-D 한 장(grab/capture_frames 반환) → WHEEL_MODE로 잰 World 휠 원점·회전각(°)과 PoseResult. 실패면 (None, None, result)."""
    from scipy.spatial.transform import Rotation
    if _HERE not in sys.path:
        sys.path.insert(0, _HERE)
    from wheel_mode import estimate_wheel, wheel_origin
    if shot is None:
        return None, None, None
    rgb, depth, k, R_cam, p_cam = shot
    if save is not None:
        save_shot(shot, save)
    if getattr(rgb, "ndim", 0) != 3 or getattr(depth, "ndim", 0) != 2:
        return None, None, None
    R = R_cam @ USD_FROM_OPTICAL                       # 광학 → World
    outward = R.T @ np.array([0., 0., 1.])             # 누운 휠 바깥면 = World 위
    res = estimate_wheel(rgb, depth, k, outward=outward)
    if not res.valid:
        return None, None, res
    origin = R @ wheel_origin(res) + p_cam
    x = R @ Rotation.from_quat(res.orientation_quaternion).as_matrix()[:, 0]
    return origin, math.degrees(math.atan2(x[1], x[0])), res
