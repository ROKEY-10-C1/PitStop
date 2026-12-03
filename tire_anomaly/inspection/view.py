"""배출구 카메라 영상 -> 모델 입력(학습 데이터와 같은 화각·크기). Isaac 쪽과 판별 노드가 같이 쓴다.

학습 데이터(prepare.py)는 23 mm 카메라 1920x1080의 가운데 정사각형을 PIL bilinear로 512 px로 줄였다
(CROP="center"). CROP="tire"는 아래 tire_view를 쓴다.
맵 카메라는 18 mm라 가운데를 18/23만큼 먼저 잘라 화각을 맞춘다. 축소 방식까지 같아야 점수가 맞는다
(2026-12-01: 1080 px을 모델 전처리에 바로 넣었더니 정상도 전부 NG).
"""

from __future__ import annotations

import numpy as np

TRAIN_FOCAL = 23.0
MAP_FOCAL = 18.0
VIEW_SIZE = 512


def match_focal(rgb: np.ndarray, src_focal=MAP_FOCAL, dst_focal=TRAIN_FOCAL) -> np.ndarray:
    """초점거리가 짧은 영상의 가운데를 잘라 학습 화각에 맞춘다."""
    if dst_focal <= src_focal:
        return rgb
    h, w = rgb.shape[:2]
    keep = src_focal / dst_focal
    ch, cw = int(round(h * keep)), int(round(w * keep))
    y0, x0 = (h - ch) // 2, (w - cw) // 2
    return rgb[y0:y0 + ch, x0:x0 + cw]


# 타이어 중심 crop(CROP="tire"): 타이어 월드 위치를 화면에 투영해 그 둘레의 고정 크기(CROP_SIDE_M) 정사각형을 자른다.
# 가운데 crop은 맵 촬영 구간(x ±0.20 m)의 끝에서 타이어 가장자리를 잘랐고(학습 SDG는 ±0.10 m), 타이어가 화면의
# 약 65%만 차지했다. 타이어 크기 기준으로 자르면 초점거리 차이도 함께 맞춰진다.
# 카메라: 벨트 윗면 위 2.0 m에서 수직 아래, 화면 위 = 월드 -x, 화면 오른쪽 = 월드 +y(scene._camera,
# isaac/scene_build/build.py). 2026-12-01 10.10.0.1 SDG에서 x +0.10 m가 화면 아래 약 116 px(23 mm)로 확인.
CROP = "center"                 # "center" | "tire". 모델을 학습한 crop과 같아야 한다(바꾸면 재학습)
APERTURE_MM = 20.955            # USD 기본 horizontalAperture (두 카메라 모두 따로 정하지 않음)
CAMERA_DEPTH_M = 1.80           # 카메라 -> 타이어 윗면(벨트 위 2.0 m - 타이어 폭 약 0.2 m)
CROP_SIDE_M = 0.72              # R15·R16·R17 바깥지름 약 0.634 m + 여유


def tire_box(width: int, height: int, focal: float, dx: float, dy: float,
             side_m: float = CROP_SIDE_M, depth_m: float = CAMERA_DEPTH_M):
    """카메라 중심 기준 타이어 위치(dx, dy m) -> 화면 안으로 밀어 넣은 정사각형 (left, top, side) px."""
    f_px = focal / APERTURE_MM * width
    side = min(int(round(side_m * f_px / depth_m)), width, height)
    cx = width / 2 + f_px * dy / depth_m
    cy = height / 2 + f_px * dx / depth_m
    left = int(round(min(max(cx - side / 2, 0), width - side)))
    top = int(round(min(max(cy - side / 2, 0), height - side)))
    return left, top, side


def tire_view(rgb: np.ndarray, focal: float, dx: float, dy: float = 0.0, size=VIEW_SIZE) -> np.ndarray:
    """타이어 중심 crop -> PIL bilinear size px."""
    from PIL import Image

    h, w = rgb.shape[:2]
    left, top, side = tire_box(w, h, focal, dx, dy)
    square = np.ascontiguousarray(rgb[top:top + side, left:left + side, :3])
    return np.asarray(Image.fromarray(square).resize((size, size), Image.Resampling.BILINEAR))


def is_model_view(rgb: np.ndarray, size=VIEW_SIZE) -> bool:
    """이미 모델 입력으로 만든 영상인가(Isaac이 잘라 보낸 512x512)."""
    return rgb.shape[0] == rgb.shape[1] == size


def model_input(rgb: np.ndarray, src_focal=MAP_FOCAL, size=VIEW_SIZE) -> np.ndarray:
    """화각 맞춤 -> 가운데 정사각형 -> PIL bilinear size px. 이미 그 크기면 그대로."""
    from PIL import Image

    if is_model_view(rgb, size):
        return np.ascontiguousarray(rgb[..., :3])
    rgb = match_focal(rgb, src_focal)
    h, w = rgb.shape[:2]
    side = min(h, w)
    y0, x0 = (h - side) // 2, (w - side) // 2
    square = np.ascontiguousarray(rgb[y0:y0 + side, x0:x0 + side, :3])
    return np.asarray(Image.fromarray(square).resize((size, size), Image.Resampling.BILINEAR))


def view_box(box_px, width: int, height: int, src_focal=MAP_FOCAL, min_keep=0.5):
    """원본 화면의 박스 (x0, y0, x1, y1) px -> model_input(CROP="center") 영상 기준 0~1 박스.

    model_input과 같은 순서(화각 맞춤 -> 가운데 정사각형)로 옮긴다. 절반 넘게 잘리면 None.
    """
    keep = src_focal / TRAIN_FOCAL if TRAIN_FOCAL > src_focal else 1.0
    ch, cw = (int(round(height * keep)), int(round(width * keep))) if keep < 1 else (height, width)
    fy, fx = (height - ch) // 2, (width - cw) // 2
    side = min(ch, cw)
    top, left = fy + (ch - side) // 2, fx + (cw - side) // 2
    x0, y0, x1, y1 = (float(v) for v in box_px)
    area = max(0.0, x1 - x0) * max(0.0, y1 - y0)
    cx0, cy0 = max(x0 - left, 0.0), max(y0 - top, 0.0)
    cx1, cy1 = min(x1 - left, side), min(y1 - top, side)
    kept = max(0.0, cx1 - cx0) * max(0.0, cy1 - cy0)
    if area <= 0 or kept / area < min_keep:
        return None
    return [cx0 / side, cy0 / side, cx1 / side, cy1 / side]
