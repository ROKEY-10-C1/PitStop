from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
import pytest
from PIL import Image

REPO = Path(__file__).resolve().parents[3]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from services.vision.tire_judge.anomaly import benchmark, prepare  # noqa: E402


def test_auroc_matches_known_values():
    assert benchmark.auroc([0, 0, 1, 1], [0.1, 0.2, 0.8, 0.9]) == pytest.approx(1.0)
    assert benchmark.auroc([0, 0, 1, 1], [0.9, 0.8, 0.2, 0.1]) == pytest.approx(0.0)
    assert benchmark.auroc([0, 1, 0, 1], [0.5, 0.5, 0.5, 0.5]) == pytest.approx(0.5)
    assert benchmark.auroc([0, 0, 1], [0.1, 0.4, 0.35]) == pytest.approx(0.5)


def test_per_class_auroc_uses_good_as_negatives():
    classes = {"a": "good", "b": "good", "c": "hole", "d": "scratch"}
    out = benchmark.per_class_auroc(["a", "b", "c", "d"], [0.1, 0.2, 0.9, 0.15], classes)
    assert out == {"hole": pytest.approx(1.0), "scratch": pytest.approx(0.5)}


def test_center_square_crop():
    assert prepare.center_square(1920, 1080) == (420, 0, 1500, 1080)
    assert prepare.center_square(100, 100) == (0, 0, 100, 100)


def _fake_sdg(root: Path, frames):
    (root / "images/train").mkdir(parents=True)
    (root / "masks/train").mkdir(parents=True)
    with (root / "metadata.jsonl").open("w") as meta:
        for i, cls in enumerate(frames):
            Image.new("RGB", (192, 108), (i, i, i)).save(root / f"images/train/{i:06d}.png")
            mask = np.zeros((108, 192), np.uint8)
            if cls:
                mask[50:60, 90:100] = 255
            Image.fromarray(mask).save(root / f"masks/train/{i:06d}.png")
            boxes = [{"class": cls, "xywh": [0.5, 0.5, 0.1, 0.1]}] if cls else []
            params = {"x": 10.4, "y": 0.0, "wheel": "R16", "defect": cls}     # prepare.py --crop tire가 읽는 위치
            meta.write(json.dumps({"frame": i, "image": f"images/train/{i:06d}.png", "boxes": boxes,
                                   "params": params}) + "\n")


def test_prepare_splits_normal_and_defects(tmp_path):
    _fake_sdg(tmp_path / "train", [None, None, "hole"])
    _fake_sdg(tmp_path / "test", [None, "scratch", "hole"])
    n_train, counts = prepare.prepare(tmp_path / "train", tmp_path / "test", tmp_path / "out", 32)

    out = tmp_path / "out"
    assert n_train == 2  # 결함 프레임은 학습셋에서 뺀다
    assert counts == {"good": 1, "scratch": 1, "hole": 1}
    assert sorted(p.name for p in (out / "test/defect").iterdir()) == \
        sorted(p.name for p in (out / "mask/defect").iterdir())
    assert Image.open(out / "train/good/tr_000000.png").size == (32, 32)
    assert np.asarray(Image.open(out / "mask/defect/te_000001.png")).max() == 255


def test_prepare_map_splits_by_pass(tmp_path):
    from services.vision.tire_judge.anomaly import prepare_map
    src = tmp_path / "src"
    for label, names in (("good", ["a_p1.png", "b_p2.png", "c_p3.png"]), ("defect", ["d_p1.png", "e_p3.png"])):
        (src / label).mkdir(parents=True)
        for n in names:
            Image.new("RGB", (8, 8)).save(src / label / n)
    counts = prepare_map.split(src, tmp_path / "out", {1, 2})
    assert counts == {"train_good": 2, "test_good": 1, "test_defect": 2}
    assert prepare_map.pass_of("car1_FL_0_3_p12.png") == 12


def test_tire_square_follows_tire_and_stays_inside():
    rec = {"params": {"x": 10.5, "y": 0.0, "focal_length": 23.0}, "camera_x": 10.4}
    left, top, right, bottom = prepare.tire_square(rec, 1920, 1080, camera_x=0.0)
    assert right - left == bottom - top == round(0.72 * 23 / 20.955 * 1920 / 1.80)
    assert (top + bottom) / 2 == pytest.approx(540 + 23 / 20.955 * 1920 * 0.1 / 1.80, abs=1)  # +x -> 화면 아래
    assert (left + right) / 2 == pytest.approx(960, abs=1)
    far = {"params": {"x": 11.0, "y": 0.0, "focal_length": 23.0}}
    assert prepare.tire_square(far, 1920, 1080, camera_x=10.4)[3] == 1080            # 화면 안으로 밀림
    assert prepare.guess_camera_x([{"params": {"x": v}} for v in (10.3, 10.4, 10.5)]) == 10.4


def test_threshold_points():
    out = benchmark.threshold_points([0, 0, 1, 1], [0.1, 0.4, 0.3, 0.9])
    assert out["no_false_ng"]["threshold"] > 0.4 and out["no_false_ng"]["defect_recall"] == 0.5
    assert out["no_miss"] == {"threshold": 0.3, "good_false_ng": 0.5}


def test_yolo_square_box():
    from services.vision.tire_judge.train_yolo import square_box
    # 1920x1080 가운데(420~1500) 안의 박스 -> 정사각형 좌표
    b = square_box(0.5, 0.5, 0.1, 0.1, 1920, 1080)
    assert b == pytest.approx((0.5, 0.5, 192 / 1080, 0.1))
    assert square_box(0.05, 0.5, 0.05, 0.1, 1920, 1080) is None     # 왼쪽 밖
