"""SDG 출력(isaac/tire_station)을 Anomalib Folder 형식으로 바꾼다.

학습은 정상 이미지만, 시험은 정상 + 결함(마스크 포함)이다. 이미지 가운데를 높이 크기의
정사각형으로 자른 뒤 --size로 줄인다(타이어는 항상 화면 가운데 근처에 있다).
--crop tire는 metadata의 타이어 위치(params.x, y)를 화면에 투영해 타이어 둘레만 자른다(inspection/view.py).
맵 판별에 쓸 때는 view.CROP을 학습과 같게 둔다.

    python3 services/vision/tire_judge/anomaly/prepare.py --train-src <정상 SDG> --test-src <결함 SDG(--masks)> \
        --out <anomaly 데이터> --size 512 [--crop tire [--camera-x 10.4]]

결과:
    <out>/train/good/*.png
    <out>/test/good/*.png
    <out>/test/defect/*.png         (모든 결함 종류를 한 폴더에)
    <out>/mask/defect/*.png         (같은 파일 이름, 결함 255)
    <out>/test_classes.csv          (파일 이름 -> 결함 종류, 종류별 평가용)
"""

from __future__ import annotations

import argparse
import csv
import json
import statistics
import sys
from pathlib import Path

import numpy as np
from PIL import Image

REPO = Path(__file__).resolve().parents[4]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from services.vision.tire_judge import view  # noqa: E402


def center_square(width: int, height: int):
    """가운데 정사각형 crop 상자(left, top, right, bottom)."""
    side = min(width, height)
    left = (width - side) // 2
    top = (height - side) // 2
    return left, top, left + side, top + side


def crop_resize(image: Image.Image, size: int, resample=Image.Resampling.BILINEAR, box=None):
    """box(left, top, right, bottom)가 없으면 가운데 정사각형."""
    return image.crop(box or center_square(*image.size)).resize((size, size), resample)


def tire_square(record, width: int, height: int, camera_x: float):
    """metadata 한 줄의 타이어 위치 -> 타이어 중심 crop 상자(left, top, right, bottom)."""
    p = record["params"]
    left, top, side = view.tire_box(width, height, p["focal_length"], p["x"] - record.get("camera_x", camera_x),
                                    p.get("y", 0.0))
    return left, top, left + side, top + side


def guess_camera_x(records) -> float:
    """camera_x가 없는 옛 metadata: SDG가 타이어 x를 카메라 x ± 0.10 m 균등으로 뽑았으니 가운데값."""
    return statistics.median(r["params"]["x"] for r in records)


def read_metadata(root: Path):
    with (root / "metadata.jsonl").open(encoding="utf-8") as f:
        return [json.loads(line) for line in f if line.strip()]


def _visible_defect(record) -> str | None:
    """bbox가 실제로 잡힌 결함 종류. 결함이 가려져 박스가 없으면 정상으로 본다."""
    boxes = record.get("boxes") or []
    return boxes[0]["class"] if boxes else None


def prepare(train_src: Path, test_src: Path, out: Path, size: int,
            max_train: int | None = None, mask_min_pixels: int = 1, crop: str = "center",
            camera_x: float | None = None):
    for sub in ("train/good", "test/good", "test/defect", "mask/defect"):
        (out / sub).mkdir(parents=True, exist_ok=True)

    train_recs, test_recs = read_metadata(train_src), read_metadata(test_src)
    cams = {}
    for name, recs in (("train", train_recs), ("test", test_recs)):
        cams[name] = camera_x if camera_x is not None else guess_camera_x(recs)
        if crop == "tire" and camera_x is None and not all("camera_x" in r for r in recs):
            print(f"{name}: camera_x 없음 -> 타이어 x 가운데값 {cams[name]:.3f} m", flush=True)

    def box(rec, image, split):
        return tire_square(rec, *image.size, cams[split]) if crop == "tire" else None

    n_train = 0
    for rec in train_recs:
        if _visible_defect(rec) is not None:
            continue  # 학습셋에는 결함이 섞이면 안 된다.
        if max_train is not None and n_train >= max_train:
            break
        img = Image.open(train_src / rec["image"]).convert("RGB")
        crop_resize(img, size, box=box(rec, img, "train")).save(out / "train/good" / f"tr_{rec['frame']:06d}.png")
        n_train += 1

    rows = []
    for rec in test_recs:
        name = f"te_{rec['frame']:06d}.png"
        raw = Image.open(test_src / rec["image"]).convert("RGB")
        rbox = box(rec, raw, "test")
        img = crop_resize(raw, size, box=rbox)
        cls = _visible_defect(rec)
        mask_path = test_src / Path(rec["image"].replace("images/", "masks/", 1))
        mask = None
        if cls is not None and mask_path.is_file():
            mask = crop_resize(Image.open(mask_path).convert("L"), size, Image.Resampling.NEAREST, rbox)
            if int((np.asarray(mask) > 127).sum()) < mask_min_pixels:
                cls = None  # 줄인 뒤 결함 픽셀이 사라지면 정상으로 둔다.
        if cls is None:
            img.save(out / "test/good" / name)
            rows.append((name, "good"))
        else:
            if mask is None:
                raise FileNotFoundError(f"결함 프레임에 마스크가 없다: {mask_path} (--masks로 생성)")
            img.save(out / "test/defect" / name)
            mask.save(out / "mask/defect" / name)
            rows.append((name, cls))

    with (out / "test_classes.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(("image", "class"))
        w.writerows(rows)
    counts = {}
    for _, c in rows:
        counts[c] = counts.get(c, 0) + 1
    return n_train, counts


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--train-src", type=Path, required=True)
    p.add_argument("--test-src", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--size", type=int, default=512)
    p.add_argument("--max-train", type=int, default=None)
    p.add_argument("--crop", choices=("center", "tire"), default="center")
    p.add_argument("--camera-x", type=float, default=None,
                   help="SDG 카메라 x(m). metadata에 camera_x가 없을 때. 없으면 타이어 x 가운데값")
    args = p.parse_args(argv)
    n_train, counts = prepare(args.train_src, args.test_src, args.out, args.size, args.max_train,
                              crop=args.crop, camera_x=args.camera_x)
    print(f"train good {n_train}, test {counts} -> {args.out}", flush=True)


if __name__ == "__main__":
    main()
