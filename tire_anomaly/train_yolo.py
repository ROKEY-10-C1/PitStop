"""SDG YOLO 데이터(generate.py 출력)로 결함 종류 검출 모델을 학습한다(ultralytics).

이상 탐지(PatchCore)는 "정상과 다르다"만 알려 주므로, 불량 종류(scratch/hole/wrong_material/deformation)와
위치는 이 YOLO가 맡는다.

    ~/anomaly_venv/bin/pip install ultralytics
    ~/anomaly_venv/bin/python -B tire_anomaly/train_yolo.py --data ~/tire_sdg_run/output/run_v2 \
        --out ~/yolo_runs --epochs 60 --imgsz 1280

- 학습/검증은 프레임 번호로 9:1로 나눈다(같은 seed 데이터라 섞여도 되지만 고정해 재현한다). 이미지는 복사하지 않고
  목록 파일(train.txt, val.txt)만 만든다.
- 기본(--view model)은 맵 판별과 같은 화면으로 바꿔 학습한다: 1920x1080의 가운데 정사각형을 512 px로 줄인
  영상(inspection/view.model_input과 같음)과 그에 맞춘 라벨. 맵의 Isaac이 판별 노드에 보내는 영상이 이것이라
  학습·판정에서 결함 크기와 구도가 같다. imgsz는 640.
- 결과: <out>/<name>/weights/best.pt, results.csv, 검증 mAP
"""
from __future__ import annotations

import argparse
from pathlib import Path

CLASSES = ("scratch", "hole", "wrong_material", "deformation")


def square_box(cx, cy, w, h, width, height):
    """원본 정규화 박스 -> 가운데 정사각형(height x height) 기준 정규화 박스. 절반 넘게 잘리면 None."""
    side = min(width, height)
    left, top = (width - side) / 2, (height - side) / 2
    x0, x1 = (cx - w / 2) * width - left, (cx + w / 2) * width - left
    y0, y1 = (cy - h / 2) * height - top, (cy + h / 2) * height - top
    area = max(0.0, x1 - x0) * max(0.0, y1 - y0)
    cx0, cx1, cy0, cy1 = max(0.0, x0), min(side, x1), max(0.0, y0), min(side, y1)
    kept = max(0.0, cx1 - cx0) * max(0.0, cy1 - cy0)
    if area <= 0 or kept / area < 0.5:
        return None
    return ((cx0 + cx1) / 2 / side, (cy0 + cy1) / 2 / side, (cx1 - cx0) / side, (cy1 - cy0) / side)


def model_view_dataset(data: Path, out: Path, size: int = 512):
    """SDG(1920x1080) -> 가운데 정사각형 size px 영상 + 변환한 YOLO 라벨(out/images, out/labels)."""
    from PIL import Image
    img_dir, lab_dir = out / "images", out / "labels"
    img_dir.mkdir(parents=True, exist_ok=True)
    lab_dir.mkdir(parents=True, exist_ok=True)
    n = 0
    for f in sorted((data / "images" / "train").glob("*.png")):
        dst = img_dir / f.name
        im = Image.open(f).convert("RGB")
        W, H = im.size
        if not dst.exists():
            side = min(W, H)
            l, t = (W - side) // 2, (H - side) // 2
            im.crop((l, t, l + side, t + side)).resize((size, size), Image.Resampling.BILINEAR).save(dst)
        rows = []
        lab = data / "labels" / "train" / (f.stem + ".txt")
        for line in (lab.read_text().splitlines() if lab.exists() else []):
            parts = line.split()
            if len(parts) != 5:
                continue
            b = square_box(*map(float, parts[1:]), W, H)
            if b:
                rows.append(f"{parts[0]} " + " ".join(f"{v:.6f}" for v in b))
        (lab_dir / (f.stem + ".txt")).write_text("\n".join(rows) + ("\n" if rows else ""))
        n += 1
    return out


def write_split(data: Path, out: Path, val_every: int = 10, image_dir: Path | None = None):
    images = sorted((image_dir or data / "images" / "train").glob("*.png"))
    if not images:
        raise FileNotFoundError(f"{data}/images/train 에 PNG가 없다")
    val = [p for i, p in enumerate(images) if i % val_every == 0]
    train = [p for i, p in enumerate(images) if i % val_every != 0]
    out.mkdir(parents=True, exist_ok=True)
    (out / "train.txt").write_text("\n".join(str(p) for p in train) + "\n")
    (out / "val.txt").write_text("\n".join(str(p) for p in val) + "\n")
    yaml = out / "tire_defects.yaml"
    yaml.write_text(f"path: {out}\ntrain: train.txt\nval: val.txt\nnc: {len(CLASSES)}\n"
                    "names:\n" + "".join(f"  - {c}\n" for c in CLASSES))
    return yaml, len(train), len(val)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--data", type=Path, required=True, help="generate.py 출력 폴더(images/train, labels/train)")
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--model", default="yolo11s.pt")
    p.add_argument("--epochs", type=int, default=60)
    p.add_argument("--imgsz", type=int, default=640)
    p.add_argument("--view", choices=("model", "full"), default="model",
                   help="model: 가운데 정사각형 512(맵 판별 영상과 같음), full: 원본 1920x1080")
    p.add_argument("--batch", type=float, default=0.6, help="정수면 배치 크기, 0~1이면 GPU 메모리 비율(자동)")
    p.add_argument("--name", default="tire_defects")
    args = p.parse_args(argv)

    image_dir = None
    if args.view == "model":
        image_dir = model_view_dataset(args.data, args.out / "data_512") / "images"
    yaml, n_train, n_val = write_split(args.data, args.out, image_dir=image_dir)
    print(f"train {n_train}, val {n_val} -> {yaml}", flush=True)
    from ultralytics import YOLO
    batch = int(args.batch) if args.batch >= 1 else args.batch
    model = YOLO(args.model)
    model.train(data=str(yaml), epochs=args.epochs, imgsz=args.imgsz, batch=batch, project=str(args.out),
                name=args.name, exist_ok=True, workers=4, patience=20, plots=True,
                fliplr=0.5, flipud=0.5, degrees=180.0, mosaic=0.5)
    metrics = model.val(data=str(yaml), imgsz=args.imgsz, split="val")
    print("mAP50", round(float(metrics.box.map50), 4), "mAP50-95", round(float(metrics.box.map), 4), flush=True)
    for i, name in enumerate(CLASSES):
        try:
            print(f"  {name}: mAP50 {float(metrics.box.ap50[i]):.4f}", flush=True)
        except Exception:
            pass


if __name__ == "__main__":
    main()
