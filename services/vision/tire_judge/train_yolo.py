"""SDG YOLO 데이터(generate.py 출력)로 결함 종류 검출 모델을 학습한다(ultralytics).

이상 탐지(PatchCore)는 "정상과 다르다"만 알려 주므로, 불량 종류(scratch/hole/wrong_material/deformation)와
위치는 이 YOLO가 맡는다.

    # ultralytics는 판별 venv(venvs/judge, bash setup.sh judge)에 들어 있다
    venvs/judge/bin/python -B services/vision/tire_judge/train_yolo.py --data ~/tire_sdg_run/output/run_v2 \
        --out ~/yolo_runs --epochs 60 --imgsz 1280

- 학습/검증은 타이어 단위로 9:1로 나눈다(2026-12-04). 한 타이어의 여러 장(capNNNN_<장>_<태그>)과, 같은 시드로 다시 찍은
  묶음(v2·v3)의 같은 번호 타이어는 한쪽에만 들어간다. 사진 단위로 나누면 같은 타이어가 양쪽에 들어가 검증이 부풀고 best.pt가 틀어진다. 이미지는 복사하지 않고
  목록 파일(train.txt, val.txt)만 만든다.
- 기본(--view model)은 맵 판별과 같은 화면으로 바꿔 학습한다: 1920x1080의 가운데 정사각형을 512 px로 줄인
  영상(inspection/view.model_input과 같음)과 그에 맞춘 라벨. 맵의 Isaac이 판별 노드에 보내는 영상이 이것이라
  학습·판정에서 결함 크기와 구도가 같다. imgsz는 640.
- --background DIR: 결함 없는 사진(맵 카메라 정상 사진 등)을 라벨 없이 학습에만 더한다. SDG에 없는 휠·바닥·벨트를
  결함으로 잡지 않게 한다(2026-12-01 맵 시험에서 5스포크 휠과 벨트 옆 바닥을 hole·wrong_material로 잡음).
- 결과: <out>/<name>/weights/best.pt, results.csv, 검증 mAP
"""
from __future__ import annotations

import argparse
import re
from pathlib import Path

CLASSES = ("scratch", "hole", "wrong_material", "deformation", "wheel_scratch", "wheel_hole",
           "crack", "foreign_object", "wheel_corrosion")   # 뒤에만 더한다(SDG 라벨 번호 유지)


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


def tire_key(path: Path) -> str:
    """사진이 속한 타이어. capture_map.py 이름 cap0012_3_p9.png → cap0012(묶음·폴더와 무관하게 같은 번호는 한 타이어로 본다).
    이 형식이 아니면(SDG 프레임 등) 파일 이름 그대로 한 장이 한 단위다."""
    m = re.match(r"(.+?)_\d+_p\d+$", path.stem)
    return m.group(1) if m else path.stem


def write_split(data: Path | None, out: Path, val_every: int = 10, image_dir: Path | None = None, background=(),
                images=None):
    """images를 주면 그것을(라벨 있는 추가 데이터만으로 학습), 아니면 SDG 폴더를 9:1로 나눈다."""
    if images is None:
        images = sorted((image_dir or data / "images" / "train").glob("*.png"))
    if not images:
        raise FileNotFoundError(f"{data}/images/train 에 PNG가 없다")
    groups = sorted({tire_key(p) for p in images})
    val_keys = {k for i, k in enumerate(groups) if i % val_every == 0}
    val = [p for p in images if tire_key(p) in val_keys]
    train = [p for p in images if tire_key(p) not in val_keys] + list(background)
    out.mkdir(parents=True, exist_ok=True)
    (out / "train.txt").write_text("\n".join(str(p) for p in train) + "\n")
    (out / "val.txt").write_text("\n".join(str(p) for p in val) + "\n")
    yaml = out / "tire_defects.yaml"
    yaml.write_text(f"path: {out}\ntrain: train.txt\nval: val.txt\nnc: {len(CLASSES)}\n"
                    "names:\n" + "".join(f"  - {c}\n" for c in CLASSES))
    return yaml, len(train), len(val)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--data", type=Path, default=None,
                   help="generate.py 출력 폴더(images/train, labels/train). 없으면 --extra만으로 학습·검증(9:1)")
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--model", default="yolo11s.pt")
    p.add_argument("--epochs", type=int, default=60)
    p.add_argument("--imgsz", type=int, default=640)
    p.add_argument("--view", choices=("model", "full"), default="model",
                   help="model: 가운데 정사각형 512(맵 판별 영상과 같음), full: 원본 1920x1080")
    p.add_argument("--batch", type=float, default=0.6, help="정수면 배치 크기, 0~1이면 GPU 메모리 비율(자동)")
    p.add_argument("--name", default="tire_defects")
    p.add_argument("--extra", type=Path, action="append", default=[],
                   help="라벨 있는 추가 학습 폴더(images/**.png + labels/**.txt, 예: capture_map.py 출력). 학습에만 더함")
    p.add_argument("--background", type=Path, action="append", default=[],
                   help="결함 없는 PNG 폴더(라벨 없이 학습에만 더함). 여러 번 줄 수 있다")
    args = p.parse_args(argv)

    image_dir = None
    extra = [f for d in args.extra for f in sorted((d / "images").rglob("*.png"))]
    background = [f for d in args.background for f in sorted(d.glob("*.png"))]
    if args.data is None:
        if not extra:
            p.error("--data나 --extra가 필요하다")
        yaml, n_train, n_val = write_split(None, args.out, background=background, images=extra)
    else:
        if args.view == "model":
            image_dir = model_view_dataset(args.data, args.out / "data_512") / "images"
        yaml, n_train, n_val = write_split(args.data, args.out, image_dir=image_dir, background=background + extra)
    if background:
        print(f"배경(결함 없음) {len(background)}장 포함", flush=True)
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
