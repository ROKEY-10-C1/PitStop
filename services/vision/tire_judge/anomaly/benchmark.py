"""정상 타이어로만 학습하는 이상 탐지 모델들을 같은 데이터로 비교한다(Anomalib 2.x).

    ~/anomaly_venv/bin/python services/vision/tire_judge/anomaly/benchmark.py --data <prepare.py 결과> \
        --out <결과 폴더> --models patchcore,padim,efficient_ad,fastflow --size 512

모델마다 학습 -> 시험 -> 예측을 돌려 다음을 남긴다.
    <out>/results.json, <out>/results.md   전체·결함 종류별 image AUROC, pixel AUROC, 시간
    <out>/<model>/heatmaps/*.png           종류별 몇 장의 원본 | 히트맵 | 정답 마스크
    <out>/<model>/scores.csv               시험 장별 점수(판별 노드 --threshold 정할 때)
--sizes patchcore=512 처럼 모델별 입력 크기를 바꿀 수 있다.
"""

from __future__ import annotations

import argparse
import csv
import json
import time
import traceback
from pathlib import Path

import numpy as np

MODELS = {
    # name: (anomalib class name, 생성자 인자, 학습 설정). 순서대로 돈다.
    "padim": ("Padim", {}, {"max_epochs": 1}),
    # 메모리 뱅크가 학습 패치 전부를 GPU에 담는다: 512 px·250장에서 약 6 GB가 모자랐다(Isaac GUI와 공유) -> 384 px
    "patchcore": ("Patchcore", {"coreset_sampling_ratio": 0.01}, {"max_epochs": 1, "size": 384}),
    "fastflow": ("Fastflow", {}, {"max_epochs": 30}),
    # DINOv2 ViT 기반 재구성. 이미지 크기는 패치 14의 배수여야 해 518을 쓴다.
    "dinomaly": ("Dinomaly", {}, {"max_steps": 2000, "size": 518}),
    # 학습 보조로 imagenette(1.56 GB)를 처음 한 번 내려받는다(느리면 수십 분) -> 맨 뒤
    "efficient_ad": ("EfficientAd", {}, {"max_steps": 3000, "train_batch_size": 1}),
}


def auroc(labels, scores):
    """순위 기반 AUROC(동점은 평균 순위). sklearn 없이도 같은 값이 나온다."""
    labels = np.asarray(labels, dtype=bool)
    scores = np.asarray(scores, dtype=float)
    n_pos, n_neg = int(labels.sum()), int((~labels).sum())
    if n_pos == 0 or n_neg == 0:
        return float("nan")
    order = scores.argsort(kind="mergesort")
    ranks = np.empty(len(scores), dtype=float)
    sorted_scores = scores[order]
    i = 0
    while i < len(scores):
        j = i
        while j + 1 < len(scores) and sorted_scores[j + 1] == sorted_scores[i]:
            j += 1
        ranks[order[i:j + 1]] = (i + j) / 2 + 1
        i = j + 1
    return float((ranks[labels].sum() - n_pos * (n_pos + 1) / 2) / (n_pos * n_neg))


def threshold_points(labels, scores):
    """장 단위 임계값 후보. 정상을 하나도 NG로 안 보는 값과 불량을 하나도 놓치지 않는 값, 그때의 상대 오류."""
    labels = np.asarray(labels, dtype=bool)
    scores = np.asarray(scores, dtype=float)
    good, bad = scores[~labels], scores[labels]
    if good.size == 0 or bad.size == 0:
        return {}
    no_false_ng = float(np.nextafter(good.max(), np.inf))     # 점수 >= 임계값이면 NG
    no_miss = float(bad.min())
    return {
        "no_false_ng": {"threshold": no_false_ng, "defect_recall": float((bad >= no_false_ng).mean())},
        "no_miss": {"threshold": no_miss, "good_false_ng": float((good >= no_miss).mean())},
    }


def per_class_auroc(names, scores, classes):
    """정상 대 결함 종류별 image AUROC."""
    by_name = dict(zip(names, scores))
    good = [by_name[n] for n, c in classes.items() if c == "good" and n in by_name]
    out = {}
    for cls in sorted({c for c in classes.values() if c != "good"}):
        bad = [by_name[n] for n, c in classes.items() if c == cls and n in by_name]
        out[cls] = auroc([0] * len(good) + [1] * len(bad), good + bad)
    return out


def read_classes(data: Path):
    with (data / "test_classes.csv").open(encoding="utf-8") as f:
        return {row["image"]: row["class"] for row in csv.DictReader(f)}


def _field(batch, name):
    value = getattr(batch, name, None)
    if value is None and isinstance(batch, dict):
        value = batch.get(name)
    return value


def _to_numpy(value):
    if value is None:
        return None
    if hasattr(value, "detach"):
        value = value.detach().float().cpu().numpy()
    return np.asarray(value)


def _save_heatmaps(rows, data: Path, out_dir: Path, classes, per_class=3):
    from PIL import Image

    out_dir.mkdir(parents=True, exist_ok=True)
    picked = {}
    for name, amap in rows:
        cls = classes.get(name, "good")
        if picked.get(cls, 0) >= per_class:
            continue
        picked[cls] = picked.get(cls, 0) + 1
        sub = "good" if cls == "good" else "defect"
        img = Image.open(data / "test" / sub / name).convert("RGB")
        size = img.size
        amap = np.squeeze(amap)
        amap = (amap - amap.min()) / (np.ptp(amap) + 1e-8)
        heat = Image.fromarray((amap * 255).astype(np.uint8)).resize(size).convert("RGB")
        mask_path = data / "mask" / "defect" / name
        mask = (Image.open(mask_path).convert("RGB") if mask_path.is_file()
                else Image.new("RGB", size))
        panel = Image.new("RGB", (size[0] * 3, size[1]))
        for k, part in enumerate((img, heat, mask)):
            panel.paste(part, (k * size[0], 0))
        panel.save(out_dir / f"{cls}_{name}")


def run_model(key, data: Path, out: Path, size: int, classes, workers: int, sizes=None, accelerator="gpu"):
    import anomalib.models as models
    from anomalib.data import Folder
    from anomalib.engine import Engine

    cls_name, model_kwargs, train = MODELS[key]
    model_cls = getattr(models, cls_name)
    size = (sizes or {}).get(key, train.get("size", size))
    pre = model_cls.configure_pre_processor(image_size=(size, size))
    model = model_cls(pre_processor=pre, **model_kwargs)
    datamodule = Folder(
        name=f"tire_{key}",
        root=data,
        normal_dir="train/good",
        normal_test_dir="test/good",
        abnormal_dir="test/defect",
        mask_dir="mask/defect" if (data / "mask" / "defect").is_dir() else None,   # 맵 영상은 마스크 없음
        train_batch_size=train.get("train_batch_size", 8),
        eval_batch_size=8,
        num_workers=workers,
        val_split_mode="same_as_test",
    )
    engine_kwargs = {k: v for k, v in train.items() if k in ("max_epochs", "max_steps")}
    engine = Engine(default_root_dir=out / key, accelerator=accelerator, devices=1, **engine_kwargs)

    t0 = time.time()
    engine.fit(model=model, datamodule=datamodule)
    fit_s = time.time() - t0

    t0 = time.time()
    test_metrics = engine.test(model=model, datamodule=datamodule)
    test_s = time.time() - t0

    export = None
    try:
        # 판별 노드(inspection/judge_node.py --backend anomalib)가 읽는 Torch 모델
        from anomalib.deploy import ExportType
        export = engine.export(model=model, export_type=ExportType.TORCH, export_root=out / key / "export")
    except Exception as exc:  # 내보내기 실패는 비교 결과를 막지 않는다.
        print(f"[{key}] export failed: {exc}", flush=True)

    preds = engine.predict(model=model, dataloaders=datamodule.test_dataloader())
    names, scores, maps = [], [], []
    for batch in preds or []:
        paths = _field(batch, "image_path")
        s = _to_numpy(_field(batch, "pred_score"))
        m = _to_numpy(_field(batch, "anomaly_map"))
        for i, path in enumerate(paths):
            names.append(Path(path).name)
            scores.append(float(np.ravel(s[i])[0]) if s is not None else float("nan"))
            maps.append(m[i] if m is not None else None)
    _save_heatmaps([(n, a) for n, a in zip(names, maps) if a is not None],
                   data, out / key / "heatmaps", classes)

    labels = [classes.get(n, "good") != "good" for n in names]
    with (out / key / "scores.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(("image", "class", "score"))
        w.writerows((n, classes.get(n, "good"), f"{sc:.6f}") for n, sc in zip(names, scores))
    metrics = {k: float(v) for d in (test_metrics or []) for k, v in d.items()}
    return {
        "model": key,
        "image_auroc": auroc(labels, scores),
        "per_class_image_auroc": per_class_auroc(names, scores, classes),
        "input_size": size,
        "thresholds": threshold_points(labels, scores),
        "anomalib_test_metrics": metrics,
        "fit_seconds": round(fit_s, 1),
        "test_seconds": round(test_s, 1),
        "test_images": len(names),
        "ms_per_image": round(1000 * test_s / max(1, len(names)), 1),
        "export": str(export) if export else None,
    }


def write_markdown(results, path: Path):
    classes = sorted({c for r in results for c in r.get("per_class_image_auroc", {})})
    head = ["model", "image AUROC", *classes, "pixel AUROC", "학습 s", "추론 ms/장"]
    lines = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    for r in results:
        if "error" in r:
            lines.append(f"| {r['model']} | 실패: {r['error'][:80]} |" + " |" * (len(head) - 2))
            continue
        pix = next((v for k, v in r["anomalib_test_metrics"].items() if "pixel_AUROC" in k), float("nan"))
        cells = [r["model"], f"{r['image_auroc']:.3f}",
                 *[f"{r['per_class_image_auroc'].get(c, float('nan')):.3f}" for c in classes],
                 f"{pix:.3f}", f"{r['fit_seconds']:.0f}", f"{r['ms_per_image']:.0f}"]
        lines.append("| " + " | ".join(cells) + " |")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--data", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--models", default=",".join(MODELS))
    p.add_argument("--size", type=int, default=512)
    p.add_argument("--workers", type=int, default=4)
    p.add_argument("--sizes", default="", help="모델별 입력 크기, 예: patchcore=512,padim=384")
    p.add_argument("--accelerator", default="gpu", help="gpu 또는 cpu (GPU를 다른 작업이 다 쓰고 있을 때)")
    args = p.parse_args(argv)
    sizes = {k.strip(): int(v) for k, v in (kv.split("=") for kv in args.sizes.split(",") if kv.strip())}
    keys = [k.strip() for k in args.models.split(",") if k.strip()]
    unknown = [k for k in keys if k not in MODELS]
    if unknown:
        p.error(f"알 수 없는 모델: {unknown} (가능: {list(MODELS)})")

    args.out.mkdir(parents=True, exist_ok=True)
    classes = read_classes(args.data)
    results = []
    for key in keys:
        print(f"=== {key} ===", flush=True)
        try:
            results.append(run_model(key, args.data, args.out, args.size, classes, args.workers, sizes,
                                     args.accelerator))
        except Exception as exc:  # 한 모델이 실패해도 나머지는 비교한다.
            traceback.print_exc()
            results.append({"model": key, "error": f"{type(exc).__name__}: {exc}"})
        finally:
            try:
                import torch
                torch.cuda.empty_cache()
            except Exception:
                pass
        (args.out / "results.json").write_text(json.dumps(results, indent=2, ensure_ascii=False))
        write_markdown(results, args.out / "results.md")
        print(json.dumps(results[-1], ensure_ascii=False), flush=True)
    print((args.out / "results.md").read_text(), flush=True)


if __name__ == "__main__":
    main()
