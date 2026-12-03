"""YOLO 모델 비교(사람 없이 끝까지): 같은 데이터(~/yolo_runs/tire_defects.yaml)로 학습하고 ~/yolo_runs/compare.md에 표를 쓴다."""
import json, os, time, traceback
from pathlib import Path
from ultralytics import RTDETR, YOLO

ROOT = Path.home() / "yolo_runs"
YAML = ROOT / "tire_defects.yaml"
CLASSES = ("scratch", "hole", "wrong_material", "deformation")
MODELS = [("yolo11s", "tire_defects", None), ("yolo11n", "yolo11n", "yolo11n.pt"),
          ("yolo11m", "yolo11m", "yolo11m.pt"), ("rtdetr-l", "rtdetr_l", "rtdetr-l.pt")]
rows = []
for label, name, weights in MODELS:
    t0 = time.time()
    try:
        best = ROOT / name / "weights" / "best.pt"
        if weights is not None and not best.exists():
            m = (RTDETR if label.startswith("rtdetr") else YOLO)(weights)
            m.train(data=str(YAML), epochs=60, imgsz=640, batch=0.6 if not label.startswith("rtdetr") else 8,
                    project=str(ROOT), name=name, exist_ok=True, workers=4, patience=20,
                    fliplr=0.5, flipud=0.5, degrees=180.0, mosaic=0.5)
        m = (RTDETR if label.startswith("rtdetr") else YOLO)(str(best))
        met = m.val(data=str(YAML), imgsz=640, split="val")
        speed = met.speed.get("inference", float("nan"))
        ap = [float(met.box.ap50[i]) if i < len(met.box.ap50) else float("nan") for i in range(len(CLASSES))]
        rows.append(dict(model=label, map50=float(met.box.map50), map=float(met.box.map), ap50=ap,
                         ms=speed, minutes=round((time.time() - t0) / 60, 1), weights=str(best)))
    except Exception as e:
        traceback.print_exc()
        rows.append(dict(model=label, error=f"{type(e).__name__}: {e}"[:200]))
    lines = ["| 모델 | mAP50 | mAP50-95 | " + " | ".join(CLASSES) + " | 추론 ms/장 | 학습 분 |", "|" + "---|" * (6 + len(CLASSES) - 1)]
    for r in rows:
        if "error" in r:
            lines.append(f"| {r['model']} | 실패: {r['error']} |")
        else:
            lines.append(f"| {r['model']} | {r['map50']:.3f} | {r['map']:.3f} | " + " | ".join(f"{v:.3f}" for v in r["ap50"])
                         + f" | {r['ms']:.1f} | {r['minutes']} |")
    (ROOT / "compare.md").write_text("\n".join(lines) + "\n")
    (ROOT / "compare.json").write_text(json.dumps(rows, indent=2, ensure_ascii=False))
print(open(ROOT / "compare.md").read())
print("COMPARE DONE")
