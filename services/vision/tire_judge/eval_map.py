"""맵 카메라 사진(512 모델 입력)으로 검출 모델을 타이어 단위로 평가한다. SDG로 학습하고 맵으로 시험한다.

    ~/anomaly_venv/bin/python -B services/vision/tire_judge/eval_map.py --images ~/map512_test \
        --model ~/yolo_runs/yolo11n/weights/best.pt --model ~/yolo_runs/rtdetr_l/weights/best.pt

- images 아래 defect/, good/ (anomaly_data/map512/test와 같음). 이름 car1_FR_0_3_p4.png = 타이어 car1_FR_0의 3번 장
- 타이어 판정은 판별 노드와 같다: 신뢰도 conf 이상 박스가 있는 장이 min(2, 장 수) 이상이면 NG
- 종류 정답은 맵 빌드 규칙(inspection/kind.kind_of_name)
- conf별 타이어 검출률(불량을 NG로), 정상 오검출률(정상을 NG로), 장 단위 값, 종류 정확도를 낸다
"""
from __future__ import annotations

import argparse
import json
import re
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from services.vision.tire_judge.kind import kind_of_name  # noqa: E402

FRAME_RE = re.compile(r"^(.*)_(\d+)_p\d+$")
CONFS = (0.1, 0.25, 0.4, 0.5, 0.6, 0.7)


def tire_of(stem):
    m = FRAME_RE.match(stem)
    return m.group(1) if m else stem


def detect_all(model_path, images: Path):
    import numpy as np
    from PIL import Image
    from services.vision.tire_judge.judge_node import YoloJudge
    judge = YoloJudge(model_path, conf=min(CONFS))
    rows, t = [], 0.0
    for label in ("defect", "good"):
        for f in sorted((images / label).glob("*.png")):
            rgb = np.asarray(Image.open(f).convert("RGB"))
            t0 = time.perf_counter()
            dets = judge.detect(rgb)
            t += time.perf_counter() - t0
            lab = images.parent / "labels" / label / (f.stem + ".txt")
            truth = None
            if lab.exists() and lab.read_text().split():
                from services.vision.tire_judge.train_yolo import CLASSES
                truth = CLASSES[int(lab.read_text().split()[0])]
            rows.append({"name": f.stem, "label": label, "tire": tire_of(f.stem), "dets": dets, "truth": truth})
    return judge.name, rows, 1000 * t / max(len(rows), 1)


def score(rows, conf, min_ng=2):
    tires = {}
    for r in rows:
        d = [x for x in r["dets"] if x[0] >= conf]
        t = tires.setdefault(r["tire"], {"label": r["label"], "n": 0, "ng": 0, "best": None, "name": r["name"],
                                         "truth": None})
        t["truth"] = t["truth"] or r.get("truth")
        t["n"] += 1
        if d:
            t["ng"] += 1
            if t["best"] is None or d[0][0] > t["best"][0]:
                t["best"] = d[0]
    frame = {lab: [sum(1 for r in rows if r["label"] == lab and any(x[0] >= conf for x in r["dets"])),
                   sum(1 for r in rows if r["label"] == lab)] for lab in ("defect", "good")}
    res = {"defect": [0, 0], "good": [0, 0], "kind": [0, 0]}
    for t in tires.values():
        ng = t["ng"] >= min(min_ng, t["n"])
        res[t["label"]][0] += ng
        res[t["label"]][1] += 1
        if t["label"] == "defect" and ng:
            res["kind"][1] += 1
            res["kind"][0] += t["best"][1] == (t["truth"] or kind_of_name(t["name"] + ".png"))
    return res, frame


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--images", type=Path, required=True)
    p.add_argument("--model", type=Path, action="append", required=True)
    p.add_argument("--out", type=Path, default=None, help="결과 md (json은 같은 이름)")
    args = p.parse_args(argv)
    lines = ["| 모델 | conf | 불량 타이어 검출 | 정상 타이어 오검출 | 불량 장 | 정상 장 오검출 | 종류 정확 | ms/장 |",
             "|---|---|---|---|---|---|---|---|"]
    dump = {}
    for m in args.model:
        name, rows, ms = detect_all(m, args.images)
        dump[name] = rows
        for c in CONFS:
            res, fr = score(rows, c)
            f = lambda v: f"{v[0]}/{v[1]}"   # noqa: E731
            lines.append(f"| {name} | {c} | {f(res['defect'])} | {f(res['good'])} | {f(fr['defect'])} | "
                         f"{f(fr['good'])} | {f(res['kind'])} | {ms:.1f} |")
        print("\n".join(lines[-len(CONFS):]), flush=True)
    text = "\n".join(lines) + "\n"
    print(text)
    if args.out:
        args.out.write_text(text)
        args.out.with_suffix(".json").write_text(json.dumps(dump, ensure_ascii=False))


if __name__ == "__main__":
    main()
