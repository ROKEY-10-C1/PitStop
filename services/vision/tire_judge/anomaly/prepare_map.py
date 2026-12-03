"""맵 배출구 카메라로 모은 영상(replay_station.start(save_dir=...))을 Anomalib Folder 형식으로 나눈다.

입력: <src>/good/*.png, <src>/defect/*.png (이름 끝이 _p<모으기 번호>.png, 이미 512x512 모델 입력)
학습은 --train-passes의 정상만, 시험은 나머지 모으기의 정상 + 모든 불량이다(같은 타이어·조명이 섞이지 않게
모으기 단위로 나눈다). 맵 영상에는 픽셀 마스크가 없어 mask 폴더는 만들지 않는다.

    python3 services/vision/tire_judge/anomaly/prepare_map.py --src ~/map_tire_data --out ~/anomaly_data/map512 --train-passes 1,2
"""
from __future__ import annotations

import argparse
import csv
import re
import shutil
from pathlib import Path

PASS_RE = re.compile(r"_p(\d+)\.png$")


def pass_of(name: str) -> int | None:
    m = PASS_RE.search(name)
    return int(m.group(1)) if m else None


def split(src: Path, out: Path, train_passes: set[int], train_every: int = 1):
    for sub in ("train/good", "test/good", "test/defect"):
        (out / sub).mkdir(parents=True, exist_ok=True)
    rows, counts = [], {"train_good": 0, "test_good": 0, "test_defect": 0}
    # 타이어 한 개를 연속 11장 찍어 거의 같다. PatchCore 메모리 뱅크가 학습 장 수에 비례해 커지므로(396장 384 px에서
    # 5.2 GB, Isaac GUI와 GPU를 같이 쓰면 모자람) 학습은 train_every장마다 한 장만 쓴다.
    kept = 0
    for label in ("good", "defect"):
        for f in sorted((src / label).glob("*.png")):
            p = pass_of(f.name)
            if label == "good" and p in train_passes:
                kept += 1
                if (kept - 1) % train_every:
                    continue
                dst, key = out / "train/good" / f.name, "train_good"
            else:
                dst, key = out / "test" / label / f.name, f"test_{label}"
                rows.append((f.name, "good" if label == "good" else "defect"))
            shutil.copy2(f, dst)
            counts[key] += 1
    with (out / "test_classes.csv").open("w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(("image", "class"))
        w.writerows(rows)
    return counts


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--src", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--train-passes", default="1,2")
    p.add_argument("--train-every", type=int, default=1, help="학습 정상은 이 장 수마다 한 장만")
    args = p.parse_args(argv)
    passes = {int(v) for v in args.train_passes.split(",") if v.strip()}
    print(split(args.src, args.out, passes, args.train_every), "->", args.out, flush=True)


if __name__ == "__main__":
    main()
