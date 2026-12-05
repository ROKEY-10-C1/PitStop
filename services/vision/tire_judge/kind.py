"""PatchCore가 찾은 이상 부분(박스)의 불량 종류를 붙인다: 같은 특징 추출기 + 종류를 아는 예시와의 최근접 비교.

PatchCore는 "정상과 다르다"와 위치(박스)만 알려 준다. 별도 검출 모델(YOLO)을 학습하지 않고, PatchCore와 같은
ImageNet wide_resnet50_2의 layer2·layer3 특징을 박스 부분에서 뽑아, 종류를 아는 불량 예시들의 특징(예시 은행)과
코사인 유사도로 비교해 가장 닮은 k개의 다수결로 종류를 정한다. 학습은 예시 특징을 저장하는 것뿐이다.

    # 예시 은행 만들기(맵 불량 사진: 이름의 타이어 ID로 종류를 안다, isaac/scene_build/visuals.outlet_defect_kind)
    python -m services.vision.tire_judge.kind build --images ~/map_tire_data/defect --model <patchcore model.pt> \
        --out services/vision/tire_judge/models/kind_bank.npz
    # 판별 노드: judge_node --kind-bank services/vision/tire_judge/models/kind_bank.npz
"""
from __future__ import annotations

import argparse
import re
from pathlib import Path

import numpy as np

KINDS = ("scratch", "hole", "wrong_material", "deformation", "wheel_scratch", "wheel_hole",
         "crack", "foreign_object", "wheel_corrosion")
NAME_RE = re.compile(r"^car(\d+)_([FR][LR])_(\d+)_")
PAD = 0.04          # 박스 둘레 여유(영상 폭 비율)
CROP = 160          # 특징을 뽑을 정사각형 크기(px)


def kind_of_name(name: str):
    """맵 불량 사진 이름(car1_FR_0_4_p4.png) -> 빌드가 붙인 결함 종류. 리플레이 맵과 같은 규칙(타이어 ID crc32)."""
    m = NAME_RE.match(name)
    if not m:
        return None
    import zlib
    tid = f"car{m.group(1)}/{m.group(2)}#{m.group(3)}"
    outlet = ("scratch", "hole", "wrong_material", "wheel_scratch", "wheel_hole")   # isaac/scene_build/visuals.OUTLET_DEFECTS 순서
    return outlet[zlib.crc32(tid.encode()) % len(outlet)]


def crop_box(rgb: np.ndarray, box, size=CROP) -> np.ndarray:
    """box [x0,y0,x1,y1](0~1)을 정사각형으로 넓혀 잘라 size로 줄인다."""
    from PIL import Image
    h, w = rgb.shape[:2]
    x0, y0, x1, y1 = box
    cx, cy = (x0 + x1) / 2 * w, (y0 + y1) / 2 * h
    half = max((x1 - x0) * w, (y1 - y0) * h) / 2 + PAD * w
    l, t = int(max(0, cx - half)), int(max(0, cy - half))
    r, b = int(min(w, cx + half)), int(min(h, cy + half))
    return np.asarray(Image.fromarray(np.ascontiguousarray(rgb[t:b, l:r, :3])).resize((size, size)))


class Embedder:
    """wide_resnet50_2 layer2+layer3 전역 평균 특징(L2 정규화). PatchCore 기본 백본과 같다."""

    def __init__(self, device=None):
        import torch
        import torchvision
        self.torch = torch
        self.device = device or ("cuda" if torch.cuda.is_available() else "cpu")
        net = torchvision.models.wide_resnet50_2(weights=torchvision.models.Wide_ResNet50_2_Weights.IMAGENET1K_V1)
        self.net = net.eval().to(self.device)
        self.mean = torch.tensor([0.485, 0.456, 0.406], device=self.device).view(1, 3, 1, 1)
        self.std = torch.tensor([0.229, 0.224, 0.225], device=self.device).view(1, 3, 1, 1)

    def __call__(self, crops) -> np.ndarray:
        torch = self.torch
        x = torch.from_numpy(np.stack(crops)).permute(0, 3, 1, 2).float().to(self.device) / 255.0
        x = (x - self.mean) / self.std
        n = self.net
        with torch.no_grad():
            x = n.maxpool(n.relu(n.bn1(n.conv1(x))))
            l2 = n.layer2(n.layer1(x))
            l3 = n.layer3(l2)
            f = torch.cat([l2.mean((2, 3)), l3.mean((2, 3))], 1)
            f = torch.nn.functional.normalize(f, dim=1)
        return f.cpu().numpy().astype(np.float32)


class KindClassifier:
    def __init__(self, bank_path, k=3, embedder=None):
        data = np.load(bank_path, allow_pickle=False)
        self.features, self.labels = data["features"], [str(v) for v in data["labels"]]
        self.k = k
        self.embed = embedder or Embedder()

    def predict(self, rgb, box):
        """(종류, 신뢰도 0~1). box가 없으면 (None, 0)."""
        if not box:
            return None, 0.0
        f = self.embed([crop_box(rgb, box)])[0]
        return vote(self.features, self.labels, f, self.k)


def vote(features, labels, f, k=3):
    sims = features @ f
    top = np.argsort(-sims)[:k]
    counts = {}
    for i in top:
        counts[labels[i]] = counts.get(labels[i], 0) + float(sims[i])
    best = max(counts, key=counts.get)
    return best, round(counts[best] / max(sum(counts.values()), 1e-9), 3)


def build(images: Path, model: Path, out: Path, k=3):
    """맵 불량 사진 -> PatchCore 박스 -> 박스 부분 특징 -> 예시 은행. 타이어 단위로 빼고 맞혀 보는 정확도도 낸다."""
    from PIL import Image
    from .judge_node import AnomalibJudge

    judge = AnomalibJudge(model, src_focal=23.0)        # 저장된 사진은 이미 512 모델 입력
    embed = Embedder()
    feats, labels, tires = [], [], []
    for f in sorted(Path(images).glob("*.png")):
        kind = kind_of_name(f.name)
        if kind is None:
            continue
        rgb = np.asarray(Image.open(f).convert("RGB"))
        judge(f.stem, rgb)
        if not judge.last_box:
            continue
        feats.append(embed([crop_box(rgb, judge.last_box)])[0])
        labels.append(kind)
        tires.append(NAME_RE.match(f.name).group(0))
    feats = np.stack(feats)
    hits = 0
    for i, t in enumerate(tires):        # 같은 타이어 사진은 빼고 맞힌다
        keep = [j for j in range(len(tires)) if tires[j] != t]
        pred, _ = vote(feats[keep], [labels[j] for j in keep], feats[i], k)
        hits += pred == labels[i]
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savez(out, features=feats, labels=np.array(labels))
    acc = hits / len(labels)
    print(f"bank {len(labels)} examples {dict((c, labels.count(c)) for c in set(labels))}, "
          f"leave-one-tyre-out accuracy {acc:.3f} -> {out}", flush=True)
    return acc


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    b = sub.add_parser("build")
    b.add_argument("--images", type=Path, required=True)
    b.add_argument("--model", type=Path, required=True)
    b.add_argument("--out", type=Path, required=True)
    b.add_argument("--k", type=int, default=3)
    args = p.parse_args(argv)
    if args.cmd == "build":
        build(args.images, args.model, args.out, args.k)


if __name__ == "__main__":
    main()
