"""Isaac Replicator로 배출구 타이어 YOLO 이미지·라벨을 만든다.

실행(Isaac PC):
    isaac_python -B tire_yolo_sdg/generate.py --frames 2000 --output tire_yolo_sdg/output/run1

`isaac_python`이 없는 환경에서는 프로젝트의 다른 스크립트처럼
`"$ISAAC_SIM_ROOT/python.sh" -B tire_yolo_sdg/generate.py ...`를 쓴다.
"""
from __future__ import annotations

import argparse
import asyncio
import json
import random
import sys
from dataclasses import asdict
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

from tire_yolo_sdg import scene  # noqa: E402

CLASS_INDEX = {name: i for i, name in enumerate(scene.CLASSES)}


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--frames", type=int, default=2000, help="생성할 프레임 수")
    p.add_argument("--output", type=Path, required=True, help="이미지·라벨을 쓸 루트 폴더")
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--width", type=int, default=1280)
    p.add_argument("--height", type=int, default=720)
    p.add_argument("--split", default="train", help="images/<split>, labels/<split> 이름")
    p.add_argument("--normal-fraction", type=float, default=0.15,
                   help="불량 없는 정상 프레임 비율(0~1)")
    p.add_argument("--defects", default=",".join(scene.CLASSES),
                   help=f"쉼표로 구분된 불량 클래스({','.join(scene.CLASSES)})")
    p.add_argument("--sizes", default="R15,R16,R17", help="쉼표로 구분된 타이어 규격")
    p.add_argument("--save-usd", type=Path, default=None, help="초기 장면 USD도 저장")
    args = p.parse_args(argv)
    if args.frames < 1 or args.width < 64 or args.height < 64:
        p.error("--frames/--width/--height는 64 이상이어야 한다")
    if not 0.0 <= args.normal_fraction <= 1.0:
        p.error("--normal-fraction은 0~1 사이여야 한다")
    args.defect_list = [v.strip() for v in args.defects.split(",") if v.strip()]
    bad = [v for v in args.defect_list if v not in CLASS_INDEX]
    if bad:
        p.error(f"알 수 없는 불량 클래스: {bad}")
    args.size_list = [v.strip() for v in args.sizes.split(",") if v.strip()]
    bad = [v for v in args.size_list if v not in scene.WHEELS]
    if bad:
        p.error(f"알 수 없는 타이어 규격: {bad}")
    return args


def make_params(rng: random.Random, frame: int, args):
    defect = None if rng.random() < args.normal_fraction else rng.choice(args.defect_list)
    rgb_jitter = rng.uniform(0.88, 1.0)
    return scene.FrameParams(
        frame=frame,
        wheel=rng.choice(args.size_list),
        defect=defect,
        x=scene.CAMERA_X + rng.uniform(-0.10, 0.10),
        y=rng.uniform(-0.07, 0.07),
        yaw=rng.uniform(0.0, 360.0),
        roll=rng.uniform(-2.0, 2.0),
        pitch=rng.uniform(-2.0, 2.0),
        defect_angle=rng.uniform(0.0, 360.0),
        scratch_radius=rng.uniform(scene.RIM_R_REF * 1.10, scene.R_REF * 0.95),
        scratch_length=rng.uniform(0.06, 0.14),
        scratch_width=rng.uniform(0.005, 0.014),
        hole_radius_pos=rng.uniform(scene.RIM_R_REF * 1.10, scene.R_REF * 0.95),
        hole_radius=rng.uniform(0.008, 0.025),
        material_span=rng.uniform(45.0, 120.0),
        deform_amp=rng.choice((-1, 1)) * rng.uniform(0.006, 0.018),
        deform_phase=rng.uniform(0.0, 2 * np.pi),
        dome_intensity=rng.uniform(160.0, 360.0),
        key_intensity=rng.uniform(250.0, 650.0),
        light_rgb=(1.0, rgb_jitter, rgb_jitter ** 2),
        key_x=scene.CAMERA_X + rng.uniform(-0.35, 0.35),
        key_y=rng.uniform(-0.35, 0.35),
    )


def _data(obj, device="cpu"):
    try:
        return obj.get_data(device=device)
    except TypeError:
        return obj.get_data()


def _rows(raw):
    data = raw.get("data", []) if isinstance(raw, dict) else raw
    if hasattr(data, "dtype") and getattr(data.dtype, "names", None):
        return [dict(zip(data.dtype.names, row)) for row in data]
    if hasattr(data, "to_dict"):
        return data.to_dict("records")
    if hasattr(data, "tolist") and not isinstance(data, (list, tuple)):
        try:
            data = data.tolist()
        except Exception:
            pass
    return list(data)


def _label_map(raw):
    info = raw.get("info", {}) if isinstance(raw, dict) else {}
    out = {}
    for key, value in info.get("idToLabels", {}).items():
        try:
            index = int(key)
        except (TypeError, ValueError):
            index = key
        if isinstance(value, dict):
            out[index] = str(value.get("class", ""))
        else:
            out[index] = str(value)
    return out


def yolo_boxes(raw, width, height):
    """Replicator bbox -> [(class_id, x_center, y_center, w, h)] (정규화)."""
    labels = _label_map(raw)
    boxes = []
    for row in _rows(raw):
        try:
            name = labels.get(int(row["semanticId"]), labels.get(row["semanticId"], ""))
            x0, y0 = float(row["x_min"]), float(row["y_min"])
            x1, y1 = float(row["x_max"]), float(row["y_max"])
        except (KeyError, TypeError, ValueError):
            continue
        if name not in CLASS_INDEX or x1 <= x0 or y1 <= y0:
            continue
        x0, x1 = max(0.0, min(float(width), x0)), max(0.0, min(float(width), x1))
        y0, y1 = max(0.0, min(float(height), y0)), max(0.0, min(float(height), y1))
        if x1 <= x0 or y1 <= y0:
            continue
        boxes.append((CLASS_INDEX[name], (x0 + x1) / (2 * width), (y0 + y1) / (2 * height),
                      (x1 - x0) / width, (y1 - y0) / height))
    return boxes


def write_dataset_files(out: Path, split: str):
    (out / "classes.txt").write_text("\n".join(scene.CLASSES) + "\n", encoding="utf-8")
    (out / "data.yaml").write_text(
        f"path: .\ntrain: images/{split}\nnc: {len(scene.CLASSES)}\n"
        "names:\n" + "".join(f"  - {name}\n" for name in scene.CLASSES),
        encoding="utf-8")


async def generate(args):
    import omni.replicator.core as rep
    import omni.usd

    ctx = omni.usd.get_context()
    ctx.new_stage()
    stage = ctx.get_stage()
    scene.build_scene(stage)
    if args.save_usd:
        args.save_usd.parent.mkdir(parents=True, exist_ok=True)
        if not stage.GetRootLayer().Export(str(args.save_usd)):
            raise OSError(f"Could not export scene to {args.save_usd}")

    image_dir = args.output / "images" / args.split
    label_dir = args.output / "labels" / args.split
    image_dir.mkdir(parents=True, exist_ok=True)
    label_dir.mkdir(parents=True, exist_ok=True)

    if hasattr(rep.orchestrator, "set_capture_on_play"):
        rep.orchestrator.set_capture_on_play(False)
    product = rep.create.render_product(scene.CAMERA_PATH, (args.width, args.height), force_new=True)
    rgb = rep.AnnotatorRegistry.get_annotator("rgb")
    bbox = rep.AnnotatorRegistry.get_annotator(
        "bounding_box_2d_tight", init_params={"semanticTypes": ["class"]})
    rgb.attach([product])
    bbox.attach([product])

    rng = random.Random(args.seed)
    meta_path = args.output / "metadata.jsonl"
    try:
        with meta_path.open("w", encoding="utf-8") as meta:
            for frame in range(args.frames):
                params = make_params(rng, frame, args)
                scene.apply_frame(stage, params)
                await rep.orchestrator.step_async(rt_subframes=4, delta_time=0.0)

                pixels = np.asarray(_data(rgb))
                if pixels.shape[:2] != (args.height, args.width):
                    raise RuntimeError(f"Unexpected RGB shape {pixels.shape}, expected "
                                       f"{(args.height, args.width, 3)}")
                name = f"{frame:06d}"
                Image.fromarray(pixels[..., :3]).save(image_dir / f"{name}.png")

                boxes = yolo_boxes(_data(bbox), args.width, args.height)
                lines = [f"{cls} {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}" for cls, cx, cy, w, h in boxes]
                (label_dir / f"{name}.txt").write_text(
                    "\n".join(lines) + ("\n" if lines else ""), encoding="utf-8")
                record = {
                    "frame": frame,
                    "image": str((Path("images") / args.split / f"{name}.png").as_posix()),
                    "label": str((Path("labels") / args.split / f"{name}.txt").as_posix()),
                    "params": asdict(params),
                    "boxes": [{"class": scene.CLASSES[c], "xywh": [round(v, 6) for v in xywh]}
                              for c, *xywh in boxes],
                }
                meta.write(json.dumps(record, ensure_ascii=False) + "\n")
                if (frame + 1) % 100 == 0 or frame + 1 == args.frames:
                    print(f"Generated {frame + 1}/{args.frames} frames", flush=True)
    finally:
        rgb.detach([product])
        bbox.detach([product])
        product.destroy()
        if hasattr(rep.orchestrator, "wait_until_complete_async"):
            await rep.orchestrator.wait_until_complete_async()

    write_dataset_files(args.output, args.split)
    print(f"YOLO dataset: {args.output}", flush=True)


def main(argv=None):
    args = parse_args(argv)
    asyncio.run(generate(args))


if __name__ == "__main__":
    main()
