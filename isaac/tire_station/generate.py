"""Isaac Replicator로 배출구 타이어 YOLO 이미지·라벨을 만든다.

실행(Isaac PC):
    isaac_python -B isaac/tire_station/generate.py --frames 2000 --output isaac/tire_station/output/run1

`isaac_python`이 없는 환경에서는 프로젝트의 다른 스크립트처럼
`"$ISAAC_SIM_ROOT/python.sh" -B isaac/tire_station/generate.py ...`를 쓴다.
"""
from __future__ import annotations

import argparse
import asyncio
import json
import random
import os
import sys
from dataclasses import asdict
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
for _p in (REPO, REPO / "isaac"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

# standalone python에는 pxr이 없으므로 Kit를 먼저 띄운다. 이미 Kit 안에서 실행 중이면 그대로 쓴다.
_APP = None
try:
    import pxr  # noqa: F401
except ImportError:
    from isaacsim import SimulationApp  # noqa: E402

    _APP = SimulationApp({
        "headless": True,
        "multi_gpu": False,
        "extra_args": ["--/app/asyncRendering=false", "--/app/asyncRenderingLowLatency=false"],
    })

import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

from tire_station import scene  # noqa: E402

CLASS_INDEX = {name: i for i, name in enumerate(scene.CLASSES)}


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--frames", type=int, default=2000, help="생성할 프레임 수")
    p.add_argument("--output", type=Path, required=True, help="이미지·라벨을 쓸 루트 폴더")
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--width", type=int, default=1920)
    p.add_argument("--height", type=int, default=1080)
    p.add_argument("--focal", type=float, default=scene.INSPECT_FOCAL_LENGTH,
                   help="카메라 초점거리(mm). 배출구 기준 카메라는 18")
    p.add_argument("--split", default="train", help="images/<split>, labels/<split> 이름")
    p.add_argument("--normal-fraction", type=float, default=0.15,
                   help="불량 없는 정상 프레임 비율(0~1)")
    p.add_argument("--defects", default=",".join(scene.CLASSES),
                   help=f"쉼표로 구분된 불량 클래스({','.join(scene.CLASSES)})")
    p.add_argument("--sizes", default="R15,R16,R17", help="쉼표로 구분된 타이어 규격")
    p.add_argument("--save-usd", type=Path, default=None, help="초기 장면 USD도 저장")
    p.add_argument("--only-defects", default="",
                   help="기존 --output을 같은 --seed로 다시 돌며 이 클래스(쉼표) 프레임만 다시 렌더해 덮어쓴다. "
                        "다른 프레임과 metadata 줄은 그대로 둔다(결함 메시 수정 뒤 부분 재생성용)")
    p.add_argument("--masks", action="store_true",
                   help="결함 픽셀 마스크(masks/<split>/NNNNNN.png, 결함 255)도 저장. 이상 탐지 평가용")
    args = p.parse_args(argv)
    if args.frames < 1 or args.width < 64 or args.height < 64:
        p.error("--frames/--width/--height는 64 이상이어야 한다")
    if not 0.0 <= args.normal_fraction <= 1.0:
        p.error("--normal-fraction은 0~1 사이여야 한다")
    args.defect_list = [v.strip() for v in args.defects.split(",") if v.strip()]
    bad = [v for v in args.defect_list if v not in CLASS_INDEX]
    if bad:
        p.error(f"알 수 없는 불량 클래스: {bad}")
    args.only_list = [v.strip() for v in args.only_defects.split(",") if v.strip()]
    bad = [v for v in args.only_list if v not in CLASS_INDEX]
    if bad:
        p.error(f"알 수 없는 --only-defects 클래스: {bad}")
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
        scratch_radius=rng.uniform(scene.WRONG_R0 + 0.008, scene.R_REF * 0.95),
        scratch_length=rng.uniform(0.06, 0.14),
        scratch_width=rng.uniform(0.005, 0.014),
        hole_radius_pos=rng.uniform(scene.WRONG_R0 + 0.008, scene.R_REF * 0.95),
        hole_radius=rng.uniform(0.008, 0.025),
        material_span=rng.uniform(45.0, 120.0),
        deform_amp=rng.choice((-1, 1)) * rng.uniform(0.020, 0.045),
        deform_phase=rng.uniform(0.0, 2 * np.pi),
        dome_intensity=rng.uniform(160.0, 360.0),
        key_intensity=rng.uniform(250.0, 650.0),
        light_rgb=(1.0, rgb_jitter, rgb_jitter ** 2),
        key_x=scene.CAMERA_X + rng.uniform(-0.35, 0.35),
        key_y=rng.uniform(-0.35, 0.35),
        focal_length=args.focal,
        rake_azimuth=rng.uniform(0.0, 360.0),
        rake_elevation=rng.uniform(10.0, 30.0),
        rake_intensity=rng.uniform(500.0, 1500.0),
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


def defect_mask(raw):
    """Replicator semantic_segmentation -> 결함 픽셀이 True인 HxW bool 배열."""
    ids = np.asarray(raw["data"] if isinstance(raw, dict) else raw)
    if ids.ndim == 3:
        ids = ids[..., 0]
    defect_ids = [k for k, name in _label_map(raw).items()
                  if any(part.strip() in CLASS_INDEX for part in name.split(","))]
    return np.isin(ids, np.asarray(defect_ids, dtype=ids.dtype)) if defect_ids else np.zeros(ids.shape, bool)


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
    annotators = [rgb, bbox]
    seg = None
    if args.masks:
        mask_dir = args.output / "masks" / args.split
        mask_dir.mkdir(parents=True, exist_ok=True)
        seg = rep.AnnotatorRegistry.get_annotator(
            "semantic_segmentation", init_params={"semanticTypes": ["class"], "colorize": False})
        seg.attach([product])
        annotators.append(seg)

    rng = random.Random(args.seed)
    meta_path = args.output / "metadata.jsonl"
    old = {}
    if args.only_list:
        # 부분 재생성: 같은 seed라 make_params가 같은 값을 낸다. 기존 줄과 결함 종류가 다르면 멈춘다.
        with meta_path.open(encoding="utf-8") as f:
            old = {r["frame"]: r for r in map(json.loads, filter(str.strip, f))}
        if len(old) != args.frames:
            raise RuntimeError(f"--only-defects: metadata {len(old)}줄, --frames {args.frames}")
    out_path = meta_path.with_suffix(".jsonl.tmp") if args.only_list else meta_path
    redone = 0
    try:
        with out_path.open("w", encoding="utf-8") as meta:
            for frame in range(args.frames):
                params = make_params(rng, frame, args)
                if args.only_list:
                    prev = old[frame]
                    if prev["params"]["defect"] != params.defect:
                        raise RuntimeError(f"frame {frame}: seed가 다르다 ({prev['params']['defect']} != {params.defect})")
                    if params.defect not in args.only_list:
                        meta.write(json.dumps(prev, ensure_ascii=False) + "\n")
                        continue
                    redone += 1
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
                if seg is not None:
                    mask = defect_mask(_data(seg))
                    Image.fromarray(mask.astype(np.uint8) * 255).save(mask_dir / f"{name}.png")
                record = {
                    "frame": frame,
                    "image": str((Path("images") / args.split / f"{name}.png").as_posix()),
                    "label": str((Path("labels") / args.split / f"{name}.txt").as_posix()),
                    "params": asdict(params),
                    "camera_x": scene.CAMERA_X,     # anomaly/prepare.py --crop tire의 투영 기준
                    "boxes": [{"class": scene.CLASSES[c], "xywh": [round(v, 6) for v in xywh]}
                              for c, *xywh in boxes],
                }
                meta.write(json.dumps(record, ensure_ascii=False) + "\n")
                if (frame + 1) % 100 == 0 or frame + 1 == args.frames:
                    extra = f" (re-rendered {redone})" if args.only_list else ""
                    print(f"Generated {frame + 1}/{args.frames} frames{extra}", flush=True)
        if args.only_list:
            out_path.replace(meta_path)
            print(f"Re-rendered {redone} frames ({','.join(args.only_list)}) in {args.output}", flush=True)
    finally:
        # Isaac 5.1 Replicator는 detach에 render product 경로를 요구한다.
        # 버전에 따라 객체를 그대로 받기도 해서 가능한 형태로 시도하고, 실패해도 생성을 유지한다.
        product_ref = getattr(product, "path", product)
        for annotator in annotators:
            try:
                annotator.detach([product_ref])
            except Exception:
                pass
        try:
            product.destroy()
        except Exception:
            pass
        if hasattr(rep.orchestrator, "wait_until_complete_async"):
            await rep.orchestrator.wait_until_complete_async()

    write_dataset_files(args.output, args.split)
    print(f"YOLO dataset: {args.output}", flush=True)


def main(argv=None):
    args = parse_args(argv)
    if _APP is None:
        asyncio.run(generate(args))
        return
    # Kit standalone에서는 step_async가 app.update() 루프를 타므로 직접 펌프한다.
    task = asyncio.ensure_future(generate(args))
    updates = 0
    limit = max(10000, args.frames * 1000)
    failed = False
    try:
        while not task.done():
            _APP.update()
            updates += 1
            if updates > limit:
                raise RuntimeError(f"Replicator step did not finish after {updates} updates")
        err = task.exception()
        if err is not None:
            raise err
    except BaseException:
        # SimulationApp.close()가 프로세스를 끝내며 예외와 종료 코드를 삼키므로 여기서 남긴다.
        import traceback
        traceback.print_exc()
        sys.stdout.flush()
        sys.stderr.flush()
        failed = True
    finally:
        if failed:
            os._exit(1)
        _APP.close()


if __name__ == "__main__":
    main()
