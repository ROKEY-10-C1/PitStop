"""맵 배출구 카메라로 타이어만 찍어 YOLO 학습 데이터(사진 + 결함 박스 라벨)를 만든다. Isaac GUI 안에서 돈다.

공정 리플레이를 돌리지 않는다. 빌드한 맵(불량 타이어 포함, build.py --random-rejects 1.0)을 열고
불량 타이어(OutletReject_*, 결함 메시 OutletDefect 포함) 또는 정상 타이어(SupplyWheel_*)를 내부 참조로 복제해
카메라 아래에 놓는다. 회전·좌우 위치·조명을 무작위로 바꾼 뒤 벨트 방향으로 밀며 몇 장 찍는다
(판별 노드가 받는 것과 같은 512 모델 입력, inspection/view.model_input).
결함 메시는 타이어 자산 안에 있어 인스턴스로 공유된다. 라벨(semantics)은 원본 결함 prim에 달면 모든 복제에 간다.

    # 헤드리스(GUI 없이, 권장): ~/isaacsim/python.sh tire_anomaly/capture_map.py --scene scene/wheel_cell.usda \
    #     --out ~/map_cap/train --tires 300 --seed 1
    # GUI 안에서: from tire_anomaly import capture_map; capture_map.start("~/map_cap/train", tires=300, seed=1)

출력: <out>/images/{defect,good}/capNNNN_F_pS.png, <out>/labels/{defect,good}/같은이름.txt (YOLO, train_yolo.CLASSES)
진행: <out>/capture.log (마지막 줄 DONE). on_done(out)이 있으면 끝나고 부른다.
"""
from __future__ import annotations

import asyncio
import os
import random
import time
from pathlib import Path

ORDERS = "/World/Orders"
CAMERA = "/World/TireOutletCam"
SPAN_X = 0.20          # 촬영 구간: 카메라 아래 ± (outlet_station과 같음)
SPAN_Y = 0.05


def _log(out: Path, text: str):
    with open(out / "capture.log", "a") as fh:
        fh.write(time.strftime("%H:%M:%S ") + text + "\n")


def _tires(stage, prefix):
    """배출구 타이어 prim: prefix "OutletReject_"(불량) 또는 "SupplyWheel_"(정상)."""
    root = stage.GetPrimAtPath(ORDERS)
    return [c for o in (root.GetChildren() if root else []) for c in o.GetChildren() if c.GetName().startswith(prefix)]


async def run(out, tires=300, frames=6, seed=0, defect_ratio=0.7, tag="p9", on_done=None):
    import numpy as np
    import omni.kit.app
    import omni.replicator.core as rep
    import omni.usd
    from PIL import Image
    from pxr import UsdGeom

    from tire_anomaly.inspection.replay_station import defect_kind, label_defects, randomize
    from tire_anomaly.inspection.view import model_input, view_box
    from tire_anomaly.train_yolo import CLASSES

    out = Path(os.path.expanduser(out))
    out.mkdir(parents=True, exist_ok=True)
    rng = random.Random(seed)
    app = omni.kit.app.get_app()
    stage = omni.usd.get_context().get_stage()
    tps = stage.GetTimeCodesPerSecond()
    cam = UsdGeom.Camera(stage.GetPrimAtPath(CAMERA))
    focal = float(cam.GetFocalLengthAttr().Get())
    cam_x = UsdGeom.Xformable(cam.GetPrim()).ComputeLocalToWorldTransform(0).ExtractTranslation()[0]
    bad_src, good_src = _tires(stage, "OutletReject_"), _tires(stage, "SupplyWheel_")
    if not bad_src or not good_src:
        raise RuntimeError(f"불량 {len(bad_src)}개, 정상 {len(good_src)}개: build.py --random-rejects 1.0 장면을 연다")
    kinds = label_defects(stage)
    import omni.timeline
    from pxr import Usd

    omni.timeline.get_timeline_interface().set_current_time(0.0)
    t0 = Usd.TimeCode(0)
    session = stage.GetSessionLayer()
    spots = {}          # 타이어 -> 카메라 아래를 지날 때의 translate 값(x가 카메라에 가장 가까운 키)
    for p in bad_src + good_src:
        attr = p.GetAttribute("xformOp:translate")
        values = [attr.Get(t) for t in attr.GetTimeSamples()] or [attr.Get()]
        spots[str(p.GetPath())] = min(values, key=lambda v: abs(v[0] - cam_x))

    def place(p, xyz=None, spin=None, show=False):
        """세션 레이어에서 시각 0의 위치·회전·보이기만 덮어쓴다(장면 파일과 prim 구조는 그대로)."""
        with Usd.EditContext(stage, session):
            if xyz is not None:
                attr = p.GetAttribute("xformOp:translate")
                attr.Set(type(attr.Get(t0))(*xyz), t0)
            if spin is not None:
                p.GetAttribute("xformOp:rotateZ").Set(float(spin))
            UsdGeom.Imageable(p).GetVisibilityAttr().Set(
                UsdGeom.Tokens.inherited if show else UsdGeom.Tokens.invisible, t0)

    # 타이어를 보였다 숨겼다 하면 렌더러가 죽었다(2026-12-01, 타이어를 바꿀 때). 모두 보이게 두고 카메라 밖에 세워 둔다.
    park = {}
    for k, p in enumerate(bad_src + good_src):
        x, y, z = spots[str(p.GetPath())]
        park[str(p.GetPath())] = (cam_x + 40.0 + 1.0 * k, y, z)
        place(p, park[str(p.GetPath())], show=True)
    _log(out, f"start: 불량 타이어 {len(bad_src)}개, 정상 {len(good_src)}개, 결함 라벨 {kinds}, 카메라 x {cam_x:.2f} focal {focal}, {tires}개 x {frames}장")

    product = rep.create.render_product(CAMERA, (1920, 1080))
    rgb_a = rep.AnnotatorRegistry.get_annotator("rgb")
    box_a = rep.AnnotatorRegistry.get_annotator("bounding_box_2d_tight", init_params={"semanticTypes": ["class"]})
    rgb_a.attach([product])
    box_a.attach([product])
    for _ in range(10):         # 렌더 제품이 준비될 때까지(바로 찍으면 렌더러가 죽은 적이 있다)
        await app.next_update_async()
    counts = {"defect": 0, "good": 0, "boxes": 0, "skipped": 0}
    try:
        for i in range(tires):
            rng = random.Random(seed * 1_000_003 + i)          # 타이어마다 시드: 중간에 죽어도 이어 찍는다
            if any((out / "images" / lab / f"cap{i:04d}_{frames - 1}_{tag}.png").exists() for lab in ("defect", "good")):
                counts["skipped"] += 1
                continue
            bad = rng.random() < defect_ratio
            pool = bad_src if bad else good_src
            s = pool[rng.randrange(len(pool))]
            kind = None
            if bad:
                found = [p for p in Usd.PrimRange(s, Usd.TraverseInstanceProxies()) if p.GetName() == "OutletDefect"]
                kind = defect_kind(found[0]) if found else None
            x0, y0, z = spots[str(s.GetPath())]
            spin = rng.uniform(0, 360)
            dy = rng.uniform(-SPAN_Y, SPAN_Y)
            randomize(seed=rng.randrange(1 << 30), stage=stage, spin_tires=False)   # 조명만(회전은 place)
            label = "defect" if bad else "good"
            for f in range(frames):
                dx = -SPAN_X + 2 * SPAN_X * (f + rng.uniform(0.2, 0.8)) / frames
                place(s, (cam_x + dx, y0 + dy, z), spin, show=True)
                await rep.orchestrator.step_async(rt_subframes=4, pause_timeline=False)
                rgb = np.asarray(rgb_a.get_data())[..., :3]
                if rgb.size == 0:
                    continue
                h, w = rgb.shape[:2]
                rows = []
                if bad:
                    data = box_a.get_data() or {}
                    names = (data.get("info") or {}).get("idToLabels", {})
                    for r in (data.get("data") if data.get("data") is not None else []):
                        lab = names.get(str(int(r["semanticId"]))) or names.get(int(r["semanticId"])) or {}
                        k = str(lab.get("class", "")).split(",")[0] if isinstance(lab, dict) else ""
                        b = view_box((r["x_min"], r["y_min"], r["x_max"] + 1, r["y_max"] + 1), w, h, focal)
                        if k in CLASSES and b:
                            rows.append(f"{CLASSES.index(k)} {(b[0] + b[2]) / 2:.6f} {(b[1] + b[3]) / 2:.6f} "
                                        f"{b[2] - b[0]:.6f} {b[3] - b[1]:.6f}")
                name = f"cap{i:04d}_{f}_{tag}"
                (out / "images" / label).mkdir(parents=True, exist_ok=True)
                (out / "labels" / label).mkdir(parents=True, exist_ok=True)
                Image.fromarray(model_input(rgb, focal)).save(out / "images" / label / f"{name}.png")
                (out / "labels" / label / f"{name}.txt").write_text("\n".join(rows) + ("\n" if rows else ""))
                counts[label] += 1
                counts["boxes"] += len(rows)
            place(s, park[str(s.GetPath())], show=True)
            if i % 20 == 0:
                _log(out, f"{i}/{tires} {counts} (마지막 {label} {kind})")
    except Exception as error:
        import traceback
        _log(out, "ERROR " + repr(error) + "\n" + traceback.format_exc())
        raise
    finally:
        for a in (rgb_a, box_a):
            try:
                a.detach([product.path])
            except Exception:
                pass
        try:
            product.destroy()
        except Exception:
            pass
    _log(out, f"DONE {counts}")
    if on_done:
        on_done(out)
    return counts


def start(out, **kw):
    """GUI에서 비동기로 돌린다(원격 실행 연결은 바로 돌아온다)."""
    return asyncio.ensure_future(run(out, **kw))


def main(argv=None):
    """헤드리스 촬영: Isaac python.sh로 실행한다."""
    import argparse
    import sys

    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--scene", type=Path, required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--tires", type=int, default=300)
    p.add_argument("--frames", type=int, default=6)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--tag", default="p9")
    p.add_argument("--defect-ratio", type=float, default=0.7)
    args = p.parse_args(argv)
    repo = str(Path(__file__).resolve().parents[1])
    if repo not in sys.path:
        sys.path.insert(0, repo)

    from isaacsim import SimulationApp
    # Fabric 장면 전달을 끄면 박스 라벨이 엉뚱한 메시(타이어 전체, 스포크)에 붙었다(2026-12-01). 켜 둔다.
    # 렌더러가 죽던 것은 타이어를 보였다 숨겼다 해서였다 -> run()은 카메라 밖에 세워 두고 옮기기만 한다.
    sim = SimulationApp({"headless": True, "width": 1920, "height": 1080})
    import omni.usd
    ctx = omni.usd.get_context()
    ctx.open_stage(str(args.scene.resolve()))
    for _ in range(30):
        sim.update()
    while ctx.get_stage_loading_status()[2] > 0:
        sim.update()
    coro = run(args.out, tires=args.tires, frames=args.frames, seed=args.seed, defect_ratio=args.defect_ratio,
               tag=args.tag)
    code = 0
    try:
        if hasattr(sim, "run_coroutine"):
            sim.run_coroutine(coro)
        else:
            asyncio.get_event_loop().run_until_complete(coro)
    except Exception as error:
        import traceback
        out = Path(os.path.expanduser(args.out))
        out.mkdir(parents=True, exist_ok=True)
        _log(out, "ERROR " + repr(error) + "\n" + traceback.format_exc())
        code = 1
    sim.close()
    os._exit(code)


if __name__ == "__main__":
    main()
