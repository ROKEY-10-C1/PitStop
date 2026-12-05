"""맵 배출구 카메라로 타이어만 찍어 YOLO 학습 데이터(사진 + 결함 박스 라벨)를 만든다. Isaac GUI 안에서 돈다.

공정 리플레이를 돌리지 않는다. 빌드한 맵을 열고 배출구 타이어를 세션 레이어에서 시각 0에만 카메라 아래로 옮겨
회전·좌우 위치·조명을 무작위로 바꾼 뒤 벨트 방향으로 밀며 몇 장 찍는다(판별 노드와 같은 512 모델 입력).

mode
    overlay (기본) 정상 타이어(SupplyWheel_*)에 타이어마다 다른 결함과 방해 무늬(map_defects.py)를 덮어 찍는다.
                   결함은 크기·길이·굵기·위치·진하기가 매번 다르고, 먼지·얼룩·각인·휠 얼룩은 라벨 없이 섞인다.
    baked          빌드에 구운 결함(OutletReject_*, build.py --random-rejects 1.0)을 찍는다. 종류마다 모양이 하나다.
렌더러가 죽지 않도록 덮을 메시는 렌더 시작 전에 모두 만들어 카메라 밖에 세워 두고, 찍을 때 옮기기만 한다.

    # 헤드리스(GUI 없이, 권장): ~/isaacsim/python.sh isaac/tire_station/capture_map.py --scene isaac/scene/wheel_cell.usda \
    #     --out ~/map_cap/train --tires 300 --seed 1
    # GUI 안에서: from tire_station import capture_map; capture_map.start("~/map_cap/train", tires=300, seed=1)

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


CAP_ROOT = "/World/CaptureOverlay"
LIB = "/AssetLibrary"


def _geometry(stage, tire):
    """정상 타이어 prim -> map_defects.Geometry (치수는 빌드가 단 cell:* 속성, 고무 윗면은 타이어 원형 메시)."""
    import re

    from pxr import Usd, UsdGeom

    from tire_station.map_defects import Geometry, Surface

    def attr(name):
        a = tire.GetAttribute("cell:" + name)
        return float(a.Get()) if a and a.Get() is not None else None

    inner, outer, rim_width = attr("rimBeadDiameterM") / 2, attr("tireDiameterM") / 2, attr("rimBeadWidthM")
    lib = stage.GetPrimAtPath(LIB)
    protos = [c for c in lib.GetChildren() if re.fullmatch(r"Tire_\d+", c.GetName())]
    best = min(protos, key=lambda c: abs(int(c.GetName().split("_")[1]) * 0.0254 / 2 - inner))
    points = [tuple(v) for m in Usd.PrimRange(best) if m.IsA(UsdGeom.Mesh)
              for v in (UsdGeom.Mesh(m).GetPointsAttr().Get() or [])]
    return Geometry(inner, outer, rim_width, Surface(points)), best.GetName(), len(points)


def _overlay(stage, path, geo, defects, nuis, rng, park):
    """타이어 하나에 덮을 메시 묶음. 결함 묶음(D_k)에만 semantics class를 단다."""
    from pxr import Gf, UsdGeom, Vt

    from tire_station.replay_station import _add_class
    from tire_station.map_defects import defect_parts, nuisance_parts

    root = UsdGeom.Xform.Define(stage, path)
    root.AddTranslateOp().Set(Gf.Vec3d(*park))
    root.AddRotateZOp().Set(0.0)
    groups = [(f"D_{k}", kind, defect_parts(kind, geo, rng)) for k, kind in enumerate(defects)]
    groups += [(f"N_{k}", None, nuisance_parts(kind, geo, rng)) for k, kind in enumerate(nuis)]
    for name, kind, parts in groups:
        group = UsdGeom.Xform.Define(stage, f"{path}/{name}")
        for part, (pts, counts, idx), rgb in parts:
            m = UsdGeom.Mesh.Define(stage, f"{path}/{name}/{part}")
            m.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*p) for p in pts]))
            m.CreateFaceVertexCountsAttr(counts)
            m.CreateFaceVertexIndicesAttr(idx)
            m.CreateSubdivisionSchemeAttr("none")
            m.CreateDoubleSidedAttr(True)
            m.CreateDisplayColorAttr([Gf.Vec3f(*rgb)])
        if kind:
            _add_class(group.GetPrim(), kind)
    return root


async def run(out, tires=300, frames=6, seed=0, defect_ratio=0.7, tag="p9", on_done=None, mode="overlay", only_kinds=None):
    import numpy as np
    import omni.kit.app
    import omni.replicator.core as rep
    import omni.usd
    from PIL import Image
    from pxr import UsdGeom

    from tire_station.replay_station import defect_kind, label_defects, randomize
    from services.vision.tire_judge.view import model_input, view_box
    from services.vision.tire_judge.train_yolo import CLASSES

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
    if mode == "overlay":
        bad_src = []
    if not good_src or (mode == "baked" and not bad_src):
        raise RuntimeError(f"불량 {len(bad_src)}개, 정상 {len(good_src)}개: 맵 장면(baked는 --random-rejects 1.0)을 연다")
    kinds = label_defects(stage) if mode == "baked" else {}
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
    overlays = {}           # i -> (root prim, 결함 종류 목록, 타이어 prim)
    if mode == "overlay":
        from tire_station.map_defects import plan
        overlay_kinds = [c for c in CLASSES if c != "deformation"]      # 변형은 덮어 그릴 수 없다(형상 변화)
        if only_kinds:                                                  # 지정하면 그 종류만(새 종류 보충 촬영용)
            overlay_kinds = [c for c in overlay_kinds if c in only_kinds]
        geo, proto, npts = _geometry(stage, good_src[0])
        if stage.GetPrimAtPath(CAP_ROOT):
            stage.RemovePrim(CAP_ROOT)
        UsdGeom.Xform.Define(stage, CAP_ROOT)
        for i in range(tires):
            if any((out / "images" / lab / f"cap{i:04d}_{frames - 1}_{tag}.png").exists() for lab in ("defect", "good")):
                continue
            r = random.Random(seed * 1_000_003 + i + 500_000_000)
            defects, nuis = plan(r, overlay_kinds, defect_ratio)
            s_tire = good_src[r.randrange(len(good_src))]
            x, y, z = spots[str(s_tire.GetPath())]
            pk = (cam_x + 40.0 + 1.0 * len(good_src) + 0.8 * i, y, z)
            overlays[i] = (_overlay(stage, f"{CAP_ROOT}/T{i:04d}", geo, defects, nuis, r, pk), defects, s_tire, pk)
        _log(out, f"overlay: 타이어 원형 {proto}(점 {npts}개), inner {geo.inner:.3f} outer {geo.outer:.3f} "
                  f"rim {geo.rim_width:.3f}, 덮개 {len(overlays)}개")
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
            ov = overlays.get(i)
            if ov is not None:
                bad, s, kind = bool(ov[1]), ov[2], ",".join(ov[1]) or None
            else:
                bad = rng.random() < defect_ratio
                pool = bad_src if bad else good_src
                s = pool[rng.randrange(len(pool))]
                kind = None
            if ov is None and bad:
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
                if ov is not None:
                    ops = UsdGeom.Xformable(ov[0]).GetOrderedXformOps()
                    ops[0].Set(type(ops[0].Get())(cam_x + dx, y0 + dy, z))
                    ops[1].Set(float(spin))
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
            if ov is not None:
                ops = UsdGeom.Xformable(ov[0]).GetOrderedXformOps()
                ops[0].Set(type(ops[0].Get())(*ov[3]))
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
    p.add_argument("--mode", choices=("overlay", "baked"), default="overlay")
    p.add_argument("--kinds", default="", help="덮어 그릴 결함 종류를 쉼표로 제한(비우면 전부). 예: crack,foreign_object")
    args = p.parse_args(argv)
    repo = str(Path(__file__).resolve().parents[2])
    for _p in (repo, repo + "/isaac"):
        if _p not in sys.path:
            sys.path.insert(0, _p)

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
               tag=args.tag, mode=args.mode, only_kinds=[k for k in args.kinds.split(",") if k])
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
