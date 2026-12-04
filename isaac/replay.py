"""녹화 후 재생(CN7_RECORD=1, GUI): 물리는 그대로 돌리면서 자세를 기록하고, 공정이 끝나면 물리를 멈추고 기록을 실제 시간
1.0배(CN7_REPLAY_SPEED)로 화면에 되돌려 보여 준다(반복). 물리 결과는 바꾸지 않는다(2026-11-30).

기록(시뮬 시간 REC_HZ마다):
  - 강체·관절 링크: PhysX 자세(위치·쿼터니언). 목록은 2 s마다 다시 찾는다(재장전 너트처럼 중간에 생기는 것).
  - 보이기용 운동학 물체(AMR 2대·행거·차): USD World 행렬(session 레이어에 런타임이 쓴 값).
  - 보이기 상태: 바퀴·타이어·차·바퀴 사본(Fitted)처럼 공정 중 숨기고 보이는 것.
재생: session 레이어(가장 강함)에 xformOp:transform·xformOpOrder·visibility를 쓴다. 런타임이 AMR·차 자세와 보이기를 session에
쓰므로 그 아래 레이어에 쓰면 가려진다(2026-11-30: 재생 시작부터 바퀴가 끼워져 보임). Stop/Play 때 clear()가 쓴 것만 지운다.
"""
import math
import time
from base64 import b64decode, b64encode

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

from common.amr_topics import AMR_COUNT, amr_prim

REC_HZ = 30.
SENSOR_ROOT = "/World/MountCams"
PROXY_ROOT = "/World/OutletInspection"   # 배출구 → B1 프록시 타이어(tire_station/live.py, 런타임에 생기는 보이기용 Xform)
ROOTS = ("/World/Live", "/World/LeftFastenRobot", "/World/RightFastenRobot", "/World/RailLeft", "/World/RailRight",
         "/World/ReloadedNuts")
KINEMATIC = (*(p for k in range(1, AMR_COUNT + 1) for p in (amr_prim(k), amr_prim(k) + "/Hanger")),
             *(f"/World/Factory/LeftVehicleBuffer/Vehicle_{i}" for i in range(3)))   # AMR k prim은 common/amr_topics.py


def _quat_matrix(pos, quat):
    x, y, z, w = quat
    m = Gf.Matrix4d(1.)
    m.SetRotateOnly(Gf.Quatd(float(w), Gf.Vec3d(float(x), float(y), float(z))))
    m.SetTranslateOnly(Gf.Vec3d(*map(float, pos)))
    return m


class Recorder:
    def __init__(self, stage):
        from omni.physx import get_physx_interface
        self.stage = stage
        self.physx = get_physx_interface()
        self.bodies = []
        self.scale = {}                      # 몸체 prim의 축척(PhysX 자세에는 없음)
        self.frames = []                     # (t, {path: Matrix4d world}, {path: visibility})
        self.next_t = 0.
        self.scan_t = -1.
        self.watch_vis = []
        self.sensor_prims = []               # 장착 센서 외형·카메라(/World/MountCams, USD 자세)
        self.proxy_prims = []                # 배출구 프록시 타이어(USD 자세·보이기)
        self.proxies = {}                    # 경로 → {"defect", "params"}: 파일 재생에서 프록시를 다시 만든다
        self.ui = []                         # 프레임마다 센서 창 상태 {key: [보임, 글자, 선택적 이미지 번호]}
        self.ui_meta = {}                    # key → 창 제목·종류·뷰포트 설정
        self.ui_images = {}                  # JPEG → 번호, 같은 카메라 프레임은 한 번만 저장

    def _scan(self):
        cache = UsdGeom.XformCache()
        bodies = []
        for root in ROOTS:
            prim = self.stage.GetPrimAtPath(root)
            if not prim:
                continue
            for p in Usd.PrimRange(prim):
                if p.HasAPI(UsdPhysics.RigidBodyAPI):
                    path = str(p.GetPath())
                    bodies.append(path)
                    if path not in self.scale:
                        t = Gf.Transform(cache.GetLocalToWorldTransform(p))
                        self.scale[path] = Gf.Vec3d(t.GetScale())
        self.bodies = bodies
        vis = [p for p in KINEMATIC] + ["/World/Live/CN7", "/World/Live/DockedAMR", "/World/Live/DockLift"]
        for name in ("FL", "FR", "RL", "RR"):
            vis += [f"/World/Live/{name}/Wheel", f"/World/Live/{name}/Tire"]
        for i in range(3):
            fitted = self.stage.GetPrimAtPath(f"/World/Factory/LeftVehicleBuffer/Vehicle_{i}/Fitted")
            vis += [str(c.GetPath()) for c in (fitted.GetChildren() if fitted else [])]
        self.watch_vis = [p for p in vis if self.stage.GetPrimAtPath(p)]
        # 장착 센서(2026-12-01): 외형·카메라 자세와 레이저 빔 보이기도 기록해 재생에서 창과 함께 보인다
        cams = self.stage.GetPrimAtPath(SENSOR_ROOT)
        self.sensor_prims = []
        for p in (Usd.PrimRange(cams) if cams else []):
            if p == cams:
                continue
            if p.GetAttribute("xformOp:transform").IsValid():
                self.sensor_prims.append(str(p.GetPath()))
            if p.GetName() in ("Fan", "Line"):
                self.watch_vis.append(str(p.GetPath()))
        # 배출구 프록시 타이어(2026-12-03 사용자): 물리 강체도 ROOTS 아래도 아니어서 재생 처음 ~45 s 타이어가 안 보였다
        root = self.stage.GetPrimAtPath(PROXY_ROOT)
        self.proxy_prims = [str(c.GetPath()) for c in (root.GetChildren() if root else [])]
        for path in self.proxy_prims:
            self.watch_vis.append(path)
            if path not in self.proxies:
                import json
                prim = self.stage.GetPrimAtPath(path)
                a, b = prim.GetAttribute("cn7:defect"), prim.GetAttribute("cn7:defect_params")
                self.proxies[path] = {"defect": (a.Get() if a else "") or "",
                                      "params": json.loads(b.Get()) if b and b.Get() else None}

    def step(self, t):
        if t + 1e-9 < self.next_t:
            return
        self.next_t = t + 1. / REC_HZ
        if t - self.scan_t >= 2.:
            self.scan_t = t
            self._scan()
        world = {}
        for path in self.bodies:
            r = self.physx.get_rigidbody_transformation(path)
            if r.get("ret_val"):
                s = self.scale.get(path, Gf.Vec3d(1.))
                m = Gf.Matrix4d(1.).SetScale(s) * _quat_matrix(r["position"], r["rotation"])
                world[path] = m
        cache = UsdGeom.XformCache()
        for path in (*KINEMATIC, *self.sensor_prims, *self.proxy_prims):
            prim = self.stage.GetPrimAtPath(path)
            if prim:
                world[path] = Gf.Matrix4d(cache.GetLocalToWorldTransform(prim))
        ui = {}
        try:
            from cell_runtime.mount import sensors
            for key, w in sensors.UI.items():
                self.ui_meta[key] = {k: w[k] for k in ("title", "kind", "path") if k in w}
                ui[key] = [w["on"], w["text"]]
                if w.get("image") is not None:
                    ui[key].append(self.ui_images.setdefault(w["image"], len(self.ui_images)))
        except Exception:
            pass
        try:                                 # 배출구 판별 창(2026-12-03): 상태와 JPEG 세 장(카메라·불량 사진·글자)
            from tire_station import monitor as tire_monitor
            r = tire_monitor.REC
            if r:
                self.ui_meta["tire"] = {"title": "Tire Inspection", "kind": "tire"}
                ui["tire"] = [r["on"], r["panel"], *(-1 if r[k] is None else self.ui_images.setdefault(r[k], len(self.ui_images))
                                                     for k in ("cam", "photo", "text"))]
        except Exception:
            pass
        self.ui.append(ui)
        vis = {}
        # 몸체(너트 포함)도 보이기를 기록한다: 체결 로봇 헤드·재장전 너트는 언도크 때 숨겨져, 기록하지 않으면 재생 내내
        # 마지막 상태(숨김)로 남았다(2026-11-30 사용자: 끝의 너트 체결 장면 재생 오류)
        for path in list(self.watch_vis) + self.bodies:
            prim = self.stage.GetPrimAtPath(path)
            if prim:
                vis[path] = UsdGeom.Imageable(prim).ComputeVisibility()
        self.frames.append((t, world, vis))


class Player:
    def __init__(self, stage, frames, speed=1., ui=None, ui_meta=None, ui_images=(), proxies=None):
        self.stage, self.frames, self.speed = stage, frames, speed
        self.made = _make_proxies(stage, proxies or {})     # 파일 재생: 장면에 없는 배출구 프록시 타이어를 만든다
        self.ui, self.ui_meta = ui or [], ui_meta or {}
        self.ui_images = ui_images
        self.layer = stage.GetSessionLayer()
        self.authored = {}                                   # path → 원래 session에 있던 (order, visibility)
        self.wall0 = time.perf_counter()
        self.t0, self.t1 = frames[0][0], frames[-1][0]
        self.index = 0
        paths = set()
        for _, world, _ in frames:
            paths.update(world)
        # 부모가 기록된 몸체면 그 프레임 값, 아니면 정적 부모(처음 값)로 로컬 행렬을 만든다
        cache = UsdGeom.XformCache()
        self.paths = sorted(paths, key=lambda p: p.count("/"))
        self.parent = {}
        for path in self.paths:
            prim = stage.GetPrimAtPath(path)
            par = prim.GetParent() if prim else None
            anc = par
            while anc and str(anc.GetPath()) not in paths and anc.GetPath() != Sdf.Path.absoluteRootPath:
                anc = anc.GetParent()
            if anc and str(anc.GetPath()) in paths and anc == par:
                self.parent[path] = str(par.GetPath())
            else:
                self.parent[path] = Gf.Matrix4d(cache.GetLocalToWorldTransform(par)) if par else Gf.Matrix4d(1.)
        vis_paths = set()
        for _, _, vis in frames:
            vis_paths.update(vis)
        for path in set(self.paths) | vis_paths:
            spec = self.layer.GetPrimAtPath(path)
            old = {}
            for name in ("xformOpOrder", "xformOp:transform", "visibility"):
                a = spec.attributes.get(name) if spec else None
                old[name] = a.default if a is not None else None
            self.authored[path] = old
        with Sdf.ChangeBlock():
            for path in self.paths:
                spec = self.layer.GetPrimAtPath(path) or Sdf.CreatePrimInLayer(self.layer, path)
                order = spec.attributes.get("xformOpOrder") or Sdf.AttributeSpec(spec, "xformOpOrder",
                                                                                   Sdf.ValueTypeNames.TokenArray)
                order.default = ["xformOp:transform"]
        print("REPLAY %d frames, %.1f s of sim, %d prims, speed x%.1f" % (len(frames), self.t1 - self.t0,
              len(self.paths), speed), flush=True)

    def _windows(self):
        """녹화한 센서 창을 그 프레임의 보이기·글자·이미지 상태로 되돌린다."""
        if self.index >= len(self.ui):
            return
        try:
            from cell_runtime.mount import sensors
        except Exception:
            return
        state = self.ui[self.index]
        for key, m in self.ui_meta.items():
            if m.get("kind") == "tire":
                try:
                    from tire_station import monitor as tire_monitor
                    tire_monitor.replay_state(state.get(key), self.ui_images)
                except Exception as error:
                    print("REPLAY 판별 창 실패: %r" % (error,), flush=True)
                    self.ui_meta = {k: v for k, v in self.ui_meta.items() if v.get("kind") != "tire"}
                continue
            on, text, *image_id = state.get(key, [False, ""])
            if m.get("kind") == "image":
                image = self.ui_images[image_id[0]] if on and image_id else None
                sensors.image_window(key, m["title"], image is not None, text, image)
            else:
                sensors.window(key, m["title"], m["path"], on, text)

    def clear(self):
        """재생이 쓴 값을 지우고 원래 session 값으로 되돌린다(다음 Play가 원래 자세에서 시작하도록)."""
        try:
            from cell_runtime.mount import sensors
            for key, m in self.ui_meta.items():
                if m.get("kind") == "tire":
                    from tire_station import monitor as tire_monitor
                    tire_monitor.replay_close()
                elif m.get("kind") == "image":
                    sensors.image_window(key, m["title"], False)
                else:
                    sensors.window(key, m["title"], m["path"], False)
        except Exception:
            pass
        if self.made:                                         # 재생용으로 만든 프록시 타이어를 지운다
            with Usd.EditContext(self.stage, self.layer):
                for path in self.made:
                    self.stage.RemovePrim(path)
            self.made = []
        with Sdf.ChangeBlock():
            for path, old in self.authored.items():
                spec = self.layer.GetPrimAtPath(path)
                if not spec:
                    continue
                for name, value in old.items():
                    a = spec.attributes.get(name)
                    if value is None:
                        if a is not None:
                            spec.RemoveProperty(a)
                    elif a is not None:
                        a.default = value

    def update(self):
        t = self.t0 + (time.perf_counter() - self.wall0) * self.speed
        if t > self.t1:                                       # 끝나면 처음부터
            self.wall0 = time.perf_counter()
            self.index = 0
            t = self.t0
        while self.index + 1 < len(self.frames) and self.frames[self.index + 1][0] <= t:
            self.index += 1
        self._apply()

    def show(self, index):
        """고정 프레임 재생(영상 만들기, isaac/movie.py): 실제 시간과 상관없이 그 프레임을 보인다."""
        self.index = min(max(int(index), 0), len(self.frames) - 1)
        self._apply()

    def _apply(self):
        _, world, vis = self.frames[self.index]
        with Sdf.ChangeBlock():
            for path in self.paths:
                m = world.get(path)
                if m is None:
                    # 이 프레임에 아직 없는 몸체(중간에 생기는 재장전 너트)는 숨긴다
                    spec = self.layer.GetPrimAtPath(path) or Sdf.CreatePrimInLayer(self.layer, path)
                    attr = spec.attributes.get("visibility") or Sdf.AttributeSpec(spec, "visibility",
                                                                                   Sdf.ValueTypeNames.Token)
                    attr.default = "invisible"
                    continue
                par = self.parent[path]
                pw = world.get(par) if isinstance(par, str) else par
                if pw is None:
                    continue
                spec = self.layer.GetPrimAtPath(path) or Sdf.CreatePrimInLayer(self.layer, path)
                attr = spec.attributes.get("xformOp:transform")
                if attr is None:
                    attr = Sdf.AttributeSpec(spec, "xformOp:transform", Sdf.ValueTypeNames.Matrix4d)
                attr.default = m * pw.GetInverse()
            for path, token in vis.items():
                spec = self.layer.GetPrimAtPath(path) or Sdf.CreatePrimInLayer(self.layer, path)
                attr = spec.attributes.get("visibility")
                if attr is None:
                    attr = Sdf.AttributeSpec(spec, "visibility", Sdf.ValueTypeNames.Token)
                attr.default = token
        self._windows()


def _make_proxies(stage, proxies):
    """녹화한 배출구 프록시 타이어 중 장면에 없는 것을 session 레이어에 만든다(결함 메시 포함). 반환: 만든 경로."""
    made = []
    if not proxies:
        return made
    try:
        from tire_station.live import make_proxy
    except Exception as error:
        print("REPLAY 프록시 타이어 못 만듦: %r" % (error,), flush=True)
        return made
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for path, info in sorted(proxies.items()):
            if stage.GetPrimAtPath(path):
                continue
            try:
                make_proxy(stage, path, info.get("defect") or None, info.get("params"))
                made.append(path)
            except Exception as error:
                print("REPLAY 프록시 %s 실패: %r" % (path, error), flush=True)
    return made


# ---- 파일 저장·불러오기 (docs/replay/*.npz) ----
def save(frames, path, meta=None, ui=None, ui_meta=None, ui_images=()):
    """기록을 압축 npz로: 시각(N), 경로(P), World 행렬(N, P, 4, 4, 없으면 NaN), 보이기(N, V: 1 보임, 0 숨김, 255 없음)."""
    import json
    import numpy as np
    paths = sorted({p for _, w, _ in frames for p in w})
    vpaths = sorted({p for _, _, v in frames for p in v})
    pi = {p: i for i, p in enumerate(paths)}
    vi = {p: i for i, p in enumerate(vpaths)}
    mats = np.full((len(frames), len(paths), 4, 4), np.nan, np.float32)
    vis = np.full((len(frames), len(vpaths)), 255, np.uint8)
    for k, (_, world, v) in enumerate(frames):
        for p, m in world.items():
            mats[k, pi[p]] = np.array(m, np.float64)
        for p, token in v.items():
            vis[k, vi[p]] = 0 if token == "invisible" else 1
    np.savez_compressed(path, t=np.array([f[0] for f in frames]), paths=np.array(paths), mats=mats,
                        vpaths=np.array(vpaths), vis=vis, meta=np.array(json.dumps(meta or {}, ensure_ascii=False)),
                        ui=np.array(json.dumps({"frames": ui or [], "meta": ui_meta or {},
                                                "images": [b64encode(jpeg).decode("ascii") for jpeg in ui_images]},
                                               ensure_ascii=False)))


def load(path):
    import json
    import numpy as np
    d = np.load(path, allow_pickle=False)
    paths, vpaths = [str(p) for p in d["paths"]], [str(p) for p in d["vpaths"]]
    mats, vis = d["mats"], d["vis"]
    frames = []
    for k, t in enumerate(d["t"]):
        world = {p: Gf.Matrix4d(*[float(v) for v in mats[k, i].ravel()])
                 for i, p in enumerate(paths) if not np.isnan(mats[k, i, 0, 0])}
        v = {p: ("invisible" if vis[k, i] == 0 else "inherited") for i, p in enumerate(vpaths) if vis[k, i] != 255}
        frames.append((float(t), world, v))
    meta = json.loads(str(d["meta"]))
    if "ui" in d.files:                                     # 센서 창(2026-12-01부터 기록)
        u = json.loads(str(d["ui"]))
        meta["_ui"], meta["_ui_meta"] = u.get("frames", []), u.get("meta", {})
        meta["_ui_images"] = tuple(b64decode(s) for s in u.get("images", ()))
    return frames, meta
