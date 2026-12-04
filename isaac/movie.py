"""녹화(npz)를 한 번에 이어지는 카메라로 찍는다(영상 만들기, isaac/tools/replay_movie.sh).

재생기를 실제 시간 대신 프레임 번호로 한 장씩 넘기고, 장면마다 정한 카메라(SHOTS) 사이를 부드럽게 옮기며
화면 전체(3D 뷰 + 켜진 센서 창)를 한 장씩 이미지로 저장한다. mp4로 묶는 것은 셸 스크립트가 한다.
물리는 멈춘 채 기록만 다시 그리므로 시뮬레이션 결과에는 영향이 없다.
"""

import os

from pxr import Gf, Usd, UsdGeom

CAM = "/World/CaptureCamera"
AMR = "/World/RosAmr"
WARMUP = 120          # 첫 프레임 전에 렌더·센서 창이 자리잡도록 그냥 돌리는 횟수


def V(x, y, z):
    return Gf.Vec3d(x, y, z)


def follow(path, dx=0., dy=0., dz=0.):
    """움직이는 물체(path의 그 프레임 위치)에 offset을 더한 점."""
    return (path, Gf.Vec3d(dx, dy, dz))


CENTER = Gf.Vec3d(2., 0., 0.)


def inside(path, dist, height):
    """움직이는 물체에서 공장 안쪽(CENTER 쪽)으로 dist, 위로 height 떨어진 눈(벽 밖으로 나가지 않게)."""
    return ("inside", path, dist, height)


def chase(path, dist, height):
    """움직이는 물체가 지나온 쪽(이동 방향 반대)으로 dist, 위로 height 떨어진 눈. 차가 지나온 통로 위라 가리는 것이 없다
    (1F 브리지 아래를 지날 때도 낮게 따라본다)."""
    return ("chase", path, dist, height)


# (사건, 사건 뒤 s, 바뀌는 데 걸리는 s, 눈, 보는 점, 초점거리 mm). 사건 시각은 녹화에서 찾는다(events),
# 그래서 녹화마다 공정 시각이 달라도 같은 장면에 맞는다. 눈·보는 점은 고정점(V), follow, inside, chase
SHOTS = [
    ("start", 0., 0., V(-6., 24., 21.), V(2., 0., 0.), 18.),                     # 공장 전체
    ("tire", 2.5, 4., V(15.5, 5.5, 6.8), V(10.6, 0., 2.6), 22.),                # 1F 배출구 타이어 판별
    ("tire_off", -.5, 4., V(11.5, 9.5, 6.5), V(5.5, 1.5, .6), 20.),             # 브리지 → B1 공급 벨트
    ("pick", -17., 5., inside(AMR, 7., 5.), follow(AMR, 0., 0., .8), 20.),     # AMR이 입고 칸에서 차를 싣고 셀로
    ("pick", -2., 4., V(2.8, 6.4, 4.8), V(2.4, 3.2, .7), 20.),                 # P+ 장착 로봇이 전륜 타이어를 집음
    ("pick", 15., 5., follow(AMR, 4., 6.5, 4.2), follow(AMR, 0., 0., .8), 20.),  # 셀 진입·B 도킹
    ("mount_f", -10., 5., V(6.4, 5.6, 2.6), V(3.4, .9, .95), 24.),             # 전륜 장착(레이저·스터드 위상·압입)
    ("fasten_f", -2., 4., V(5.2, 5.4, 3.2), V(3.9, 1.2, .95), 24.),            # 전륜 체결(F 로봇이 −x로 뻗음)
    ("carriage", -1., 4., V(2., 8.6, 4.8), V(2., 1.2, .8), 20.),               # 장착·체결 캐리지가 레일 따라 이동
    ("mount_r", 3.5, 4., V(1.7, 4.4, 4.2), V(.9, .85, .95), 22.),              # 후륜 장착
    ("fasten_r", -1., 4., V(1.9, 4.6, 4.4), V(1.1, 1., .95), 22.),             # 후륜 체결
    ("depart", -1., 5., V(4.5, 7.5, 5.5), follow(AMR, 0., 0., .8), 20.),      # 전방 출차·캐리지 복귀(셀 안에서 따라봄)
    ("depart", 9., 5., chase(AMR, 6.5, 2.), follow(AMR, 0., 0., .7), 20.),    # 동쪽 복귀 통로(브리지 아래)를 뒤에서 따라감
    ("west_run", 0., 6., inside(AMR, 8., 6.), follow(AMR, 0., 0., .5), 18.),  # 남쪽 통로 → 출고 버퍼
    ("end", -37., 8., inside(AMR, 9., 7.), follow(AMR, 0., 0., .3), 18.),     # 빈 AMR → 충전 칸
    ("end", -11., 9., V(-6., 24., 21.), V(2., 0., 0.), 18.),                  # 다시 공장 전체
]


def events(frames, ui):
    """녹화에서 장면 기준 사건 시각(시뮬 s)을 찾는다. 못 찾은 사건은 빠진다(그 장면을 건너뜀)."""
    import numpy as np

    from common.cell.process import CELL_DOCK_X

    t = np.array([f[0] for f in frames])
    def pos(path, k):
        return np.array([f[1][path].ExtractTranslation()[k] if path in f[1] else np.nan for f in frames])
    ax, ay = pos(AMR, 0), pos(AMR, 1)
    cx = pos("/World/RailLeft/Carriage", 0)
    def on(*keys):
        return np.array([any(bool((u.get(k) or [False])[0]) for k in keys) if u else False for u in ui] +
                        [False] * (len(t) - len(ui)))[:len(t)]
    def first(mask, after=-1.):
        idx = np.nonzero(mask & (t >= after))[0]
        return float(t[idx[0]]) if len(idx) else None
    ev = {"start": float(t[0]), "end": float(t[-1])}
    ev["tire"] = first(on("tire"))
    if ev["tire"] is not None:
        ev["tire_off"] = first(~on("tire"), ev["tire"])
    ev["pick"] = first(on("cam:L", "cam:R"))
    ev["dock"] = first((np.abs(ax - CELL_DOCK_X) < .03) & (np.abs(ay) < .05))
    if ev["dock"] is not None:
        ev["mount_f"] = first(on("cam:L", "cam:R", "laser:L", "laser:R"), ev["dock"])
        ev["fasten_f"] = first(on("fasten:L", "fasten:R"), ev["dock"])
        ev["depart"] = first(ax > CELL_DOCK_X + .1, ev["dock"])
    ev["carriage"] = first(cx < 2.3)
    if ev["carriage"] is not None:
        ev["mount_r"] = first(on("cam:L", "cam:R", "laser:L", "laser:R"), ev["carriage"] + 1.)
        if ev["mount_r"] is not None:
            ev["fasten_r"] = first(on("fasten:L", "fasten:R"), ev["mount_r"])
    if ev.get("depart") is not None:
        ev["west_run"] = first(ay < -8.5, ev["depart"])
    return {k: v for k, v in ev.items() if v is not None}


def resolve(frames, ui):
    """SHOTS를 녹화의 사건 시각으로 (시작 s, 바뀌는 s, 눈, 보는 점, 초점) 목록으로 바꾼다(시각 순)."""
    ev = events(frames, ui)
    print("MOVIE events", {k: round(v, 1) for k, v in sorted(ev.items(), key=lambda kv: kv[1])}, flush=True)
    shots = [(ev[name] + dt, blend, eye, target, focal) for name, dt, blend, eye, target, focal in SHOTS if name in ev]
    shots.sort(key=lambda s: s[0])
    return shots


def _smooth(s):
    s = min(max(s, 0.), 1.)
    return s * s * (3. - 2. * s)


class Movie:
    def __init__(self, stage, out_dir, stride=1):
        from omni.kit.renderer_capture import acquire_renderer_capture_interface

        self.stage, self.out_dir, self.stride = stage, out_dir, max(1, int(stride))
        os.makedirs(out_dir, exist_ok=True)
        self.cap = acquire_renderer_capture_interface()
        self.op = UsdGeom.Xformable(stage.GetPrimAtPath(CAM)).GetOrderedXformOps()[0]
        self.focal = UsdGeom.Camera(stage.GetPrimAtPath(CAM)).GetFocalLengthAttr()
        self.last = {}                 # follow 물체의 마지막 위치(그 프레임에 없을 때)
        self.shots = None              # resolve(): 녹화 사건 시각에 맞춘 장면
        self.heading = {}              # chase 물체의 부드럽게 한 이동 방향
        self.prev = {}
        self.warm = WARMUP
        # 미리보기용 구간(시뮬 s, CN7_MOVIE_RANGE="125,140")
        rng = os.environ.get("CN7_MOVIE_RANGE") or None
        self.t_start, self.t_end = (float(x) for x in rng.split(",")) if rng else (-1., 1e9)
        self.index = None
        self.count = 0
        print("MOVIE frames → %s (stride %d)" % (out_dir, self.stride), flush=True)

    def _point(self, spec, world):
        if isinstance(spec, Gf.Vec3d):
            return spec
        if spec[0] == "chase":
            _, path, dist, height = spec
            p = self._point((path, Gf.Vec3d(0, 0, 0)), world)
            d = self.heading.get(path, Gf.Vec3d(1, 0, 0))
            return p - d * dist + Gf.Vec3d(0, 0, height)
        if spec[0] == "inside":
            _, path, dist, height = spec
            p = self._point((path, Gf.Vec3d(0, 0, 0)), world)
            d = Gf.Vec3d(CENTER[0] - p[0], CENTER[1] - p[1], 0.)
            n = d.GetLength()
            d = d / n if n > 1e-6 else Gf.Vec3d(1, 0, 0)
            return p + d * dist + Gf.Vec3d(0, 0, height)
        path, off = spec
        m = world.get(path)
        if m is not None:
            self.last[path] = Gf.Vec3d(m.ExtractTranslation())
        return self.last.get(path, Gf.Vec3d(0, 0, 0)) + off

    def _track(self, world):
        """chase 물체의 이동 방향을 갱신한다(멈춰 있으면 그대로, 돌 때 천천히 따라 돌게 걸러서)."""
        a = min(1., .04 * self.stride)
        for shot in self.shots:
            spec = shot[2]
            if not (isinstance(spec, tuple) and spec[0] == "chase"):
                continue
            path = spec[1]
            m = world.get(path)
            if m is None:
                continue
            p = Gf.Vec3d(m.ExtractTranslation())
            q = self.prev.get(path)
            self.prev[path] = p
            if q is None:
                continue
            v = Gf.Vec3d(p[0] - q[0], p[1] - q[1], 0.)
            if v.GetLength() < 1e-3 * self.stride:
                continue
            d = self.heading.get(path, v.GetNormalized())
            d = d * (1. - a) + v.GetNormalized() * a
            self.heading[path] = d.GetNormalized()

    def _shot(self, k, world):
        _, _, eye, target, focal = self.shots[k]
        return self._point(eye, world), self._point(target, world), focal

    def aim(self, t, world):
        self._track(world)
        k = max(i for i, s in enumerate(self.shots) if s[0] <= t or i == 0)
        eye, target, focal = self._shot(k, world)
        start, blend = self.shots[k][0], self.shots[k][1]
        if k > 0 and blend > 0 and t < start + blend:
            e0, t0, f0 = self._shot(k - 1, world)
            s = _smooth((t - start) / blend)
            eye, target, focal = e0 + (eye - e0) * s, t0 + (target - t0) * s, f0 + (focal - f0) * s
        m = Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1)).GetInverse()
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            self.op.Set(m)
            self.focal.Set(float(focal))

    def _tire_overlay(self, player):
        """배출구 판별 창의 두 그림(카메라 사진·불량 사진)은 이 재생에서 omni.ui 그림이 실행마다 빈칸이 되기도 해서
        (2026-12-04), 녹화한 JPEG와 그 그림 자리(화면 px)를 적어 두고 mp4로 묶을 때 그 자리에 붙인다."""
        state = player.ui[self.index].get("tire") if self.index < len(player.ui) else None
        if not state or not state[0]:
            return
        import json

        import omni.ui as ui
        from tire_station.monitor import CAMERA_WINDOW, PANEL_WINDOW

        items = []
        for title, k, image_h in ((CAMERA_WINDOW, 2, None), (PANEL_WINDOW, 3, 190)):
            idx = state[k] if len(state) > k else -1
            win = ui.Workspace.get_window(title)
            if idx is None or idx < 0 or win is None or not win.visible:
                continue
            x, y, w, h = win.position_x, win.position_y + 24, win.width, win.height - 24     # 제목줄 24 px 아래
            if image_h is not None:
                h = image_h + 8
            name = os.path.join(self.out_dir, "tire_%d.jpg" % idx)
            if not os.path.exists(name):
                with open(name, "wb") as f:
                    f.write(player.ui_images[idx])
            items.append(dict(img=name, rect=[x + 4, y + 4, w - 8, h - 8]))
        if items:
            with open(os.path.join(self.out_dir, "overlay.jsonl"), "a") as f:
                f.write(json.dumps(dict(frame=self.count, items=items)) + "\n")

    def step(self, player):
        """한 번의 app.update마다 부른다: 다음 프레임을 보이고 그 화면 저장을 요청한다. 끝나면 True."""
        if self.shots is None:
            self.shots = resolve(player.frames, player.ui)
        if self.index is None:
            self.index = next((i for i, f in enumerate(player.frames) if f[0] >= self.t_start), 0)
        if self.warm > 0:
            self.warm -= 1
            player.show(self.index)
            self.aim(player.frames[self.index][0], player.frames[self.index][1])
            return False
        if self.index >= len(player.frames) or player.frames[self.index][0] > self.t_end:
            self.cap.wait_async_capture()
            print("MOVIE done: %d frames" % self.count, flush=True)
            return True
        player.show(self.index)
        t, world, _ = player.frames[self.index]
        self.aim(t, world)
        self._tire_overlay(player)
        self.cap.capture_next_frame_swapchain(os.path.join(self.out_dir, "%05d.png" % self.count))
        self.count += 1
        self.index += self.stride
        if self.count % 300 == 0:
            self.cap.wait_async_capture()
            print("MOVIE %d frames, sim %.1f s" % (self.count, t), flush=True)
        return False
