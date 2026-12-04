"""Isaac GUI에 배출구 판별을 보여 주는 별도 창 두 개. 창 글자는 영어다(Kit UI 글꼴에 한글이 없어 ??로 보였다).

- "Tire Outlet Camera": /World/TireOutletCam을 보는 뷰포트 창(실시간 카메라 화면)
- "Tire Inspection": 판별 노드로 보낸 마지막 영상(모델 입력 512x512), 지금 구간 안의 타이어, 최근 판정(OK/NG·점수·NG 장 수)

replay_station.start(monitor=True)이 만들고 매 업데이트마다 update()를 부른다. GUI가 없으면(헤드리스) 아무것도 하지 않는다.
"""

from __future__ import annotations

import os

import numpy as np

# 녹화(CN7_RECORD=1, isaac/replay.py)가 프레임마다 읽는 판별 창 상태. 카메라(판별 노드로 보낸 장)·불량 사진·패널 글자를
# JPEG로 남겨 npz 재생에서도 같은 자리에 창을 띄운다(2026-12-03 사용자). 녹화가 아니면 JPEG를 만들지 않는다.
RECORDING = os.environ.get("CN7_RECORD") == "1"
REC = {}

# Kit 기본 UI 글꼴에는 한글이 없다(??로 보임). 이 글꼴이 있으면 패널을 한글로 쓰고, 없으면 영어로 쓴다.
# .ttc(글꼴 묶음)는 Kit UI가 읽지 못해 여전히 ??였다. 단일 .ttf만 쓴다.
KOREAN_FONTS = ("~/.local/share/fonts/NanumGothic.ttf",
                "/usr/share/fonts/truetype/nanum/NanumGothic.ttf")
STATION_KO = {"FL": "앞 왼쪽", "FR": "앞 오른쪽", "RL": "뒤 왼쪽", "RR": "뒤 오른쪽"}
STATION_EN = {"FL": "front left", "FR": "front right", "RL": "rear left", "RR": "rear right"}


HIDE_AFTER = None     # 불량 사진을 띄운 뒤 패널 창을 숨기기까지(초). None이면 숨기지 않는다(12/03 1초 → 12/03 사용자: 숨기지 않음)


def korean_font():
    import os
    return next((os.path.expanduser(f) for f in KOREAN_FONTS if os.path.exists(os.path.expanduser(f))), None)


def describe(tid: str, ko=True) -> str:
    """car1/FL#1 -> '1번 차 앞 왼쪽 (교체 1)'."""
    try:
        car, rest = tid.split("/", 1)
        station, attempt = rest.split("#", 1)
        n, a = int(car.removeprefix("car")), int(attempt.split("@", 1)[0])
    except ValueError:
        return tid
    if ko:
        return f"{n}번 차 {STATION_KO.get(station, station)}" + (f" (교체 {a})" if a else "")
    return f"car {n} {STATION_EN.get(station, station)}" + (f" (replacement {a})" if a else "")


def explain(v: dict, ko=True) -> str:
    """판정 -> 사람이 읽는 한 줄."""
    who = describe(v.get("tire_id", "?"), ko)
    frames, ng = v.get("frames"), v.get("ng_frames", 0)
    if ko:
        seen = f"({frames}장 중 {ng}장 이상)" if frames else ""
        return f"정상  {who} {seen}" if v.get("ok") else f"불량  {who} {seen} - 빼고 교체"
    seen = f"anomaly in {ng} of {frames} images" if frames else ""
    return f"OK  {who}  {seen}" if v.get("ok") else f"DEFECT  {who}  {seen} -> removed, replacement sent"


KIND_KO = {"scratch": "긁힘", "hole": "구멍", "wrong_material": "이질 재질", "deformation": "변형",
           "wheel_scratch": "휠 긁힘", "wheel_hole": "휠 찍힘"}

CAMERA_WINDOW = "Tire Outlet Camera"
PANEL_WINDOW = "Tire Inspection"
OK_COLOR = 0xFF4CC24C        # ABGR
NG_COLOR = 0xFF3C3CE6
DIM_COLOR = 0xFFB0B0B0


def _jpeg(rgb: np.ndarray) -> bytes:
    from io import BytesIO

    from PIL import Image
    buf = BytesIO()
    Image.fromarray(np.ascontiguousarray(rgb[..., :3])).save(buf, "JPEG", quality=85)
    return buf.getvalue()


def _rgba(rgb: np.ndarray) -> np.ndarray:
    h, w = rgb.shape[:2]
    out = np.empty((h, w, 4), np.uint8)
    out[..., :3] = rgb[..., :3]
    out[..., 3] = 255
    return out


def boxed(rgb: np.ndarray, box, color=(230, 40, 40), width=4, pad=0.02) -> np.ndarray:
    """사진에 문제 부분 박스(0~1 [x0, y0, x1, y1])를 빨간 테두리로 그린 사본. box가 없으면 테두리 전체를 칠한다."""
    out = np.array(rgb[..., :3], dtype=np.uint8, copy=True)
    h, w = out.shape[:2]
    x0, y0, x1, y1 = box if box else (0.0, 0.0, 1.0, 1.0)
    x0, x1 = (int(np.clip(v, 0, 1) * w) for v in (min(x0, x1) - pad, max(x0, x1) + pad))
    y0, y1 = (int(np.clip(v, 0, 1) * h) for v in (min(y0, y1) - pad, max(y0, y1) + pad))
    x1, y1 = max(x1, x0 + 2 * width), max(y1, y0 + 2 * width)
    out[y0:y0 + width, x0:x1] = color
    out[max(y1 - width, 0):y1, x0:x1] = color
    out[y0:y1, x0:x0 + width] = color
    out[y0:y1, max(x1 - width, 0):x1] = color
    return out


def verdict_line(v: dict) -> str:
    """판정 dict -> 한 줄 글자. 판별 노드가 frames/ng_frames를 주면 같이 쓴다."""
    tag = "OK" if v.get("ok") else "NG"
    score = v.get("score")
    text = f"{tag}  {v.get('tire_id', '?')}"
    if score is not None:
        text += f"  score {float(score):.3f}"
    if v.get("frames"):
        text += f"  NG {v.get('ng_frames', 0)}/{v['frames']}"
    return text


class InspectionMonitor:
    """카메라 창 + 판별 패널. 패널 글자는 PIL로 그린 그림이다: Kit UI 글꼴은 글꼴 파일을 바꿔도 한글 글자 영역을
    불러오지 않아(앱 재시작 설정) ??로 보였다(2026-12-01). 한글 .ttf가 없으면 영어 문장을 그린다."""

    TEXT_SIZE = (580, 280)

    def __init__(self, camera_path="/World/TireOutletCam", size=(640, 400), replay=False):
        """replay=True: 녹화 재생용. 카메라 창을 뷰포트 대신 녹화한 장을 보이는 그림 창으로 만든다."""
        import omni.ui as ui

        self.ui = ui
        self.replay = replay
        self.cam_provider = None
        if RECORDING and not replay:
            REC.clear()
            REC.update(on=True, panel=True, cam=None, photo=None, text=None)
        self._cam_name = None
        self.camera_path = camera_path
        # 다시 켤 때 같은 제목의 예전 창이 위에 겹쳐 남아 있었다(갱신 멈춘 창이 보임). 먼저 없앤다.
        for old in list(ui.Workspace.get_windows()):
            if old.title in (CAMERA_WINDOW, PANEL_WINDOW):
                old.visible = False
                try:
                    old.destroy()
                except Exception:
                    pass
        self.viewport = None
        # 자리: 로봇팔 카메라·레이저 창과 같은 2×2 칸(isaac/cell_runtime/mount/sensors.grid). 카메라 창은 오른쪽 열 위 칸,
        # 패널은 그 아래 칸(세로로 쌓음). 셀 밖(단독 실행)에서는 예전처럼 자리를 정하지 않는다.
        grid = None
        try:
            from cell_runtime.mount.sensors import grid as _grid
            grid = _grid()
        except Exception:
            pass
        if grid is not None:
            px_cam, px_panel, y_top, w, h = grid
            cam_h = 260                     # 오른쪽 열: 카메라 260 + 패널 나머지(2칸 높이 안에서)
            size = (w, cam_h)
            panel_h = 2 * h - cam_h
            self.TEXT_SIZE = (w - 20, max(120, panel_h - 200))
        if replay:
            self.cam_provider = ui.ByteImageProvider()
            self.viewport = ui.Window(CAMERA_WINDOW, width=size[0], height=size[1],
                                      flags=ui.WINDOW_FLAGS_NO_SCROLLBAR | ui.WINDOW_FLAGS_NO_DOCKING)
            if grid is not None:
                self.viewport.position_x, self.viewport.position_y = px_cam, y_top
            with self.viewport.frame:
                ui.ImageWithProvider(self.cam_provider, fill_policy=ui.IwpFillPolicy.IWP_PRESERVE_ASPECT_FIT)
        try:
            if replay:
                raise StopIteration
            from omni.kit.viewport.utility import create_viewport_window
            kw = {} if grid is None else {"position_x": px_cam, "position_y": y_top}
            self.viewport = create_viewport_window(CAMERA_WINDOW, width=size[0], height=size[1],
                                                   camera_path=camera_path, **kw)
        except StopIteration:
            pass
        except Exception as error:      # 뷰포트 확장이 없으면 패널만
            print(f"[tire_inspection] 카메라 창을 못 만듦: {error}")
        if grid is not None and self.viewport is not None:
            try:                        # 생성 인자의 위치가 무시되는 경우가 있어 만든 뒤 다시 고정한다
                self.viewport.position_x, self.viewport.position_y = px_cam, y_top
                self.viewport.width, self.viewport.height = size
            except Exception:
                pass
        self.font_path = korean_font()
        self.ko = self.font_path is not None
        self._fonts = {}
        self.provider = ui.ByteImageProvider()
        self.text_provider = ui.ByteImageProvider()
        self.window = ui.Window(PANEL_WINDOW, width=610, height=640)
        if grid is not None:
            self.window.position_x, self.window.position_y = px_panel, y_top + cam_h + 8
            self.window.width, self.window.height = w, panel_h
        with self.window.frame:
            with ui.VStack(spacing=4):
                # 마지막 불량 사진(+ 문제 부분 빨간 박스)을 가운데에 둔다
                ui.ImageWithProvider(self.provider, height=190 if grid is not None else 280, alignment=ui.Alignment.CENTER,
                                     fill_policy=ui.IwpFillPolicy.IWP_PRESERVE_ASPECT_FIT)
                ui.ImageWithProvider(self.text_provider, width=self.TEXT_SIZE[0], height=self.TEXT_SIZE[1])
        self.window.focus()
        self._last_defect = None
        self._defect = self._t("불량 사진: 아직 없음", "Last defect: none yet")
        self._last_view = None
        self._shown_at = None      # 불량 사진을 띄운 시각: HIDE_AFTER초 뒤 창을 숨긴다
        self._last_text = None
        self._last_draw = -1.0
        self._sent = self._t("판별에 보낸 사진: 없음", "Image sent for checking: none")

    def _font(self, size):
        from PIL import ImageFont
        if size not in self._fonts:
            try:
                self._fonts[size] = ImageFont.truetype(self.font_path, size) if self.font_path else ImageFont.load_default()
            except Exception:
                self._fonts[size] = ImageFont.load_default()
        return self._fonts[size]

    def _draw(self, rows):
        """rows: [(글자, (r,g,b), 크기)] -> text_provider 그림."""
        from PIL import Image, ImageDraw
        w, h = self.TEXT_SIZE
        img = Image.new("RGB", (w, h), (40, 42, 46))
        d = ImageDraw.Draw(img)
        y = 8
        for text, color, size in rows:
            d.text((10, y), text, fill=color, font=self._font(size))
            y += size + 9
        if RECORDING and not self.replay:
            REC["text"] = _jpeg(np.asarray(img))
        data = _rgba(np.asarray(img))
        try:
            self.text_provider.set_data_array(data, [w, h])
        except AttributeError:
            self.text_provider.set_bytes_data(data.flatten().tolist(), [w, h])

    def update(self, station, now: float):
        """패널에는 불량 판정만 보인다. 가장 최근 불량의 근거 장(판별 노드가 고른 frame)을 크게 띄우고, 판별 노드가
        이상 부분 박스(box, 0~1)를 주면 빨간 사각형으로 그린다. 종류(kind)가 오면 같이 쓴다."""
        if RECORDING and station.last_view is not None and station.last_view[0] != self._cam_name:
            self._cam_name = station.last_view[0]
            REC["cam"] = _jpeg(station.last_view[1])
        ng = [v for v in station.verdict_log if not v.get("ok")]
        last = ng[-1] if ng else None
        if last is not None and last is not self._last_view:
            self._last_view = last
            self._shown_at = now
            self.window.visible = True      # 새 불량이면 숨겼던 창을 다시 연다
            name = f"{last.get('tire_id')}@{last.get('frame', 0)}"
            rgb = station.view_cache.get(name)
            if rgb is None and station.last_view is not None:
                rgb = station.last_view[1]
            if rgb is not None:
                self._show(rgb, last.get("box"))
        if HIDE_AFTER is not None and self._shown_at is not None and now - self._shown_at >= HIDE_AFTER and self.window.visible:
            self.window.visible = False     # 마지막 불량 사진은 그대로 두고 창만 숨긴다(다음 불량에 다시 열림)
        ins = station.inspector
        inside = sorted(getattr(ins, "pending", {}) or {})
        if inside:
            who = ", ".join(describe(t, self.ko) for t in inside)
            status = (self._t(f"검사 중: {who}", f"Checking: {who}"), (255, 214, 51))
        elif getattr(station, "_ros", None) is not None:   # 판별 노드 연결(ROS) 정상, 카메라 아래 타이어 없음
            status = (self._t("정상 작동 중", "Running normally"), (90, 220, 120))
        else:
            status = (self._t("대기 중: 카메라 아래에 타이어 없음", "Waiting: no tyre under the camera"), (176, 176, 176))
        rows = [(f"{now:6.1f}" + ("초" if self.ko else "s"), (200, 200, 200), 15), (status[0], status[1], 17)]
        if last is None:
            rows.append((self._t("불량 타이어: 아직 없음", "Defective tyres: none yet"), (176, 176, 176), 17))
        else:
            kind = KIND_KO.get(last.get("kind"), last.get("kind")) if self.ko else last.get("kind")
            head = self._t(f"불량: {describe(last['tire_id'])}", f"DEFECT: {describe(last['tire_id'], False)}")
            rows.append((head + (f"  [{kind}]" if kind else ""), (235, 70, 70), 19))
            rows.append((self._t(f"이상 점수 {float(last.get('score') or 0):.2f}, {last.get('frames', 0)}장 중 "
                                 f"{last.get('ng_frames', 0)}장 이상" + (" (빨간 박스 = 이상 부분)" if last.get("box") else ""),
                                 f"score {float(last.get('score') or 0):.2f}, {last.get('ng_frames', 0)} of "
                                 f"{last.get('frames', 0)} images" + (" (red box = defect)" if last.get("box") else "")),
                         (220, 220, 220), 15))
            rows.append((self._t("벨트에서 빼고 같은 자리 교체 타이어 투입", "Removed; replacement sent"), (220, 220, 220), 15))
            rows.append((self._t("이전 불량", "Earlier defects"), (230, 230, 230), 16))
            for v in reversed(ng[-5:-1]):
                rows.append((f"{v.get('at', 0):6.1f}" + ("초  " if self.ko else "s  ") + describe(v["tire_id"], self.ko),
                             (230, 90, 90), 15))
        text = [r[0] for r in rows[1:]]
        if text != self._last_text or now - self._last_draw > 0.5:
            self._last_text, self._last_draw = text, now
            self._draw(rows)
            self._push_photo()
        if RECORDING:
            REC["panel"] = bool(self.window.visible)

    def _push_photo(self):
        """마지막 불량 사진을 이미지 제공자에 다시 넣는다. 위젯이 처음 그려지기 전에 한 번만 넣은 데이터는 비어 보였다
        (2026-12-04: 입력 영상은 정상인데 패널 사진 칸만 빔, 글자 패널은 0.5 s마다 다시 넣어 정상)."""
        data = getattr(self, "_photo", None)
        if data is None:
            return
        try:
            self.provider.set_data_array(data, [data.shape[1], data.shape[0]])
        except AttributeError:
            self.provider.set_bytes_data(data.flatten().tolist(), [data.shape[1], data.shape[0]])

    def _show(self, rgb, box=None):
        from PIL import Image, ImageDraw
        img = Image.fromarray(np.ascontiguousarray(rgb[..., :3]))
        if box:
            w, h = img.size
            x0, y0, x1, y1 = box
            pad = 6
            ImageDraw.Draw(img).rectangle([x0 * w - pad, y0 * h - pad, x1 * w + pad, y1 * h + pad],
                                          outline=(255, 40, 40), width=4)
        if RECORDING and not self.replay:
            REC["photo"] = _jpeg(np.asarray(img))
        data = _rgba(np.asarray(img))
        self._photo = data                  # update()가 글자 패널처럼 주기적으로 다시 넣는다(한 번만 넣으면 안 뜸)
        print(f"[tire_inspection] 불량 사진 표시: 입력 {rgb.shape} {rgb.dtype} 평균 {float(np.mean(rgb[..., :3])):.1f}, "
              f"박스 {box}")      # 진단용: 사진이 비는 원인 확인(빈 영상인지 표시 문제인지)
        try:
            self.provider.set_data_array(data, [data.shape[1], data.shape[0]])
        except AttributeError:      # 옛 Kit
            self.provider.set_bytes_data(data.flatten().tolist(), [data.shape[1], data.shape[0]])

    def _t(self, ko: str, en: str) -> str:
        return ko if self.ko else en

    def close(self):
        if RECORDING and not self.replay and REC:
            REC["on"] = False
        if self.window is not None:
            self.window.visible = False
            self.window.destroy()
            self.window = None
        if self.viewport is not None:
            try:
                self.viewport.visible = False      # destroy가 실패해도 화면에는 남지 않게
                self.viewport.destroy()
            except Exception:
                pass
            self.viewport = None


# ---- 녹화 재생(isaac/replay.py Player): 녹화한 상태 [창 있음, 패널 보임, 카메라·불량 사진·글자 JPEG 번호(-1 없음)]
_PLAY = None


def _set(provider, jpeg):
    from io import BytesIO

    from PIL import Image
    data = _rgba(np.asarray(Image.open(BytesIO(jpeg)).convert("RGB")))
    try:
        provider.set_data_array(data, [data.shape[1], data.shape[0]])
    except AttributeError:
        provider.set_bytes_data(data.flatten().tolist(), [data.shape[1], data.shape[0]])


def replay_state(state, images):
    global _PLAY
    if not state or not state[0]:
        replay_close()
        return
    if _PLAY is None:
        _PLAY = InspectionMonitor(replay=True)
        _PLAY._shown = [None, None, None]
    m = _PLAY
    for k, provider in enumerate((m.cam_provider, m.provider, m.text_provider)):
        idx = state[2 + k] if len(state) > 2 + k else -1
        if idx != m._shown[k] and idx is not None and idx >= 0 and provider is not None:
            _set(provider, images[idx])
        m._shown[k] = idx
    if m.window is not None and m.window.visible != bool(state[1]):
        m.window.visible = bool(state[1])


def replay_close():
    global _PLAY
    if _PLAY is not None:
        _PLAY.close()
        _PLAY = None
