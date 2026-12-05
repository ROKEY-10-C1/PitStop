"""통합 셀 장착 로봇 센서 보이기(2026-12-01): 레이저 프로파일러 2대·D405 손목 카메라 외형과 손목 RGB 확인 창.

2026-12-01부터 측정도 한다: 손목 D405(렌더 RGB-D → WHEEL_MODE)로 타이어 위치·회전각, 레이저 프로파일러(빔 레이캐스트)로 그리퍼 안
휠과 허브 앞 휠–허브 상대 위치(env.wrist·env.laser). 외형은 그리퍼 PhysX 자세를 따라가고,
센서가 켜지는 구간에만 빔·화면을 보인다:
    카메라  집으러 다가가 내려가기까지(phase approach·descend) + 꺼진 뒤 HOLD_S → 'Wrist RGB' 창
            (2026-12-01: approach만 켜니 너무 짧게 켜졌다 꺼졌다. 2026-12-02 사용자: 타이어를 기다리는 wait_tire는 장착
            로봇의 처음 상태라 셀 시작부터 L·R 창이 다 떴다 → 그 로봇이 실제로 작업할 때만 그 창을 띄운다)
    레이저  정렬(phase "align") → 빨간 부채꼴 빔, 'Laser' 확대 창은 끼워 넣기(insert) 끝까지(+ HOLD_S)
창 위 글자(2026-12-01 사용자 요청): 카메라 = 집기 자세까지 남은 각도 → Complete, 레이저 = 휠–허브 중심 어긋남 mm → Complete
외형 코드는 단독 벤치와 같다(같은 폴더: laser_profiler.LaserProfiler, gripper_camera.D405Rig). 물리 없음.
"""
import os
import sys

import carb
import numpy as np


POSE_SKIP_TOL = 2e-5   # laser_profiler.POSE_SKIP_TOL과 같은 값(이 모듈은 laser_profiler를 늦게 import하므로 따로 둔다)


def same_pose(last, RG, oG, tol=POSE_SKIP_TOL):
    """마지막으로 USD에 쓴 (RG, oG)와 tol 이내면 True(표시용 센서 전용, 자세 설명은 laser_profiler.same_pose)."""
    return (last is not None and float(np.abs(last[0] - RG).max()) < tol and float(np.abs(last[1] - oG).max()) < tol)

_VISION = os.path.dirname(os.path.abspath(__file__))
CAMERA_PHASES = ("approach", "descend")
APPROACH_MM = 34.0   # 스터드 위상 확인 거리(control_base.APPROACH_GAP과 같은 값)
PICK_CENTER_MM = 1.                         # 집기 창: 그리퍼 중심–타이어 중심(D405) 수평 어긋남 완료 기준
HOLD_S = 1.5                                # 카메라 구간이 끝난 뒤에도 창을 더 보이는 시간(물리 s)
LASER_PHASES = ("align",)                   # 빨간 빔(측정)은 정렬 동안만
LASER_WINDOW_PHASES = ("align", "insert")   # 확대 창은 끼워 넣기 끝(장착 완료)까지(2026-12-01 사용자 요청)
EVERY = 4                                   # 창 글자·보이기는 4스텝마다. 외형·카메라는 매 스텝 따라간다(2026-12-01:
                                            # 4스텝마다 옮기니 화면은 매 스텝 그려져 확대 창이 덜덜 떨려 보였다)
FOLLOW_EVERY_HEADLESS = 8                   # 헤드리스는 레이저·카메라 외형 자세를 8스텝(30 Hz)마다 따라간다(2026-12-04 성능: 매 스텝 USD 쓰기가
                                            # 설비 파이썬 시간의 절반이었다). GUI는 화면이 매 스텝 그려져 떨려 보이므로 매 스텝(위 EVERY 주석).
                                            # 촬영은 capture_frames가 follow를 직접 다시 부르고 레이저 측정은 자세를 인자로 받아 영향 없다.
TITLE = {"Left": "Wrist RGB L", "Right": "Wrist RGB R"}   # Isaac UI 글꼴에 한글이 없다(?? 로 보임)
LASER_TITLE = {"Left": "Laser L", "Right": "Laser R"}
PILOT_CLEAR_MM = .08                        # 파일럿–보어 반경 여유(params: Ø66.94 / Ø67.1)


class MountSensors:
    def __init__(self, stage, units, gui, cams=None, lasers=None):
        """cams·lasers: 이미 만든 측정 센서(넘기면 그대로 씀). 없으면 여기서 만든다."""
        if _VISION not in sys.path:
            sys.path.insert(0, _VISION)
        from gripper_camera import D405Rig, GripperCamera
        from laser_profiler import LaserProfiler
        self.units = units                  # {"L"/"R": MountSide}
        self.rigs = {}
        self.measuring = []
        for k, (side, u) in enumerate(sorted(units.items())):
            # 2026-12-01: 측정도 실제 센서로 — 손목 D405 렌더 영상(WHEEL_MODE)으로 타이어, 레이저 빔 레이캐스트로 그리퍼 안 휠과
            # 휠–허브 상대 위치. 제어 코드(common/mount)는 env.wrist·env.laser가 있으면 정답 대신 이것만 쓴다
            env = u.env
            if cams is not None and lasers is not None:
                self.rigs[side] = (cams[u.label], lasers[u.label])
                self.measuring.append("given " + u.label)
                continue
            try:
                cam = GripperCamera(None, stage, u.label)
                cam.sync = getattr(env, "sync_proxies", None)
                env.__dict__.setdefault("wrist", {})[u.label] = cam
                self.measuring.append("wrist " + u.label)
            except Exception as error:
                carb.log_warn("[CellGraph] 손목 D405 측정 카메라 실패(외형만): %s" % error)
                cam = D405Rig(stage, f"/World/MountCams/Wrist{u.label}")
            laser = LaserProfiler(stage, u.label, np.random.default_rng([int(getattr(env, "seed", 0)), k, 7]))
            env.__dict__.setdefault("laser", {})[u.label] = laser
            self.measuring.append("laser " + u.label)
            self.rigs[side] = (cam, laser)
        self.stage = stage
        self.gui, self.windows, self.n, self.cam_until = gui, {}, 0, {}
        self.laser_until, self.laser_last = {}, {}
        self.cam_last = {}                       # 센서 스텝이 손목 카메라에 마지막으로 쓴 자세
        self.zoom_last = {}                      # 줌 카메라에 마지막으로 쓴 자세(같으면 건너뜀)
        # Replay pauses as soon as the plant binds, before the first sensor step.
        self.zoom_ops = {side: self._zoom_camera(unit.label) for side, unit in units.items()}
        carb.log_warn("[CellGraph] 장착 센서 %s: 실제 측정 %s (카메라 켜질 때만 RGB 창)" % (sorted(self.rigs), self.measuring))

    def step(self):
        self.n += 1
        ui_now = self.n % EVERY == 0
        follow_now = self.gui or self.n % FOLLOW_EVERY_HEADLESS == 0
        for side, u in self.units.items():
            if not (follow_now or ui_now):
                continue                             # 이 스텝은 자세 계산(grip_frame)도 필요 없다
            cam, laser = self.rigs[side]
            try:
                RG, oG = u.grip_frame()
            except Exception:
                continue
            beam = u.phase in LASER_PHASES            # 아래 ui_now 구간에서도 쓴다(follow_now가 아닌 스텝 포함)
            if follow_now:
                # 촬영 코드(capture_frames)도 cam.follow를 직접 부르며 쓰기 레이어가 다를 수 있으므로 캐시는 gripper_camera가 아니라
                # 이 센서 스텝에 둔다(같은 자세면 건너뜀). 촬영 경로는 항상 follow를 그대로 실행한다
                last = self.cam_last.get(side)
                if not same_pose(last, np.asarray(RG, float), np.asarray(oG, float)):
                    self.cam_last[side] = (np.array(RG, float), np.array(oG, float))
                    cam.follow(RG, oG)
                laser.follow(RG, oG, beam_on=beam)
                if self.gui:                           # 줌 카메라는 GUI 레이저 창에만 쓴다(헤드리스는 건너뜀, 2026-12-04 성능)
                    self._follow_zoom(side, RG, oG)
            if not ui_now:
                continue
            t = u.env.t
            stud = getattr(u, "stud_status", None)
            # 허브 앞 대기 위치(120 mm, align)부터 스터드 위상 확인(34 mm)이 끝날 때까지도 창을 띄운다(2026-12-01 사용자)
            # 허브 앞 대기 위치(120 mm, align)부터 끼워 넣기 끝까지 창을 띄우고(스터드 위상 수치를 보이게), 그동안 숨긴 조명을 켠다
            at_hub = u.phase in ("align", "insert")
            if u.phase in CAMERA_PHASES or at_hub or (stud and stud.get("active")):
                self.cam_until[side] = t + HOLD_S
            if hasattr(cam, "illum"):
                cam.illum(at_hub)
            self._window(("cam", side), TITLE.get(u.label, "Wrist RGB " + u.label), cam.path,
                         t <= self.cam_until.get(side, -1.),
                         self._camera_text(u, RG, oG))
            if u.phase in LASER_WINDOW_PHASES:
                self.laser_until[side] = t + HOLD_S
            self._window(("laser", side), LASER_TITLE.get(u.label, "Laser " + u.label), self.zoom_path(u.label),
                         t <= self.laser_until.get(side, -1.),
                         self._laser_text(side, u, beam))

    # ---- 화면 수치
    def _camera_text(self, u, RG, oG=None):
        """손목 카메라 창 글자: 집기 자세까지 남은 각도(그리퍼 ↔ 집기 목표 회전), 다 오면 Complete.
        허브 앞에서는 스터드 위상(D405가 잰 값, side_align.stud_align)."""
        stud = getattr(u, "stud_status", None)
        if stud and (stud.get("active") or u.phase in ("align", "insert") or u.env.t - stud.get("t", -9.) < HOLD_S + .1):
            return stud.get("text", "")
        if u.phase in ("align", "insert"):
            # 대기 위치(120 mm)부터 34 mm까지 남은 휠–허브 거리(2026-12-01 사용자): 로봇 자세 + 그리퍼 안 휠(레이저) + 허브 설계값으로
            # 어림(est.), 레이저가 파일럿을 찾은 뒤에는 그 측정으로 고친 값(laser, side_insert.laser_search의 gap_corr)
            gap = None
            try:
                Rh, oh = u.hub_pose()
                p = np.asarray(oG, float) + np.asarray(RG, float) @ np.asarray(getattr(u, "wheel_pG", np.zeros(3)), float)
                gap = (float((p - oh) @ Rh[:, 2]) + float(getattr(u, "gap_corr", 0.) or 0.)) * 1000.
            except Exception:
                pass
            if gap is None:
                return "Hub ahead: stud check at 34 mm\n(D405 through the bolt holes)"
            src = "laser" if getattr(u, "gap_corr", None) is not None else "est."
            return "Hub gap %.0f mm (%s)\nstud check at %.0f mm" % (max(gap, 0.), src, APPROACH_MM)
        # 집기(2026-12-01 사용자): 집는 각도가 아니라 '제대로 집는지'가 중요 → 그리퍼 중심과 D405가 잰 타이어 중심의 수평 어긋남
        ow = getattr(u, "ow_pick", None)
        if u.phase == "wait_tire" or ow is None or oG is None:
            return "Measuring tire (D405)" if ow is None else "Tire center found (D405)"
        off = float(np.hypot(*(np.asarray(oG, float) - np.asarray(ow, float))[:2])) * 1000.
        if off <= PICK_CENTER_MM or u.phase != "approach":
            return "Pick: gripper on tire center %.1f mm\nPICK READY (done <= %.0f mm)" % (off, PICK_CENTER_MM)
        return "Pick: gripper to tire center %.0f mm\n(done <= %.0f mm)" % (off, PICK_CENTER_MM)

    def _laser_text(self, side, u, beam):
        """레이저 확대 창 글자: 레이저가 잰 값만(정답 아님). 정렬 = 그리퍼 안 휠 측정 변화와 완료 기준(side_align.laser_align),
        허브 앞 = 레이저가 잰 휠–허브 반경 어긋남(relative_align), 끼우는 중 = 남은 이동량(로봇 엔코더)."""
        st = getattr(u, "laser_status", None) or {}
        rel = st.get("rel_mm")
        mm = float(rel) if rel is not None else float(st.get("change_mm") or 0.)
        crit = "done: >= %d passes and change <= %.2f mm (max %d)" % (st.get("passes", 2), st.get("stable_mm", .02),
                                                                 st.get("max", 5))
        ch = st.get("change_mm")
        prog = "pass %d" % st.get("it", 0) + ("" if ch is None else ", change %.3f mm" % ch)
        if beam:
            return "Laser: wheel in gripper\n%s\n%s" % (prog, crit)
        head = "Laser: aligned  COMPLETE (%s)" % prog
        if rel is not None:
            head += "\nHub (laser): offset %.3f mm, tilt %.2f mrad, gap %.1f mm\n(pilot clearance %.2f mm)" % (
                mm, st.get("tilt_mrad", 0.), st.get("hub_gap_mm", 0.), PILOT_CLEAR_MM)
        if u.phase == "insert":
            left = getattr(u, "ins_left_mm", None)
            return head + ("\nInserting" if left is None else "\nInserting, travel left %.1f mm" % left)
        return head + "\nMOUNTED"

    # ---- 레이저 확대 카메라: 그리퍼 앞·위에서 허브 앞 틈과 레이저 부채꼴을 내려다본다(단독 시험 'Hub back'과 같은 자리)
    ZOOM_G = (.50, .25, .35, 0., -.02, .09)        # 눈 x,y,z, 볼 곳 x,y,z (그리퍼 프레임 G, m)

    def zoom_path(self, label):
        return f"/World/MountCams/LaserZoom{label}"

    def _zoom_camera(self, label):
        from pxr import Gf, UsdGeom

        cam = UsdGeom.Camera.Define(self.stage, self.zoom_path(label))
        cam.CreateFocalLengthAttr(30.)                     # 확대(단독 Hub back은 24 mm)
        cam.CreateClippingRangeAttr(Gf.Vec2f(.02, 20.))
        xf = UsdGeom.Xformable(cam)
        xf.ClearXformOpOrder()
        return xf.AddTransformOp()

    def _follow_zoom(self, side, RG, oG):
        from pxr import Gf

        RG, oG = np.asarray(RG, float), np.asarray(oG, float)
        last = self.zoom_last.get(side)
        if same_pose(last, RG, oG):
            return
        self.zoom_last[side] = (RG.copy(), oG.copy())
        eye, tgt = oG + RG @ np.array(self.ZOOM_G[:3]), oG + RG @ np.array(self.ZOOM_G[3:])
        fwd = (tgt - eye) / np.linalg.norm(tgt - eye)
        x = np.cross(fwd, [0., 0., 1.])
        x /= np.linalg.norm(x)
        y = np.cross(x, fwd)
        m = Gf.Matrix4d(1.)
        m.SetRotateOnly(Gf.Matrix3d(*np.column_stack((x, y, -fwd)).T.ravel()))
        m.SetTranslateOnly(Gf.Vec3d(*eye))
        self.zoom_ops[side].Set(m)

    def _window(self, key, title, path, on, text=""):
        if not self.gui:
            return
        if not window("%s:%s" % key, title, path, on, text):
            self.gui = False

    def close(self):
        close_windows()


def _app_size():
    try:
        import omni.appwindow
        w = omni.appwindow.get_default_app_window()
        return w.get_width(), w.get_height()
    except Exception:
        return 1920, 1080


def grid():
    """Separate layout for the outlet inspection monitor in the editor."""
    app_w, app_h = _app_size()
    width, height = 540, 360
    x = app_w - width - 4                   # 카메라 창과 패널을 오른쪽 한 열에 세로로 쌓는다(2026-12-03)
    return x, x, app_h - 2 * height - 68, width, height


def _panel_size(app_w):
    width = min(290, int(app_w * .19))
    height = min(215, int(width * .8))
    return width, height


# ---- 창(모듈 수준): 실행 중에는 MountSensors가, 녹화 재생(isaac/replay.py)에서는 Player가 같은 함수로 띄운다
UI = {}                                     # key → 창 상태 및 선택적 JPEG: 녹화기가 매 프레임 읽는다
_WINDOWS = {}
_IMAGE_WINDOWS = {}
_WARM = {}                                  # key → 렌더를 켠 시각(창을 보이기 전 데우는 중)
WARM_S = .6                                 # 렌더를 켠 뒤 창을 보이기까지(실제 s): 첫 검은·회색 프레임을 가린다


def arrange_windows():
    """Pack only active panels from the right edge, two per column."""
    active = sorted(key for key, state in UI.items() if state["on"])
    app_w, app_h = _app_size()
    width, height = _panel_size(app_w)
    bottom = 4 if os.environ.get("CN7_CAPTURE_VIEW") == "1" else 36
    for index, key in enumerate(active):
        item = _WINDOWS.get(key) or _IMAGE_WINDOWS.get(key)
        if item is None:
            continue
        column, slot = divmod(index, 2)
        row = min(2, len(active) - 2 * column) - slot - 1
        win = item[0]
        win.position_x = app_w - width - 4 - column * (width + 6)
        win.position_y = app_h - height - bottom - row * (height + 6)
        win.width, win.height = width, height


def window(key, title, path, on, text=""):
    """센서가 켜진 동안만 창을 보이고 렌더한다(글자 수치 겹쳐 표시). 꺼지면 창을 숨기고 렌더를 멈춘다. 실패하면 False."""
    previous = UI.get(key, {})
    UI[key] = dict(title=title, path=path, on=bool(on), text=text if on else previous.get("text", ""))
    item = _WINDOWS.get(key)
    if item is None:
        if not on:
            return True
        try:
            import omni.ui as ui
            from omni.kit.viewport.utility import create_viewport_window
            flags = ui.WINDOW_FLAGS_NO_SCROLLBAR
            if os.environ.get("CN7_CAPTURE_VIEW") == "1":
                flags |= ui.WINDOW_FLAGS_NO_TITLE_BAR | ui.WINDOW_FLAGS_NO_DOCKING
            width, height = _panel_size(_app_size()[0])
            win = create_viewport_window(title, width=width, height=height, camera_path=path, flags=flags)
            if os.environ.get("CN7_CAPTURE_VIEW") == "1":
                from capture_view import hide_viewport_controls

                hide_viewport_controls(win)
            with win.get_frame("cn7_value"):
                with ui.VStack():
                    ui.Spacer()                                     # 글자는 오른쪽 아래(위는 뷰포트 도구 막대)
                    label = ui.Label("", height=0, alignment=ui.Alignment.RIGHT_BOTTOM, word_wrap=True,
                                     style={"font_size": 12, "color": 0xFF40FF40, "margin": 4})
        except Exception as error:
            UI.pop(key, None)
            carb.log_warn("[CellGraph] 센서 창 실패: %s" % error)
            return False
        win.visible = False                                 # 아래에서 렌더를 데운 뒤 보인다
        item = _WINDOWS[key] = (win, label)
    win, label = item
    if on and label.text != text:
        label.text = text
    vp = getattr(win, "viewport_api", None)
    if not on:
        _WARM.pop(key, None)
        win.visible = False
        if vp is not None and vp.updates_enabled:
            vp.updates_enabled = False
    elif not win.visible:
        # 2026-12-02 사용자: 'Wrist RGB R'을 켤 때마다 화면이 이상해짐. 앱 화면을 찍어 보니 렌더를 다시 켠 첫 프레임이
        # 검거나(FPS 0) 회색으로 나왔고, 다시 뜬 창이 옛 자리(다른 창 위)에 겹쳤다. 그래서 렌더를 먼저 켜고 WARM_S 뒤에
        # 정해진 자리에 보인다. 뷰포트 해상도는 창 크기로 줄인다(기본 1280×720을 렌더해 메인 화면 FPS를 깎았다).
        import time
        now = time.monotonic()
        t0 = _WARM.setdefault(key, now)
        if vp is not None and not vp.updates_enabled:
            vp.updates_enabled = True
        if vp is not None and now == t0:                    # 해상도는 데우기 시작 때 한 번만(매 틱 넣으면 렌더 버퍼를 다시 잡음)
            try:
                vp.resolution = _panel_size(_app_size()[0])
            except Exception:
                pass
        if now - t0 >= WARM_S:
            _WARM.pop(key, None)
            win.visible = True
    if bool(on) != previous.get("on", False):
        arrange_windows()
    return True


def image_window(key, title, on, text="", image=None):
    """Show a captured RGB frame without starting a second camera renderer."""
    item = _IMAGE_WINDOWS.get(key)
    was_on = UI.get(key, {}).get("on", False)
    if on:
        import cv2
        import omni.ui as ui

        if item is None:
            width, height = _panel_size(_app_size()[0])
            flags = ui.WINDOW_FLAGS_NO_DOCKING | ui.WINDOW_FLAGS_NO_SCROLLBAR
            if os.environ.get("CN7_CAPTURE_VIEW") == "1":
                flags |= ui.WINDOW_FLAGS_NO_TITLE_BAR | ui.WINDOW_FLAGS_NO_MOVE | ui.WINDOW_FLAGS_NO_RESIZE
            win = ui.Window(title, width=width, height=height, visible=False, flags=flags)
            provider = ui.ByteImageProvider()
            with win.frame:
                with ui.VStack(spacing=4, style={"margin": 6}):
                    ui.ImageWithProvider(provider, fill_policy=ui.IwpFillPolicy.IWP_PRESERVE_ASPECT_FIT)
                    label = ui.Label("", height=19, style={"font_size": 14})
            item = _IMAGE_WINDOWS[key] = (win, provider, label, None)
        win, provider, label, previous = item
        if image is not previous:
            bgr = cv2.imdecode(np.frombuffer(image, dtype=np.uint8), cv2.IMREAD_COLOR)
            rgba = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGBA)
            size = [rgba.shape[1], rgba.shape[0]]
            try:
                provider.set_data_array(rgba, size)
            except AttributeError:
                provider.set_bytes_data(rgba.ravel().tolist(), size)
            _IMAGE_WINDOWS[key] = (win, provider, label, image)
        if label.text != text:
            label.text = text
        win.visible = True
    elif item is not None:
        item[0].visible = False
    UI[key] = dict(title=title, kind="image", on=bool(on), text=text, image=image if on else None)
    if bool(on) != was_on:
        arrange_windows()


def close_windows():
    for win, *_ in (*_WINDOWS.values(), *_IMAGE_WINDOWS.values()):
        try:
            win.destroy()
        except Exception:
            pass
    _WINDOWS.clear()
    _IMAGE_WINDOWS.clear()
    _WARM.clear()
    UI.clear()
