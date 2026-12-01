"""통합 셀 장착 로봇 센서 보이기(2026-12-01): 레이저 프로파일러 2대·D405 손목 카메라 외형과 손목 RGB 확인 창.

측정은 하지 않는다(통합 셀은 티칭 + 레이저 잡음 모델, cn7_common/mount/control_base). 외형은 그리퍼 PhysX 자세를 따라가고,
센서가 켜지는 구간에만 빔·화면을 보인다:
    카메라  타이어를 기다리며 집으러 내려가기까지(phase wait_tire·approach·descend) + 꺼진 뒤 HOLD_S → 'Wrist RGB' 창
            (2026-12-01: approach만 켜니 너무 짧게 켜졌다 꺼졌다)
    레이저  정렬(phase "align") → 빨간 부채꼴 빔
외형 코드는 단독 벤치와 같다(wheel_mount_sim/vision: laser_profiler.LaserProfiler, gripper_camera.D405Rig). 물리 없음.
"""
import os
import sys

import carb
import numpy as np

_VISION = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
                       "wheel_mount_sim", "vision")
CAMERA_PHASES = ("wait_tire", "approach", "descend")
HOLD_S = 1.5                                # 카메라 구간이 끝난 뒤에도 창을 더 보이는 시간(물리 s)
LASER_PHASES = ("align",)
EVERY = 4                                   # 물리 스텝 몇 번에 한 번 옮길지(240 Hz → 60 Hz)
TITLE = {"Left": "Wrist RGB 왼쪽", "Right": "Wrist RGB 오른쪽"}


class MountSensors:
    def __init__(self, stage, units, gui):
        if _VISION not in sys.path:
            sys.path.insert(0, _VISION)
        from gripper_camera import D405Rig
        from laser_profiler import LaserProfiler
        self.units = units                  # {"L"/"R": MountSide}
        self.rigs = {}
        for side, u in units.items():
            cam = D405Rig(stage, f"/World/MountCams/Wrist{u.label}")
            laser = LaserProfiler(stage, u.label, np.random.default_rng(0))
            self.rigs[side] = (cam, laser)
        self.gui, self.windows, self.n, self.cam_until = gui, {}, 0, {}
        carb.log_warn("[CellGraph] 장착 센서 외형 %s (카메라 켜질 때만 RGB 창)" % sorted(self.rigs))

    def step(self):
        self.n += 1
        if self.n % EVERY:
            return
        for side, u in self.units.items():
            cam, laser = self.rigs[side]
            try:
                RG, oG = u.grip_frame()
            except Exception:
                continue
            cam.follow(RG, oG)
            laser.follow(RG, oG, beam_on=u.phase in LASER_PHASES)
            t = u.env.t
            if u.phase in CAMERA_PHASES:
                self.cam_until[side] = t + HOLD_S
            self._window(side, u.label, cam.path, t <= self.cam_until.get(side, -1.))

    def _window(self, side, label, path, on):
        """카메라가 켜진 동안만 창을 보이고 렌더한다. 꺼지면 창을 숨기고 렌더를 멈춘다."""
        if not self.gui:
            return
        win = self.windows.get(side)
        if win is None:
            if not on:
                return
            try:
                from omni.kit.viewport.utility import create_viewport_window
                win = create_viewport_window(TITLE.get(label, "Wrist RGB " + label), width=320, height=200,
                                             position_x=40 if label == "Left" else 380, position_y=40,
                                             camera_path=path)
            except Exception as error:
                carb.log_warn("[CellGraph] 손목 RGB 창 실패: %s" % error)
                self.gui = False
                return
            self.windows[side] = win
        if bool(win.visible) != on:
            win.visible = on
            vp = getattr(win, "viewport_api", None)
            if vp is not None:
                vp.updates_enabled = on

    def close(self):
        for win in self.windows.values():
            try:
                win.destroy()
            except Exception:
                pass
        self.windows = {}
