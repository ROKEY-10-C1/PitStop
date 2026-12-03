"""장착 그리퍼 손목 카메라(D405 모델, 2026-11-30): 집기 전 위 자세에서 벨트 위 타이어를 찍어 WHEEL_MODE로 잰다.

Isaac 안에서만 쓴다(통합 셀은 D405Rig 외형·확인 창만, 측정 GripperCamera는 env.wrist가 있을 때). 단독 실행기는 물리 몸체의 USD 자세를 갱신하지 않으므로(Fabric)
카메라를 그리퍼 자식으로 붙이지 않고, 찍는 순간 그리퍼 PhysX 자세 × 장착 오프셋으로 카메라 자세를 정한 뒤 물리를 진행하지 않고
렌더한다. 촬영 방식(NEW_FRAME에서 rgb·depth 함께 읽기)은 visual_pose_sim/main.py의 CameraCapture와 같다.

카메라(D405 공개 사양): 깊이 FOV 87°×58°, 848×480, 측정 7–50 cm. 장착 위치는 그리퍼 프레임 G 기준 MOUNT_OFFSET(그리퍼 몸체
아래면 옆, 아래(−z_G)를 봄)이고 실제 브래킷이 정해지면 바꾼다.
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

# D405 최대 깊이 해상도. 848×480에서 올림(2026-11-30: 체결 쪽 비전에서 영상 1.5배로 오차가 절반이 됐다)
WIDTH, HEIGHT = (int(v) for v in os.environ.get("MOUNT_CAM_RES", "1280,720").split(","))
HFOV_DEG = 87.
FOCAL_MM = 1.88                      # 렌즈 초점거리(값 자체는 화각만 맞으면 무관)
# 그리퍼 프레임 G(원점 = 잡은 휠 중심, z_G = 휠 축 바깥) 기준 카메라 위치(m). 그리퍼 몸체 아래면 높이(BODY_FRONT ≈ 0.153)에서
# 몸체 옆으로 비켜 단다(손가락 3개를 피해). 실제 브래킷 치수가 나오면 바꾼다.
# 그리퍼 몸체(541×164×129 mm, 아래면 z_G 0.153, y_G −0.137~0.027) 옆면(+y) 바깥. 예전 (0.09, −0.05, 0.155)는 몸체 안에
# 묻혀 안 보였다(2026-11-30)
MOUNT_OFFSET = np.array([float(v) for v in os.environ.get("MOUNT_CAM_OFFSET", "0.09,0.050,0.150").split(",")])


def intrinsics():
    f = WIDTH / 2 / math.tan(math.radians(HFOV_DEG) / 2)
    # 주점은 (W−1)/2, (H−1)/2: OpenCV는 픽셀 중심을 정수 좌표로 본다. W/2로 두면 0.5 px 어긋나 0.3 m에서 0.34 mm가
    # 같은 방향으로 쏠렸다(2026-11-30 첫 렌더 측정 −0.34/−0.34 mm. visual_pose_sim/main.py도 width/2를 쓴다)
    return np.array([[f, 0., (WIDTH - 1) / 2], [0., f, (HEIGHT - 1) / 2], [0., 0., 1.]])


# USD 카메라(x 오른쪽, y 위, −z 앞) → 광학(x 오른쪽, y 아래, z 앞)
USD_FROM_OPTICAL = np.diag([1., -1., -1.])


class D405Rig:
    """손목 카메라 prim + 보이기 전용 D405 외형(물리 없음). 렌더 제품은 만들지 않는다(통합 셀은 외형·확인 창만,
    단독 벤치의 GripperCamera는 이 위에 렌더 제품을 얹어 찍는다)."""

    def __init__(self, stage, path):
        from pxr import Gf, UsdGeom
        self.path = path
        cam = UsdGeom.Camera.Define(stage, path)
        aperture = 2 * FOCAL_MM * math.tan(math.radians(HFOV_DEG) / 2)
        cam.CreateFocalLengthAttr(FOCAL_MM)
        cam.CreateHorizontalApertureAttr(aperture)
        cam.CreateVerticalApertureAttr(aperture * HEIGHT / WIDTH)
        cam.CreateClippingRangeAttr(Gf.Vec2f(.05, 5.))
        xf = UsdGeom.Xformable(cam)
        xf.ClearXformOpOrder()
        self.op = xf.AddTransformOp()
        # 보이기 전용 D405 외형(공개 치수 42×42×23 mm, 렌즈 면이 카메라 앞(−z)): 물리 없음
        root = UsdGeom.Xform.Define(stage, path + "_Body")
        root.ClearXformOpOrder()
        self.body_op = root.AddTransformOp()
        shell = UsdGeom.Cube.Define(stage, path + "_Body/Shell")
        shell.CreateSizeAttr(1.)
        shell.AddScaleOp().Set(Gf.Vec3f(.042, .042, .023))
        shell.CreateDisplayColorAttr([Gf.Vec3f(.16, .16, .17)])   # D405: 어두운 회색 알루미늄 몸체
        face = UsdGeom.Cube.Define(stage, path + "_Body/Face")
        face.CreateSizeAttr(1.)
        face.AddTranslateOp().Set(Gf.Vec3d(0., 0., -.0117))
        face.AddScaleOp().Set(Gf.Vec3f(.040, .040, .001))          # 앞면 검은 유리(거의 전면)
        face.CreateDisplayColorAttr([Gf.Vec3f(.01, .01, .012)])
        for k, x in enumerate((-.009, .009)):                       # 스테레오 렌즈 두 개
            lens = UsdGeom.Cylinder.Define(stage, path + f"_Body/Lens_{k}")
            lens.CreateRadiusAttr(.0045)
            lens.CreateHeightAttr(.002)
            lens.CreateAxisAttr("Z")
            lens.AddTranslateOp().Set(Gf.Vec3d(x, 0., -.0125))
            lens.CreateDisplayColorAttr([Gf.Vec3f(.12, .14, .20)])   # 스테레오 이미저 2개, 기준선 18 mm

    def follow(self, RG, oG):
        """그리퍼 프레임 G에 맞춰 카메라·외형을 옮긴다. 반환 카메라 World (R, p)."""
        from pxr import Gf
        R, p = np.asarray(RG, float), np.asarray(oG, float) + np.asarray(RG, float) @ MOUNT_OFFSET
        m = Gf.Matrix4d(1.)
        m.SetRotateOnly(Gf.Matrix3d(*R.T.ravel()))        # USD 행 벡터 규약
        m.SetTranslateOnly(Gf.Vec3d(*p))
        self.op.Set(m)
        # 외형: 렌즈 면이 카메라 위치, 몸체 중심은 뒤(+z_cam)로 13 mm(렌즈가 카메라 자체 시야를 가리지 않게)
        b = Gf.Matrix4d(m)
        b.SetTranslateOnly(Gf.Vec3d(*(p + R @ np.array([0., 0., .013]))))
        self.body_op.Set(b)
        return R, p


class GripperCamera:
    """손목 D405 모델: 그리퍼에 고정된 렌더 카메라(RGB-D 1280×720). 찍는 순간에만 켜고(power), 렌더된 실제 영상을
    측정 함수(WHEEL_MODE 휠 측정, stud_phase 스터드 위상)에 넘긴다."""
    def __init__(self, app, stage, label):
        import omni.replicator.core as rep
        import omni.usd
        from pxr import Gf, UsdGeom
        self.app, self.stage = app, stage
        self.path = f"/World/MountCams/Wrist{label}"
        self.rig = D405Rig(stage, self.path)
        self.op, self.body_op = self.rig.op, self.rig.body_op
        self.k = intrinsics()
        self.sync = None                   # 찍기 전에 부를 함수(단독 벤치: env.sync_proxies)
        self.inspect = None
        if os.environ.get("MOUNT_CAM_INSPECT", "0") == "1":
            # 임시 확인용 카메라: 손목 카메라를 그리퍼 옆 위에서 비춘다
            self.inspect = UsdGeom.Camera.Define(stage, self.path + "_Inspect")
            self.inspect.CreateFocalLengthAttr(18.)
            self.inspect.CreateClippingRangeAttr(Gf.Vec2f(.02, 20.))
            ixf = UsdGeom.Xformable(self.inspect)
            ixf.ClearXformOpOrder()
            self.inspect_op = ixf.AddTransformOp()
        self.product = rep.create.render_product(self.path, (WIDTH, HEIGHT), force_new=True)
        self.capture = _Capture(omni.usd.get_context(), self.product, rep)
        for _ in range(2 if app is not None else 0):       # 통합 셀(OmniGraph 안)은 app 없이 만든다
            app.update()
        self.shots = 0                     # 찍은 횟수(GUI 창이 찍은 직후에만 잠깐 갱신하는 데 씀)
        self.power(False)
        self._light, self._light_on = None, None

    def illum(self, on):
        """허브 앞 조명(2026-12-01, 보기용): 카메라 바로 앞 숨긴 작은 구 조명(화면에 안 찍힘, 앞 35° 원뿔). 볼트 구멍 너머 스터드
        끝이 손목 RGB 창에서 눈으로도 보이게 한다. 실제 셀이면 카메라 옆 LED 링 조명에 해당. 스터드 위상 측정은 깊이만 써서
        영향이 없고, 타이어 집기(WHEEL_MODE, RGB)에는 끈다(허브 앞에서만 켬). 세기: MOUNT_STUD_LIGHT(기본 1e5)."""
        on = bool(on)
        if on == self._light_on:
            return
        from pxr import Gf, Sdf, UsdGeom, UsdLux
        if self._light is None:
            if not on:
                self._light_on = on
                return
            L = UsdLux.SphereLight.Define(self.stage, self.path + "/StudLight")
            L.CreateRadiusAttr(.01)
            L.CreateIntensityAttr(float(os.environ.get("MOUNT_STUD_LIGHT", "1e5")))
            L.CreateColorAttr(Gf.Vec3f(1., 1., 1.))
            sh = UsdLux.ShapingAPI.Apply(L.GetPrim())
            sh.CreateShapingConeAngleAttr(35.)
            sh.CreateShapingConeSoftnessAttr(.3)
            L.GetPrim().CreateAttribute("visibleInPrimaryRay", Sdf.ValueTypeNames.Bool).Set(False)
            UsdGeom.Xformable(L).AddTranslateOp().Set(Gf.Vec3d(0., 0., -.012))   # 카메라 앞(−z) 12 mm, 외형 밖
            self._light = L
        img = UsdGeom.Imageable(self._light)
        img.MakeVisible() if on else img.MakeInvisible()
        self._light_on = on

    def power(self, on):
        """센서 켜기/끄기(2026-12-01): 평소에는 끄고 찍는 순간에만 켠다. 꺼 두면 이 렌더 제품(1280×720 RGB-D)을 매 프레임
        렌더하지 않는다. 실제 셀에서도 측정할 때만 스트리밍한다."""
        try:
            self.product.hydra_texture.set_updates_enabled(bool(on))
        except AttributeError:
            pass

    def pose(self, RG, oG):
        """그리퍼 프레임 G의 World 자세 → 카메라 World 자세(USD 카메라 축 = G 축: −z_G = 앞)."""
        return np.asarray(RG, float), np.asarray(oG, float) + np.asarray(RG, float) @ MOUNT_OFFSET

    def follow(self, RG, oG):
        """카메라 자세만 그리퍼에 맞춘다(GUI 손목 화면이 그리퍼를 따라가게). 반환 (R, p)."""
        from pxr import Gf
        R, p = self.rig.follow(RG, oG)
        if self.inspect is not None:
            eye = p + R @ np.array([.32, .30, -.16])            # 그리퍼 아래 옆에서 올려다봄(그리퍼 안쪽·손가락·카메라)
            fwd = p - eye
            fwd /= np.linalg.norm(fwd)
            up = np.array([0., 0., 1.])
            x = np.cross(fwd, up)
            x /= np.linalg.norm(x)
            y = np.cross(x, fwd)
            Ri = np.column_stack((x, y, -fwd))                  # USD 카메라: −z가 앞
            mi = Gf.Matrix4d(1.)
            mi.SetRotateOnly(Gf.Matrix3d(*Ri.T.ravel()))
            mi.SetTranslateOnly(Gf.Vec3d(*eye))
            self.inspect_op.Set(mi)
        return R, p

    def capture_frames(self, RG, oG, hold=None, max_steps=120):
        """비동기 촬영(통합 셀, 2026-12-01): 카메라를 그리퍼 자세에 두고 켠 뒤 물리 스텝을 넘기며(로봇은 hold()로 제자리) 새 렌더
        프레임을 기다린다. OmniGraph 안에서는 렌더를 직접 돌릴 수 없어서다. generator, 반환은 grab()과 같다.
        app이 있으면 그 자리에서 렌더해 찍는다(grab)."""
        if self.app is not None:
            shot = self.grab(RG, oG)
            if hold is not None:
                hold()
            yield
            return shot
        if self.sync is not None:
            self.sync()
        R, p = self.follow(RG, oG)
        cap = self.capture
        self.power(True)
        try:
            for _ in range(3):                             # 켠 직후(예전 자세) 프레임은 버린다
                if hold is not None:
                    hold()
                yield
            cap.frame, cap.requested = None, True
            for _ in range(max_steps):
                if self.sync is not None:
                    self.sync()
                if hold is not None:
                    hold()
                yield
                if not cap.requested:
                    break
            frame = cap.frame
        finally:
            cap.requested = False
            self.power(False)
        self.shots += 1
        if frame is None:
            return None
        _, rgb, depth = frame
        if getattr(rgb, "ndim", 0) != 3 or getattr(depth, "ndim", 0) != 2:
            return None
        return np.asarray(rgb)[..., :3], np.asarray(depth, np.float32), self.k, R, p

    def grab(self, RG, oG):
        """카메라를 그리퍼 자세에 두고(물리 진행 없이) RGB-D 한 장. 반환 (rgb, depth m, K, R_cam, p_cam)."""
        import omni.replicator.core as rep
        if self.sync is not None:
            self.sync()                    # 보이기용 휠·그리퍼 복사본을 지금 PhysX 자세로(화면 없이 돌면 렌더 때만 옮겨져
            #                                카메라 아래 휠이 없었다: 2026-11-30 headless 작업자 전부 '구멍 후보 0')
        R, p = self.follow(RG, oG)
        rgb = depth = None
        self.power(True)
        try:
            frame = self._grab_frames()
        finally:
            self.power(False)
        self.shots += 1
        if frame is None:
            return None
        rgb, depth = frame
        return rgb, depth, self.k, R, p

    def _grab_frames(self):
        import omni.replicator.core as rep
        rgb = depth = None
        # 켠 직후 한 장은 버린다: 주석기에 꺼 두기 전(예전 자세)의 마지막 영상이 남아 있을 수 있다
        rep.orchestrator.step(rt_subframes=2, delta_time=0.0, pause_timeline=False)
        for _ in range(4):
            # 시간 진행 없이 이 렌더 제품을 렌더하고 주석기를 채운다(visual_pose_sim/capture_rgbd.py와 같은 방식).
            # NEW_FRAME 이벤트로 읽으면 단독 벤치에서 빈 배열만 왔다(2026-11-30)
            rep.orchestrator.step(rt_subframes=2, delta_time=0.0, pause_timeline=False)
            rgb, depth = (a.get_data() for a in self.capture.annotators[1:])
            if getattr(rgb, "ndim", 0) == 3 and getattr(depth, "ndim", 0) == 2:
                break
        if getattr(rgb, "ndim", 0) != 3:
            return None
        return np.asarray(rgb)[..., :3], np.asarray(depth, np.float32)

    def figure(self, path, size=(1280, 960)):
        """발표용: 확인용 카메라(MOUNT_CAM_INSPECT) 화면을 PNG로(물리 진행 없이 렌더)."""
        if self.inspect is None:
            return False
        import cv2
        import omni.replicator.core as rep
        if getattr(self, "_fig", None) is None:
            rp = rep.create.render_product(self.path + "_Inspect", size, force_new=True)
            a = rep.AnnotatorRegistry.get_annotator("rgb")
            a.attach([rp.path])
            self._fig = (rp, a)
        if self.sync is not None:
            self.sync()
        rgb = None
        for _ in range(4):
            rep.orchestrator.step(rt_subframes=4, delta_time=0.0, pause_timeline=False)
            rgb = self._fig[1].get_data()
            if getattr(rgb, "ndim", 0) == 3:
                break
        if getattr(rgb, "ndim", 0) != 3:
            return False
        os.makedirs(os.path.dirname(path), exist_ok=True)
        cv2.imwrite(path, np.ascontiguousarray(np.asarray(rgb)[..., 2::-1]))
        return True

    def close(self):
        self.capture.close()
        self.product.destroy()


def measure(cam, RG, oG, save=None):
    """그리퍼 자세에서 찍어 WHEEL_MODE로 잰 World 휠 원점·회전각(°, 72° 주기 대표값)과 PoseResult. 실패면 (None, None, result)."""
    return estimate_shot(cam.grab(RG, oG), save)


def save_shot(shot, save):
    """확인용: 찍은 영상(시야·손가락 가림)을 save_rgb.png·save_depth.png로. 비전 노드로 계산을 보내도 그림은 셀 PC에 남긴다."""
    if shot is None:
        return
    rgb, depth = shot[0], shot[1]
    try:
        import cv2
        os.makedirs(os.path.dirname(save), exist_ok=True)
        cv2.imwrite(save + "_rgb.png", np.ascontiguousarray(np.asarray(rgb)[..., 2::-1]))
        d = np.nan_to_num(np.asarray(depth, np.float32), nan=.6, posinf=.6)
        u8 = (255 * (1 - np.clip((d - .15) / .45, 0, 1))).astype(np.uint8)
        cv2.imwrite(save + "_depth.png", cv2.applyColorMap(u8, cv2.COLORMAP_JET))
    except Exception as error:
        print("WRIST png", error, flush=True)


def estimate_shot(shot, save=None):
    """찍은 RGB-D 한 장(grab/capture_frames 반환) → WHEEL_MODE로 잰 World 휠 원점·회전각(°)과 PoseResult. 실패면 (None, None, result)."""
    from scipy.spatial.transform import Rotation
    from wheel_mode import estimate_wheel, wheel_origin
    if shot is None:
        return None, None, None
    rgb, depth, k, R_cam, p_cam = shot
    if save is not None:
        save_shot(shot, save)
    if getattr(rgb, "ndim", 0) != 3 or getattr(depth, "ndim", 0) != 2:
        return None, None, None
    R = R_cam @ USD_FROM_OPTICAL                       # 광학 → World
    outward = R.T @ np.array([0., 0., 1.])             # 누운 휠 바깥면 = World 위
    res = estimate_wheel(rgb, depth, k, outward=outward)
    if not res.valid:
        return None, None, res
    origin = R @ wheel_origin(res) + p_cam
    x = R @ Rotation.from_quat(res.orientation_quaternion).as_matrix()[:, 0]
    return origin, math.degrees(math.atan2(x[1], x[0])), res


class WristView:
    """GUI 화면(2026-11-30 사용자 요청, 2026-12-01 바꿈): 메인 뷰포트 = 옆모습, 창 'Wrist RGB' = 손목 카메라 뷰포트,
    창 'Hub back' = 그리퍼 뒤에서 허브를 보는 고정 카메라(env.cams 'hub_back_left'). 예전 깊이 창은 로딩이 길고 보는
    효용이 적어 뺐다(측정용 깊이는 GripperCamera가 그대로 읽는다)."""

    def __init__(self, cam, side_camera=None, back_camera=None):
        from omni.kit.viewport.utility import create_viewport_window, get_active_viewport
        self.cam = cam
        if side_camera:
            vp = get_active_viewport()
            if vp is not None:
                vp.camera_path = side_camera
        self.rgb = create_viewport_window("Wrist RGB", width=560, height=340, position_x=1040, position_y=40,
                                          camera_path=cam.path)
        if cam.inspect is not None:
            self.mount_view = create_viewport_window("Wrist mount (임시)", width=420, height=300, position_x=600,
                                                     position_y=40, camera_path=cam.path + "_Inspect")
        self.seen, self.live_left = cam.shots, 0
        self._live(False)
        self.back = None
        if back_camera:
            self.back = create_viewport_window("Hub back", width=560, height=340, position_x=1040, position_y=400,
                                               camera_path=back_camera)

    def capture(self, tag):
        """지금 화면을 그대로 PNG로(메인 옆모습, 확인용 창, 허브 뒤). 새 렌더 제품으로 찍으면 노출이 안 맞아 검게 나왔다."""
        from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
        out = []
        for name, win in (("mount", getattr(self, "mount_view", None)), ("wrist_rgb", self.rgb), ("back", self.back)):
            vp = getattr(win, "viewport_api", None)
            if vp is not None:
                capture_viewport_to_file(vp, f"{tag}_{name}.png")
                out.append(name)
        vp = get_active_viewport()
        if vp is not None:
            capture_viewport_to_file(vp, f"{tag}_side.png")
            out.append("side")
        return out

    # 'Hub back' 카메라는 왼쪽 그리퍼를 따라간다(2026-12-01): 레이저 부채꼴은 휠 안쪽 오목한 곳(패드)까지 들어가 위에서는
    # 타이어에 가렸고, 그리퍼 바로 뒤(바깥 0.55 m)는 로봇 팔 링크에 막혔다. 휠 중심 높이에서는 그리퍼 몸체(y_G −0.137~+0.027,
    # 휠 중심 앞을 가림)에 막혔다. 앞(+x_G 0.50)·위(+0.25)·바깥 0.35 m에서 몸체 윗면 너머로 내려다본다.
    # 눈 x,y,z, 볼 곳 x,y,z (그리퍼 프레임 G, m)
    BACK_G = (.50, .25, .35, 0., -.02, .09)

    def follow_back(self, stage, path, RG, oG):
        from pxr import Gf, UsdGeom
        if not path:
            return
        if not hasattr(self, "_back_op"):
            self._back_op = UsdGeom.Xformable(stage.GetPrimAtPath(path)).GetOrderedXformOps()[0]
        RG, oG = np.asarray(RG, float), np.asarray(oG, float)
        eye, tgt = oG + RG @ np.array(self.BACK_G[:3]), oG + RG @ np.array(self.BACK_G[3:])
        fwd = (tgt - eye) / np.linalg.norm(tgt - eye)
        x = np.cross(fwd, [0., 0., 1.])
        x /= np.linalg.norm(x)
        y = np.cross(x, fwd)
        m = Gf.Matrix4d(1.)
        m.SetRotateOnly(Gf.Matrix3d(*np.column_stack((x, y, -fwd)).T.ravel()))
        m.SetTranslateOnly(Gf.Vec3d(*eye))
        self._back_op.Set(m)

    LIVE_CALLS = 90                          # 찍은 뒤 'Wrist RGB' 창을 갱신하는 호출 수(follow 4스텝마다 → 약 1.5 s)

    def _live(self, on):
        """'Wrist RGB' 창도 센서처럼: 꺼 두면 마지막 화면을 멈춰 보여 주고 렌더하지 않는다."""
        for win in (self.rgb, getattr(self, "mount_view", None)):
            vp = getattr(win, "viewport_api", None)
            if vp is not None:
                vp.updates_enabled = bool(on)

    def update(self):
        if self.cam.shots != self.seen:          # 방금 찍었다 → 잠깐 켠다
            self.seen, self.live_left = self.cam.shots, self.LIVE_CALLS
            self._live(True)
        elif self.live_left:
            self.live_left -= 1
            if not self.live_left:
                self._live(False)


class _Capture:
    """visual_pose_sim/main.py CameraCapture와 같은 방식(ROS 없이)."""

    def __init__(self, context, product, rep):
        import omni.graph.core as og
        import omni.syntheticdata._syntheticdata as syntheticdata
        import omni.usd
        self.og = og.Controller
        self.sdg = syntheticdata.acquire_syntheticdata_interface()
        self.path = product.path
        self.annotators = [rep.AnnotatorRegistry.get_annotator(n)
                           for n in ("ReferenceTime", "rgb", "distance_to_image_plane")]
        for a in self.annotators:
            a.attach([self.path])
        self.graph = self.og.graph("/Render/PostProcess/SDGPipeline")
        self.frame, self.requested = None, False
        self.event = context.get_rendering_event_stream().create_subscription_to_pop_by_type(
            int(omni.usd.StageRenderingEventType.NEW_FRAME), self.on_frame, name="cn7.mount.wrist", order=1000)

    def on_frame(self, event):
        if not self.requested:
            return
        data = self.sdg.parse_rendered_simulation_event(event.payload["product_path_handle"], event.payload["results"])
        if data[0] == self.path:
            self.og.evaluate_sync(graph_id=self.graph)
            ref, rgb, depth = (a.get_data() for a in self.annotators)
            self.frame = ref, rgb, depth
            if ref is not None and getattr(rgb, "size", 0) and getattr(depth, "size", 0):
                self.requested = False

    def read(self, render, tries=6):
        render()                                   # 카메라 자세를 바꾼 뒤 한 장은 버린다
        self.frame, self.requested = None, True
        try:
            for _ in range(tries):
                render()
                if not self.requested:
                    break
            return self.frame
        finally:
            self.requested = False

    def close(self):
        self.event = None
        for a in reversed(self.annotators):
            a.detach([self.path])
