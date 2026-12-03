"""통합 셀 체결 로봇의 손목 D455 비전 체결 — 단독 시험(wheel_fasten_sim/vision_session.py)과 같은 관측·합의.

체결 컨트롤러(FastenController)가 SETTLE에서 접근 경로를 만들기 직전에 이 칸이 넘겨받는다:
    OBSERVE_MOVE  공칭 허브(B 도킹, LAYOUT) 앞 관측 자세로 이동(손목 D455 광축 = 체결 축, 위상 0°)
    CAPTURE       RGB-D 프레임을 매 READ_PERIOD마다 읽어 estimate → 3프레임 합의(observation_consensus)
    (합의 실패)   허브 중심으로 관측 자세를 옮겨 다시(최대 MAX_OBSERVATION_RETRIES)
합의되면 vision.start_fastening이 task.vision_target을 넣고 APPROACH로 넘긴다. 이후 체결 제어는 그 목표로 한다.

단독 시험과 다른 점: 셀 런타임은 물리 스텝 콜백 안이라 rep.orchestrator.step(앱 갱신)을 부를 수 없다.
렌더 제품·애니테이터를 붙여 두고 GUI가 그린 프레임을 스텝마다 읽는다(렌더하지 않는 실행에서는 FRAME_WAIT_S 뒤 실패).
카메라 자세는 PhysX link_6 자세에서 읽는다(Fabric에서 USD 자세가 낡을 수 있다).
맵의 체결 로봇 link_6 아래 손목 카메라(UsdGeom.Camera)를 찾아 쓴다. 없으면 그 체결은 fail:vision.
CN7_FASTEN_VISION=0이면 끄고 예전처럼 장면 참값으로 체결한다.
"""
import json
import os
from datetime import datetime

import carb
import numpy as np

ENABLED = os.environ.get("CN7_FASTEN_VISION", "1") == "1"
SETTLE_S = .3            # 컨트롤러 SETTLE 대기(.35 s에 접근 경로를 만든다)보다 먼저 넘겨받는다
ARRIVE_WAIT_S = .5       # 관측 자세 도착 뒤 렌더가 따라오는 시간
READ_PERIOD_S = .1       # 프레임 읽기 간격
FRAME_WAIT_S = 5.        # 유효 RGB-D 프레임을 기다리는 최대 시간
FAIL_DIR = os.path.expanduser("~/cn7_vision_fail")   # 최종 합의 실패 때 시도별 RGB-D 프레임·진단을 남기는 곳
WORLD_UP = np.array([0., 0., 1.])
_CAMERA = {"owner": None}   # 촬영은 한 로봇씩: 두 렌더 제품이 겹친 채 한쪽을 지우면 다른 쪽 프레임이 끊겼다
                             # (2026-12-01 FR 합의 직후 FL 'no RGB-D frame')


def author_wrist_camera(stage, robot, side, scene_dir):
    """장면을 만들 때(물리 전) 체결 로봇 손목에 D455와 브래킷을 단다 — 단독 시험 setup_observation과 같은 배치
    (광축 = 체결 축, 렌즈가 관측 자세에서 스터드 중심 0.26 m 앞). D455 참조는 장면 폴더 기준 상대 경로로 쓴다."""
    from types import SimpleNamespace
    from pxr import Sdf
    from cn7_common import fasten  # noqa: F401  ("fastening" 모듈 등록)
    from wheel_fasten_sim import vision_session

    def prim(path):
        p = stage.GetPrimAtPath(path)
        if not p:
            raise RuntimeError("missing " + path)
        return p
    shim = SimpleNamespace(stage=stage, prim=prim, flange=robot + "/link_6", tcp=robot + "/link_6/TCP",
                           side=side, corner="FL" if side > 0 else "FR", root="/World")
    camera, _, _ = vision_session.setup_observation(shim)
    body = stage.GetPrimAtPath(robot + "/link_6/WristD455Mount/D455")
    rel = os.path.relpath(str(vision_session.CAMERA_ASSET), scene_dir)
    body.GetReferences().SetReferences([Sdf.Reference(rel, "/D455")])
    if not stage.GetPrimAtPath(camera):
        raise RuntimeError("D455 ColorOptics 없음: %s" % camera)


def pending_elapsed(pending):
    """요청부터 응답 확인까지 벽시계 s(전송+계산)."""
    import time
    return time.monotonic() - pending.sent


def find_camera(task):
    """체결 로봇 link_6 아래 손목 RGB 카메라(UsdGeom.Camera) 경로. 이름에 Color가 있는 것을 먼저 고른다.
    맵에 손목 카메라가 항상 있다(2026-12-01). 없으면 체결을 실패로 끝낸다(참값으로 넘어가지 않음)."""
    from pxr import Usd, UsdGeom
    cams = [p for p in Usd.PrimRange(task.prim(task.flange), Usd.TraverseInstanceProxies()) if p.IsA(UsdGeom.Camera)]
    if not cams:
        raise RuntimeError("no wrist camera under " + task.flange)
    cams.sort(key=lambda p: "color" not in p.GetName().lower())
    return str(cams[0].GetPath())


def wrist_boxes(task, camera):
    """경로 계획이 손목 카메라·브래킷을 피하도록 플랜지 기준 상자: 카메라를 품은 link_6의 자식과 이름에
    D455·Camera·Bracket이 든 link_6 자식(단독 setup_observation의 카메라·브래킷 상자와 같은 뜻)."""
    import re
    from pxr import Usd, UsdGeom
    flange = task.prim(task.flange)
    top = task.prim(camera)
    while top.GetParent() != flange:
        top = top.GetParent()
    parts = {str(top.GetPath())} | {str(c.GetPath()) for c in flange.GetChildren()
                                    if re.search(r"(?i)d455|camera|bracket", c.GetName())}
    bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    boxes = []
    for path in sorted(parts):
        box = bbox.ComputeRelativeBound(task.prim(path), flange).ComputeAlignedRange()
        if not box.IsEmpty():
            boxes.append((np.array(box.GetMidpoint()), np.array(box.GetSize()) / 2))
    return tuple(boxes)


def observation_pose(task, camera):
    """그 바퀴(task.corner) 공칭 허브 앞 관측 플랜지 자세: 렌즈가 스터드 중심에서 DEFAULT_OBSERVATION_DISTANCE
    바깥, 위상 0°. 렌즈 위치는 맵에 달린 카메라에서 읽는다(단독 시험은 이 자리에 맞춰 카메라를 단다).
    실제 차·허브 자세는 쓰지 않는다."""
    from pxr import Gf, UsdGeom
    from fastening import phase_zero_rotation
    from cn7_common.cell.fitment import WHEELBASE, half_track
    from cn7_common.cell.layout import LAYOUT
    from wheel_fasten_sim.config import DEFAULT_OBSERVATION_DISTANCE, HUB_TO_STUD_CENTER

    cache = UsdGeom.XformCache()
    flange = task.prim(task.flange)
    tcp = cache.ComputeRelativeTransform(task.prim(task.tcp), flange)[0]
    lens = cache.ComputeRelativeTransform(task.prim(camera), flange)[0]
    axis = lens.TransformDir(Gf.Vec3d(0., 0., -1.)).GetNormalized()
    entry = tcp.TransformDir(Gf.Vec3d(0., 0., 1.)).GetNormalized()
    if Gf.Dot(axis, entry) < np.cos(np.deg2rad(1.)):
        raise RuntimeError("wrist camera optical axis is %.1f deg off the fastening axis"
                           % np.degrees(np.arccos(np.clip(Gf.Dot(axis, entry), -1., 1.))))
    rotation = phase_zero_rotation(task.side)
    outward = np.array([0., float(task.side), 0.])
    axle_x = WHEELBASE / 2 if task.corner.startswith("F") else -WHEELBASE / 2
    hub = np.array([LAYOUT.dock_x + axle_x, task.side * half_track(axle_x), LAYOUT.work_hub_z])
    lens_world = hub + outward * (HUB_TO_STUD_CENTER[2] + DEFAULT_OBSERVATION_DISTANCE)
    return lens_world - rotation @ np.array(lens.ExtractTranslation()), rotation


def observation_pose_hub(task):
    """진단용 공칭 허브 중심(B 도킹, LAYOUT)과 바깥 방향."""
    from cn7_common.cell.fitment import WHEELBASE, half_track
    from cn7_common.cell.layout import LAYOUT
    axle_x = WHEELBASE / 2 if task.corner.startswith("F") else -WHEELBASE / 2
    return (np.array([LAYOUT.dock_x + axle_x, task.side * half_track(axle_x), LAYOUT.work_hub_z]),
            np.array([0., float(task.side), 0.]))


class VisionFasten:
    """한 체결 로봇의 관측 단계. plant._fasten_tick이 컨트롤러 대신 매 스텝 step(dt)를 부른다."""

    def __init__(self, controller, dt, gui=False):
        self.f = controller
        self.dt = dt
        self.state = "IDLE"
        self.time = 0.
        self.product = None
        self.annotators = []
        self.trace = {}
        self.kept = []
        self.pending = None     # 비전 노드에 보낸 프레임(cn7_common.vision_service), 응답 오면 _apply
        self.view = None
        if gui and ENABLED:
            from .fasten_view import FastenView

            self.view = FastenView()

    @staticmethod
    def wants(f):
        """컨트롤러가 SETTLE에서 참값으로 접근 경로를 만들려는 참인가."""
        # 처음 체결(leave_home)도 PARK를 거치지 않고 HOME(수평·위상 0°)에서 바로 관측 자세로 간다(단독 시험과 같음):
        # 접힌 PARK에서는 손목 카메라 상자가 링크·차 상자와 겹쳐 경로 끝점이 막혔다(2026-12-01 FL·FR fail:vision)
        return (ENABLED and f.operation == "fasten" and f.state == "SETTLE"
                and f.task.vision_target is None and f.elapsed >= SETTLE_S)

    @property
    def active(self):
        return self.state not in ("IDLE",)

    # ---- 시작·끝 ----
    def begin(self):
        self.trace = {"corner": self.f.task.corner, "status": "observing", "attempts": []}
        self.kept.clear()
        from types import SimpleNamespace
        from pxr import UsdGeom
        f, task = self.f, self.f.task
        self.camera = find_camera(task)
        task.wrist_boxes = wrist_boxes(task, self.camera)   # 재장전 뒤 새 FastenTask에도 넣는다
        self.position, self.rotation = observation_pose(task, self.camera)
        self.attempt, self.correction, self.samples, self.pending = 1, None, [], None
        base = task.get_world_pose(task.robot + "/base_link", UsdGeom.XformCache())
        robot = SimpleNamespace(base=base)
        # 재장전 뒤(매거진 쪽 자세)에서는 지금 가지의 IK가 없을 수 있다 → 체결 접근처럼 다른 가지도 허용(2026-12-01 RL·RR)
        goal = f.solve(robot, self.position, self.rotation, fallback=True)
        if not np.all(np.isfinite(goal) & (goal >= f.arm.lower) & (goal <= f.arm.upper)):
            raise RuntimeError("observation IK exceeds joint limits")
        try:
            motion = f.plan_motion(robot, goal)
        except RuntimeError as error:
            raise RuntimeError("%s (start %s, goal %s, q %s deg)" % (
                error, self._clear(robot, f.q), self._clear(robot, goal),
                np.round(np.degrees(f.q), 1).tolist())) from error
        f.leave_home = False                            # HOME에서 바로 관측(HOME_EXIT·PARK 생략)
        f.queue_motion(motion)
        self.enter("OBSERVE_MOVE")
        carb.log_warn("[CellGraph] 체결 %s 비전 관측 자세로 이동" % task.corner)

    def _clear(self, robot, q):
        """진단: 그 자세 하나가 경로 계획의 충돌 검사를 통과하는가(plan_motion을 같은 자세로 불러 본다)."""
        try:
            self.f.plan_motion(robot, q, start=q, allow_detour=False)
            return "clear"
        except RuntimeError:
            return "blocked"

    def enter(self, state):
        self.state, self.time = state, 0.

    def fail(self, message):
        self.release()
        f = self.f
        self.trace.update(failure=message, failure_stage=self.state)
        if self.trace.get("status") != "agreed":
            self.trace["status"] = "failed"
            self._dump()
        f.speed(np.zeros(5))
        f.message = "VISION: " + message
        f.enter("FAILED")
        self.state = "IDLE"
        carb.log_error("[CellGraph] 체결 %s 비전 실패: %s" % (f.task.corner, message))

    def release(self):
        if self.product is not None:
            for annotator in self.annotators:
                try:
                    annotator.detach([self.product.path])
                except Exception:
                    pass
            try:
                self.product.destroy()
            except Exception:
                pass
        self.product, self.annotators = None, []
        self.pending = None
        if _CAMERA["owner"] is self:
            _CAMERA["owner"] = None

    # ---- 매 스텝 ----
    def step(self, dt):
        try:
            self._step(dt)
        except Exception as error:                     # 비전 오류는 체결 실패로 보고한다(설비 전체는 멈추지 않음)
            import traceback
            traceback.print_exc()
            self.fail(str(error))

    def _step(self, dt):
        from wheel_fasten_sim.config import MAX_OBSERVATION_FRAMES, MIN_AGREEING_FRAMES
        f = self.f
        self.time += dt
        if self.state == "OBSERVE_MOVE":
            if self.time > f.config.motion_timeout:
                raise RuntimeError("observation motion timeout")
            if f.move(dt):
                self.enter("WAIT_CAMERA")
            return
        if self.state == "WAIT_CAMERA":
            owner = _CAMERA["owner"]
            if owner not in (None, self) and owner.state == "CAPTURE":   # Stop으로 버려진 칸은 무시
                if self.time > f.config.motion_timeout:
                    raise RuntimeError("camera busy with the other robot")
                return
            self.enter("CAPTURE")
            self.frames, self.centers, self.last_read, self.last_seen = 0, [], -1., None
            self.log = []
            self.attempt_trace = {
                "attempt": self.attempt, "correction": self.correction, "frames": [],
                "consensus": {"full_frames": 0, "required_frames": MIN_AGREEING_FRAMES,
                              "reason": "FULL 프레임 부족", "agreed": False},
            }
            self.trace["attempts"].append(self.attempt_trace)
            self._attach()                                  # 안에서 release가 소유를 비우므로 붙인 뒤에 잡는다
            _CAMERA["owner"] = self
            return
        if self.state != "CAPTURE":
            return
        if self.pending is not None:                    # 보낸 프레임의 계산 결과를 기다린다(로봇은 관측 자세 그대로)
            if not self.pending.done():
                return
            pending, self.pending = self.pending, None
            target = self._apply(pending)
            self.last_read = self.time                  # 다음 프레임은 응답을 받은 뒤 READ_PERIOD
        else:
            if self.time < ARRIVE_WAIT_S or self.time - self.last_read < READ_PERIOD_S:
                return
            self.last_read = self.time
            frame = self._read()
            if frame is None:
                if self.time > ARRIVE_WAIT_S + FRAME_WAIT_S:
                    raise RuntimeError("no RGB-D frame from %s (last %s)" % (self.camera, self.last_seen))
                return
            self.frames += 1
            self.pending = self._estimate(*frame)
            return
        if target is not None:
            self.trace["status"] = "agreed"
            self.release()
            if os.environ.get("CN7_VISION_SAVE_RECOVERED") == "1":
                used = self.attempt_trace["consensus"]["used_frames"]
                if any(row["recovered_studs"] for row in self.attempt_trace["frames"] if row["frame"] in used):
                    self._dump("vision_recovered")
            self.kept.clear()
            carb.log_warn("[CellGraph] 체결 %s 비전 시도 %d 합의: 프레임 %s, 판정 %s"
                          % (f.task.corner, self.attempt, self.log, self.attempt_trace["consensus"]))
            from wheel_fasten_sim.vision import start_fastening
            turn = start_fastening(f, target)
            f.metrics["vision"] = {"attempts": self.attempt, "frames": self.frames, "selected_turn_deg": turn,
                                   "hub_xyz_m": target[0].xyz.tolist(), "correction": self.correction}
            self.state = "IDLE"
            hub, _ = observation_pose_hub(f.task)
            carb.log_warn("[CellGraph] 체결 %s 비전 합의(시도 %d, 프레임 %d) → APPROACH, 허브 공칭 대비 %s mm"
                          % (f.task.corner, self.attempt, self.frames,
                             np.round((target[0].xyz - hub) * 1000, 1).tolist()))
        elif self.frames >= MAX_OBSERVATION_FRAMES:
            self._recenter()

    def _dump(self, category="vision_fail"):
        """모든 관측 프레임과 카메라 자세를 진단용으로 남긴다."""
        kept = self.kept
        if not kept:
            return
        try:
            out_dir = os.environ.get("CN7_OUT_DIR")
            dump_dir = os.path.join(out_dir, category) if out_dir else FAIL_DIR
            os.makedirs(dump_dir, exist_ok=True)
            timestamp = datetime.now().strftime("%m%d_%H%M%S_%f")
            path = os.path.join(dump_dir, f"{timestamp}_{self.f.task.corner}.npz")
            np.savez_compressed(path, attempt=np.array([x[0] for x in kept]), rgb=np.stack([x[1] for x in kept]),
                                depth=np.stack([x[2] for x in kept]), k=kept[0][3],
                                log=np.array([x[4] for x in kept]),
                                optical_to_world_rotation=np.stack([x[5] for x in kept]),
                                lens_world_xyz_m=np.stack([x[6] for x in kept]),
                                trace_json=np.array(json.dumps(self.trace, ensure_ascii=False)))
            self.trace["rgbd_dump"] = path
            carb.log_warn("[CellGraph] 체결 %s 비전 프레임 저장: %s" % (self.f.task.corner, path))
        except Exception as error:
            self.trace["rgbd_dump_error"] = str(error)
            carb.log_warn("[CellGraph] 비전 프레임 저장 못 함: %s" % error)
        kept.clear()

    # ---- 카메라 ----
    def _attach(self):
        import omni.replicator.core as rep
        from wheel_fasten_sim.config import VISION_RESOLUTION
        self.release()
        self.product = rep.create.render_product(self.camera, VISION_RESOLUTION, force_new=True)
        for name in ("rgb", "distance_to_image_plane"):
            annotator = rep.AnnotatorRegistry.get_annotator(name)
            annotator.attach([self.product.path])
            self.annotators.append(annotator)

    def _read(self):
        from pxr import UsdGeom
        from wheel_fasten_sim.config import VISION_RESOLUTION
        width, height = VISION_RESOLUTION
        rgb = np.asarray(self.annotators[0].get_data())
        depth = np.asarray(self.annotators[1].get_data(), dtype=np.float32)
        self.last_seen = {"rgb": [str(rgb.dtype), list(rgb.shape)], "depth": list(depth.shape),
                          "depth_valid": int(np.count_nonzero(np.isfinite(depth) & (depth > 0)))}
        if (rgb.dtype != np.uint8 or rgb.shape not in ((height, width, 3), (height, width, 4))
                or depth.shape not in ((height, width), (height, width, 1))
                or not np.any(np.isfinite(depth) & (depth > 0))):
            return None
        task = self.f.task
        path = self.camera
        camera = UsdGeom.Camera.Get(task.stage, path)
        lens = task.get_world_pose(path, UsdGeom.XformCache())      # link_6 PhysX 자세 기준
        rotation = lens.rotation @ np.diag([1., -1., -1.])          # USD 카메라(-Z 시선) → 광학 좌표(+Z 시선)
        from wheel_fasten_sim.vision_geometry import camera_intrinsics
        k = camera_intrinsics(width, height, camera.GetFocalLengthAttr().Get(),
                              camera.GetHorizontalApertureAttr().Get())
        return rgb[..., :3], depth.reshape(height, width), k, rotation, lens.xyz

    def _estimate(self, rgb, depth, k, rotation, xyz):
        """프레임을 비전 서비스로 보낸다(통합 모드: 인식 PC 노드, CN7_VISION_REMOTE=0: 여기서 같은 함수). 결과는 _apply."""
        from cn7_common.vision_service import client
        self.kept.append((self.attempt, rgb.copy(), depth.copy(), k, None, rotation, xyz))
        self.k, self.optical_rotation = k, rotation
        f = self.f
        arrays = {"rgb": rgb, "depth": depth, "k": k, "rotation": rotation, "xyz": xyz}
        if self.samples:
            arrays.update(samples_idx=np.array([i for i, _, _ in self.samples]),
                          samples_pts=np.stack([p for _, p, _ in self.samples]),
                          samples_rot=np.stack([r for _, _, r in self.samples]))
        meta = {"time_ns": int(self.time * 1e9), "frame": self.frames,
                "limits": [f.config.entry_error, f.config.axis_error_deg, f.config.pattern_error_deg]}
        if self.view is not None:
            meta["display"] = True
        pending = client.call("fasten_frame", arrays, meta, robot="fasten_%s" % f.task.corner)
        pending.frame, pending.capture_s = self.frames, round(self.time, 4)
        return pending

    def _apply(self, pending):
        """비전 결과 → 프레임 기록·허브 중심·표본, 합의되면 (허브 Pose, 스터드 끝) 반환."""
        from fastening import Pose
        out = pending.value()
        rec = out["record"]
        if self.view is not None and self.kept:
            try:
                self.view.show(self.f.task.corner, self.kept[-1][1], out)
            except Exception as error:
                carb.log_warn(f"[CellGraph] D455 체결 창 표시 실패: {error}")
                self.view.hide()
                self.view = None
        frame_record = {
            "frame": pending.frame, "quality": rec["quality"], "initial_studs": rec["initial_studs"],
            "recovered_studs": rec["recovered_studs"], "matched_studs": rec["matched_studs"],
            "capture_s": pending.capture_s, "processing_ms": rec["processing_ms"],
            "failure_reason": rec["failure_reason"], "diagnostics": rec["diagnostics"],
            "remote_ms": None if pending.rid is None else round((pending_elapsed(pending)) * 1000, 1),
        }
        self.attempt_trace["frames"].append(frame_record)
        counts = f"초기 {rec['initial_studs']}, 복구 {rec['recovered_studs']}"
        reason = rec["failure_reason"] or rec["diagnostics"]
        self.log.append(f"{rec['quality']}/{rec['detected']}/{counts} · {str(reason)[:60]}")
        if self.kept:
            last = self.kept[-1]
            self.kept[-1] = last[:4] + (self.log[-1],) + last[5:]
        if out["center"] is not None:
            self.centers.append(np.asarray(out["center"], float))
        if out["sample"] is None:
            return None
        self.samples.append((pending.frame, np.asarray(out["sample"]["pts"], float),
                             np.asarray(out["sample"]["rot"], float)))
        self.attempt_trace["consensus"] = out["consensus"]
        t = out["target"]
        if t is None:
            return None
        return Pose(np.asarray(t["hub_xyz"], float), np.asarray(t["hub_rot"], float)), np.asarray(t["tips"], float)

    def _recenter(self):
        """합의 실패: 허브 중심이 믿을 만하면 관측 자세를 카메라 평면에서 옮겨 다시 찍는다(단독 시험과 같은 규칙)."""
        from types import SimpleNamespace
        from pxr import UsdGeom
        from wheel_fasten_sim.config import MAX_OBSERVATION_RETRIES, OBSERVATION_MAX_SHIFT_M, OBSERVATION_MIN_SHIFT_M
        from wheel_fasten_sim.vision import observation_center
        self.release()
        carb.log_warn("[CellGraph] 체결 %s 비전 시도 %d 합의 실패: 프레임 %s, 중심 %d개, 판정 %s"
                      % (self.f.task.corner, self.attempt, self.log, len(self.centers),
                         self.attempt_trace["consensus"]))
        if self.attempt > MAX_OBSERVATION_RETRIES:
            raise RuntimeError("RGB-D agreement failed after %d attempts" % self.attempt)
        centering = observation_center(self.centers, self.k, self.optical_rotation)
        if centering is None:
            raise RuntimeError("RGB-D agreement failed and hub center is unreliable")
        shift = np.array(centering["world_shift_m"])
        axis = self.rotation[:, 2]
        shift -= (shift @ axis) * axis
        distance = np.linalg.norm(shift)
        if distance >= OBSERVATION_MIN_SHIFT_M:
            shift *= min(1., OBSERVATION_MAX_SHIFT_M / distance)
            self.position = self.position + shift
        else:
            shift[:] = 0.
        self.correction = {"center_error_px": centering["center_error_px"],
                           "shift_xz_mm": (1000 * shift[[0, 2]]).tolist()}
        self.attempt += 1
        self.samples = []
        f, task = self.f, self.f.task
        robot = SimpleNamespace(base=task.get_world_pose(task.robot + "/base_link", UsdGeom.XformCache()))
        f.queue_motion(f.plan_motion(robot, f.solve(robot, self.position, self.rotation, fallback=True),
                                    allow_detour=False))
        self.enter("OBSERVE_MOVE")
        carb.log_warn("[CellGraph] 체결 %s 비전 재관측 %d (보정 %s mm)"
                      % (task.corner, self.attempt, self.correction["shift_xz_mm"]))
