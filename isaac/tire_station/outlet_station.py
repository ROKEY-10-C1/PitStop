"""Isaac 쪽 배출구 검사기: 카메라 촬영 -> ROS2 판별 요청 -> 불량 타이어 숨김 -> 교체 요청.

리플레이·라이브 어느 쪽이든 같은 방법으로 붙인다.

    station = OutletStation(stage, tires=lambda: {"car1/FL#0": "/World/Live/FL/Tire", ...},
                            on_replace=lambda new_tid: ...)
    # 매 물리/렌더 스텝
    station.step(sim_time)

- 타이어 위치는 USD 월드 좌표 x로 읽는다. 촬영 구간은 센서(process.TIRE_OUTLET_MOUTH_X, 카메라 중심) ± INSPECT_HALF다.
- ROS2는 Isaac 내장 rclpy(isaacsim.ros2.bridge)를 쓴다. 판정 수신은 백그라운드 스레드에서 큐에 넣고 step()에서 처리한다.
- 불량이면 타이어 prim을 숨기고, 강체이면 물리도 끈다(차와 벨트에 더 닿지 않게).
- 이미지는 타이어가 촬영 구간에 있는 동안만 hz(기본 10)로 보낸다. 보내는 것은 학습과 같은 모델 입력(512x512,
  view.model_input)이라 네트워크 부담이 작다. 구간을 나가면 inspect_end 이벤트로 장 수를 알린다.
- 리플레이처럼 위치·가시성이 시간 샘플이면 time_code(현재 Usd.TimeCode를 돌려주는 함수)를 준다.
"""

from __future__ import annotations
import os

import json
import queue
import threading

from services.vision.tire_judge.contract import EVENT_TOPIC, IMAGE_TOPIC, VERDICT_TOPIC, OutletInspector, frame_id, parse_verdict
from services.vision.tire_judge import view
from services.vision.tire_judge.view import MAP_FOCAL, model_input

CAMERA_PATH = "/World/TireOutletCam"


VIEW_KEEP = 60     # 한 타이어 10 Hz x 약 1.3 s = 13장, 판정이 늦어도 넉넉히


def outlet_zone():
    """센서(카메라 중심) ± INSPECT_HALF 촬영 구간(x)."""
    from common.cell.process import INSPECT_HALF, TIRE_OUTLET_MOUTH_X
    return TIRE_OUTLET_MOUTH_X - INSPECT_HALF, TIRE_OUTLET_MOUTH_X + INSPECT_HALF


class OutletStation:
    def __init__(self, stage, tires, on_replace=None, *, camera=CAMERA_PATH, resolution=(1920, 1080),
                 timeout_s=3.0, timeout_policy="pass", zone=None, ros=True, time_code=None, hz=10.0, max_frames=0):
        self.stage = stage
        self.tires = tires                  # callable -> {tire_id: prim_path}
        self.on_replace = on_replace
        x0, x1 = zone or outlet_zone()
        self.inspector = OutletInspector(x0, x1, timeout_s, timeout_policy, hz, max_frames)
        self.verdicts = queue.Queue()
        self.events = []                    # (sim_time, kind, tire_id) 기록
        self._camera = camera
        self._resolution = resolution
        self._annotator = None
        # 화면 표시용(monitor.py): 마지막으로 만든 모델 입력 영상과 최근 판정
        self.last_view = None               # (frame_id, 512x512x3 uint8)
        self.view_cache = {}                # frame_id -> 512 영상(최근 64장): 불량 판정의 근거 장에 박스를 그릴 때 쓴다
        self.views = {}                     # frame_id -> 보낸 512 사진(최근 VIEW_KEEP장). 불량 판정에 그 장을 붙인다
        self.verdict_log = []               # 판정 dict(최근 것이 뒤), 최대 20개
        # 학습 데이터 모으기: save_dir/<label_of(tid)>/<frame_id>_<save_tag>.png (512 모델 입력 그대로)
        self.save_dir = None
        self.label_of = lambda tid: "good"
        self.save_tag = "p0"
        self.saved = 0
        self._box_annotator = None          # enable_boxes(): 결함 박스 라벨(YOLO)도 같이 저장
        self._focal = self._camera_focal()
        self._time_code = time_code
        self._cam_xy = self._camera_xy()     # view.CROP == "tire": 타이어 위치를 이 카메라 기준으로 투영
        self._tire_xy = {}                   # tid -> 이번 스텝의 월드 (x, y)
        self._ros = None
        try:
            self._attach_camera()           # 첫 타이어 전에 미리 렌더 제품을 붙인다
        except Exception:
            pass                            # Replicator 없는 환경(시험)
        if ros:
            self._start_ros()

    # ---------------------------------------------------------------- 카메라
    def _camera_focal(self):
        from pxr import UsdGeom

        cam = UsdGeom.Camera(self.stage.GetPrimAtPath(self._camera))
        value = cam.GetFocalLengthAttr().Get() if cam else None
        return float(value) if value else MAP_FOCAL

    def _camera_xy(self):
        from pxr import UsdGeom

        prim = self.stage.GetPrimAtPath(self._camera)
        if not prim or not prim.IsValid():
            return None
        t = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(self._tc()).ExtractTranslation()
        return float(t[0]), float(t[1])

    def _view(self, rgb, tid):
        """모델 입력. CROP="tire"면 타이어 위치 둘레, 아니면(또는 위치를 모르면) 가운데."""
        pos = self._tire_xy.get(tid)
        if view.CROP == "tire" and pos is not None and self._cam_xy is not None:
            return view.tire_view(rgb, self._focal, pos[0] - self._cam_xy[0], pos[1] - self._cam_xy[1])
        return model_input(rgb, self._focal)

    def _attach_camera(self):
        import omni.replicator.core as rep

        self._product = rep.create.render_product(self._camera, self._resolution)
        self._annotator = rep.AnnotatorRegistry.get_annotator("rgb")
        self._annotator.attach([self._product])

    def enable_boxes(self):
        """학습 데이터에 결함 박스 라벨을 붙인다. 결함 prim에 semantics class(종류)가 있어야 한다(replay_station.label_defects).

        저장 구조가 YOLO 형식으로 바뀐다: save_dir/images/<label>/<이름>.png, save_dir/labels/<label>/<이름>.txt
        """
        import omni.replicator.core as rep

        if self._annotator is None:
            self._attach_camera()
        self._box_annotator = rep.AnnotatorRegistry.get_annotator(
            "bounding_box_2d_tight", init_params={"semanticTypes": ["class"]})
        self._box_annotator.attach([self._product])

    def _boxes(self, width, height):
        """이번 장의 결함 박스 [(종류, [x0,y0,x1,y1] 모델 입력 0~1)]. 보이는 픽셀 기준(가려진 부분 제외)."""
        if self._box_annotator is None:
            return []
        from services.vision.tire_judge.view import view_box
        data = self._box_annotator.get_data() or {}
        rows = data.get("data") if isinstance(data, dict) else None
        labels = (data.get("info") or {}).get("idToLabels", {}) if isinstance(data, dict) else {}
        out = []
        for r in ([] if rows is None else rows):
            names = labels.get(str(int(r["semanticId"]))) or labels.get(int(r["semanticId"])) or {}
            kind = names.get("class") if isinstance(names, dict) else None
            if not kind:
                continue
            box = view_box((r["x_min"], r["y_min"], r["x_max"] + 1, r["y_max"] + 1), width, height, self._focal)
            if box:
                out.append((str(kind).split(",")[0], box))
        return out

    def _rgb(self):
        import numpy as np

        if self._annotator is None:
            self._attach_camera()
            return None     # 이번 프레임은 아직 렌더 전
        data = self._annotator.get_data()
        if data is None or getattr(data, "size", 0) == 0:
            return None
        return np.asarray(data)[..., :3]

    # ---------------------------------------------------------------- ROS2
    def _start_ros(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from sensor_msgs.msg import Image
        from std_msgs.msg import String

        if not rclpy.ok():
            os.environ.setdefault("ROS_DOMAIN_ID", os.environ.get("CN7_ROS_DOMAIN", "103"))   # 기본 운영 도메인 103
            rclpy.init()
        node = rclpy.create_node("tire_outlet_station")
        image_pub = node.create_publisher(Image, IMAGE_TOPIC, 30)      # 10 Hz 연속 전송: 3 s 여유
        event_pub = node.create_publisher(String, EVENT_TOPIC, 30)
        node.create_subscription(String, VERDICT_TOPIC, lambda m: self.verdicts.put(m.data), 10)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        self._ros = dict(node=node, image_pub=image_pub, event_pub=event_pub, executor=executor,
                         Image=Image, String=String)

    def _publish_image(self, name, rgb, now, tid=None):
        """name = frame_id(tid, 장 번호). 모델 입력(512x512)으로 만들어 보낸다."""
        if rgb is None:
            return False
        full_h, full_w = rgb.shape[:2]
        rgb = self._view(rgb, tid)
        self.last_view = (name, rgb)
        self.view_cache[name] = rgb
        while len(self.view_cache) > 64:
            self.view_cache.pop(next(iter(self.view_cache)))
        self.views[name] = rgb
        while len(self.views) > VIEW_KEEP:
            self.views.pop(next(iter(self.views)))
        if self.save_dir is not None:
            from pathlib import Path

            from PIL import Image
            tid = name.split("@", 1)[0]
            safe = name.replace("/", "_").replace("#", "_").replace("@", "_")
            label = self.label_of(tid)
            if self._box_annotator is not None:
                from services.vision.tire_judge.train_yolo import CLASSES
                rows = [f"{CLASSES.index(k)} {(b[0] + b[2]) / 2:.6f} {(b[1] + b[3]) / 2:.6f} "
                        f"{b[2] - b[0]:.6f} {b[3] - b[1]:.6f}"
                        for k, b in self._boxes(full_w, full_h) if k in CLASSES]
                lab = Path(self.save_dir) / "labels" / label
                lab.mkdir(parents=True, exist_ok=True)
                (lab / f"{safe}_{self.save_tag}.txt").write_text("\n".join(rows) + ("\n" if rows else ""))
                out = Path(self.save_dir) / "images" / label
            else:
                out = Path(self.save_dir) / label
            out.mkdir(parents=True, exist_ok=True)
            Image.fromarray(rgb).save(out / f"{safe}_{self.save_tag}.png")
            self.saved += 1
        if self._ros is None:
            return False
        msg = self._ros["Image"]()
        msg.header.frame_id = name
        msg.header.stamp.sec = int(now)
        msg.header.stamp.nanosec = int((now - int(now)) * 1e9)
        msg.height, msg.width = int(rgb.shape[0]), int(rgb.shape[1])
        msg.encoding = "rgb8"
        msg.step = msg.width * 3
        msg.data = rgb.astype("uint8").tobytes()
        self._ros["image_pub"].publish(msg)
        return True

    def _event(self, now, kind, tid, **extra):
        self.events.append((now, kind, tid))
        if self._ros is not None:
            body = json.dumps({"stamp": now, "event": kind, "tire_id": tid, **extra}, ensure_ascii=False)
            self._ros["event_pub"].publish(self._ros["String"](data=body))

    # ---------------------------------------------------------------- 장면
    def _tc(self):
        from pxr import Usd
        return self._time_code() if self._time_code else Usd.TimeCode.Default()

    def _world_x(self, path):
        """보이는 타이어의 월드 x. 숨어 있으면(아직 안 나왔거나 이미 뺀 타이어) None."""
        pos = self._world_xy(path)
        return None if pos is None else pos[0]

    def _world_xy(self, path):
        """보이는 타이어의 월드 (x, y). 숨어 있으면 None."""
        from pxr import UsdGeom

        prim = self.stage.GetPrimAtPath(path)
        if not prim or not prim.IsValid():
            return None
        tc = self._tc()
        if UsdGeom.Imageable(prim).ComputeVisibility(tc) == UsdGeom.Tokens.invisible:
            return None
        t = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(tc).ExtractTranslation()
        return float(t[0]), float(t[1])

    def hide(self, path):
        from pxr import UsdGeom, UsdPhysics

        prim = self.stage.GetPrimAtPath(path)
        if not prim or not prim.IsValid():
            return
        attr = UsdGeom.Imageable(prim).GetVisibilityAttr()
        if attr and attr.GetNumTimeSamples() > 0:
            attr.Set(UsdGeom.Tokens.invisible, self._tc())     # 리플레이: 지금부터 숨김(키프레임)
        else:
            UsdGeom.Imageable(prim).MakeInvisible()
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr(False)
        for child in prim.GetChildren():
            if child.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI(child).CreateCollisionEnabledAttr(False)

    # ---------------------------------------------------------------- 매 스텝
    def step(self, now: float):
        paths = self.tires()
        positions = {}
        self._tire_xy = {}
        for tid, path in paths.items():
            pos = self._world_xy(path)
            if pos is not None:
                positions[tid] = pos[0]
                self._tire_xy[tid] = pos
        actions = self.inspector.update(now, positions)
        while not self.verdicts.empty():
            try:
                v = parse_verdict(self.verdicts.get_nowait())
            except (ValueError, json.JSONDecodeError):
                continue
            entry = dict(v, at=now)
            if not v["ok"]:     # 불량: 판별 노드가 고른 장(frame)의 사진을 붙여 패널이 문제 부분을 그린다
                entry["image"] = self.views.get(frame_id(v["tire_id"], int(v.get("frame") or 0)))
            self.verdict_log = (self.verdict_log + [entry])[-20:]
            actions += self.inspector.on_verdict(v["tire_id"], v["ok"])
        rgb = None
        for kind, tid in actions:
            if kind == "frame":
                rgb = self._rgb() if rgb is None else rgb       # 한 스텝에 한 번만 읽는다
                index = self.inspector.frames[tid] - 1
                if self._publish_image(frame_id(tid, index), rgb, now, tid) and index == 0:
                    self._event(now, "inspect", tid)
            elif kind == "end":
                self._event(now, "inspect_end", tid, frames=self.inspector.frames.get(tid, 0))
            elif kind == "reject":
                if tid in paths:
                    self.hide(paths[tid])
                self._event(now, "reject", tid)
            elif kind == "replace":
                self._event(now, "replace", tid)
                if self.on_replace:
                    self.on_replace(tid)
            else:
                self._event(now, kind, tid)
        return actions

    def close(self):
        # 렌더 제품·annotator를 풀지 않으면 다시 켤 때마다 1920x1080 렌더 대상이 쌓여 GPU 메모리가 바닥났다
        # (2026-12-01 10.10.0.2: 남은 VRAM 29 MiB, 카메라 창 FPS 0).
        product = getattr(self, "_product", None)
        for annot in (self._annotator, self._box_annotator):
            if annot is not None and product is not None:
                try:
                    annot.detach([getattr(product, "path", product)])
                except Exception:
                    pass
        self._box_annotator = None
        if product is not None:
            try:
                product.destroy()
            except Exception:
                pass
        self._annotator = self._product = None
        if self._ros is not None:
            self._ros["executor"].shutdown()
            self._ros["node"].destroy_node()
            self._ros = None
