"""배출구 타이어 판별 ROS2 노드. ROS2 Jazzy가 있는 PC(관제 또는 Isaac)에서 돌리고 이미지에 답한다.

받는 것
    /tire_inspection/image  sensor_msgs/Image, frame_id="car1/FL#0@3" (타이어 + 장 번호), 512x512 모델 입력
    /tire_inspection/event  std_msgs/String JSON, {"event": "inspect_end", "tire_id": ..., "frames": n}
보내는 것
    /tire_inspection/verdict std_msgs/String JSON (contract.verdict_json + frames, ng_frames, frame)

한 타이어의 장을 모아 두었다가 inspect_end가 오거나 --idle-s 동안 새 장이 없으면 판정한다.
NG인 장이 --min-ng(기본 2) 이상이면 NG다. 보낸 장이 그보다 적으면 그 장 수가 기준이다(1장이면 그 1장).

백엔드
    stub      모델 없이 시험. --reject-ids로 지정한 타이어(예: car1/FL#0)는 모든 장이 NG, --reject-prob는 장마다 확률
    anomalib  anomalib가 내보낸 Torch 모델(model.pt). 점수가 --threshold 이상이거나 모델 라벨이 이상이면 그 장은 NG
    yolo      ultralytics 검출 모델(best.pt, train_yolo.py). 신뢰도 --conf 이상 결함 박스가 있으면 그 장은 NG,
              점수는 가장 높은 박스의 신뢰도, 종류(kind)와 박스는 그 박스에서 바로 낸다

실행: services/vision/tire_judge/README.md "판별 노드 (관제 PC)"
"""

from __future__ import annotations
import os

import argparse
import json
import random
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from services.vision.tire_judge.contract import (EVENT_TOPIC, IMAGE_TOPIC, VERDICT_TOPIC,  # noqa: E402
                                              parse_frame_id)
from services.vision.tire_judge.view import MAP_FOCAL, match_focal, model_input  # noqa: E402,F401


def _first(value):
    """텐서(GPU 포함)·배열·숫자에서 첫 값."""
    if hasattr(value, "detach"):
        value = value.detach().cpu().numpy()
    return np.ravel(np.asarray(value))[0]


def anomaly_box(amap, mask=None, rel=0.6):
    """이상 맵(HxW) -> 문제 부분 박스 [x0, y0, x1, y1] (0~1, 모델 입력 512x512 기준). 없으면 None.

    pred_mask가 있으면 그것을, 없으면 맵 최솟값~최댓값의 rel 이상인 픽셀을 쓴다. 가장 센 점이 든 덩어리만 감싼다.
    """
    amap = np.squeeze(np.asarray(amap, dtype=np.float32))
    if amap.ndim != 2 or amap.size == 0:
        return None
    hot = None if mask is None else np.squeeze(np.asarray(mask)).astype(bool)
    if hot is None or hot.shape != amap.shape or not hot.any():
        lo, hi = float(amap.min()), float(amap.max())
        if hi - lo < 1e-6:
            return None
        hot = amap >= lo + rel * (hi - lo)
    peak = np.unravel_index(int(np.argmax(np.where(hot, amap, -np.inf))), amap.shape)
    try:
        from scipy import ndimage
        labels, _ = ndimage.label(hot)
        hot = labels == labels[peak]
    except ImportError:
        pass
    ys, xs = np.nonzero(hot)
    h, w = amap.shape
    return [float(xs.min()) / w, float(ys.min()) / h, float(xs.max() + 1) / w, float(ys.max() + 1) / h]


class StubJudge:
    name = "stub"
    last_box = None

    def __init__(self, reject_ids=(), reject_prob=0.0, seed=0):
        self.reject_ids = set(reject_ids)
        self.reject_prob = reject_prob
        self.rng = random.Random(seed)

    def __call__(self, tid, rgb):
        bad = tid in self.reject_ids or self.rng.random() < self.reject_prob
        return (not bad), (1.0 if bad else 0.0)


class AnomalibJudge:
    name = "anomalib"

    def __init__(self, model_path, threshold=None, src_focal=MAP_FOCAL):
        from anomalib.deploy import TorchInferencer

        self.inferencer = TorchInferencer(path=model_path)
        self.threshold = threshold
        self.src_focal = src_focal
        parents = Path(model_path).resolve().parents      # <bench>/<model>/export/weights/torch/model.pt
        self.name = f"anomalib:{parents[3].name if len(parents) > 3 else Path(model_path).stem}"
        self.last_box = None        # 방금 본 장의 문제 부분 박스(anomaly_box)

    def __call__(self, tid, rgb):
        import torch

        x = torch.from_numpy(model_input(rgb, self.src_focal)).permute(2, 0, 1).float() / 255.0
        pred = self.inferencer.predict(x)
        score = float(_first(getattr(pred, "pred_score", 0.0)))
        self.last_box = None
        amap = getattr(pred, "anomaly_map", None)
        if amap is not None:
            mask = getattr(pred, "pred_mask", None)
            to_np = lambda v: v.detach().cpu().numpy() if hasattr(v, "detach") else v   # noqa: E731
            self.last_box = anomaly_box(to_np(amap), None if mask is None else to_np(mask))
        if self.threshold is not None:
            return score < self.threshold, score
        return not bool(int(_first(getattr(pred, "pred_label", 0)))), score


class YoloJudge:
    """결함 검출 YOLO/RT-DETR. 박스가 있으면 NG, 종류는 모델 클래스(train_yolo.CLASSES)."""

    def __init__(self, model_path, conf=0.25, src_focal=MAP_FOCAL, device=None):
        from ultralytics import YOLO

        self.model = YOLO(str(model_path))
        self.conf = conf
        self.src_focal = src_focal
        self.device = device
        parents = Path(model_path).resolve().parents      # <runs>/<name>/weights/best.pt
        self.name = f"yolo:{parents[1].name if len(parents) > 1 else Path(model_path).stem}"
        self.last_box = None
        self.last_kind = None       # (종류, 신뢰도)

    def detect(self, rgb):
        """512 모델 입력 -> [(신뢰도, 종류, [x0,y0,x1,y1] 0~1)] 신뢰도 내림차순."""
        img = np.ascontiguousarray(model_input(rgb, self.src_focal)[..., ::-1])    # ultralytics numpy 입력은 BGR
        r = self.model.predict(img, conf=self.conf, imgsz=640, verbose=False, device=self.device)[0]
        out = []
        for xyxy, c, k in zip(r.boxes.xyxyn.tolist(), r.boxes.conf.tolist(), r.boxes.cls.tolist()):
            out.append((float(c), r.names[int(k)], [float(v) for v in xyxy]))
        return sorted(out, key=lambda d: -d[0])

    def __call__(self, tid, rgb):
        dets = self.detect(rgb)
        if not dets:
            self.last_box = self.last_kind = None
            return True, 0.0
        conf, kind, box = dets[0]
        self.last_box, self.last_kind = box, (kind, round(conf, 3))
        return False, conf


@dataclass
class FrameVote:
    """한 타이어의 장별 판정을 모아 최종 판정을 낸다."""

    min_ng: int = 2
    idle_s: float = 1.5
    tires: dict = field(default_factory=dict)      # tid -> {"frames": {idx: (ok, score)}, "boxes": {idx: box}, ...}
    boxes: dict = field(default_factory=dict)      # finish 뒤에 남는 tid -> 최고 점수 장의 문제 부분 박스
    done: dict = field(default_factory=dict)       # 구간을 나가기 전에 불량을 먼저 낸 tid -> 시각(남은 장·end 무시용)

    def add(self, tid, index, ok, score, now, stamp=0.0, box=None):
        t = self.tires.setdefault(tid, {"frames": {}, "boxes": {}, "last": now, "stamp": stamp})
        t["frames"][index] = (bool(ok), float(score))
        if box is not None:
            t["boxes"][index] = box
        t["last"] = now

    def idle(self, now):
        return [tid for tid, t in self.tires.items() if now - t["last"] >= self.idle_s]

    def ng_reached(self, tid):
        """NG 장이 min_ng장 이상 쌓였다: 남은 장을 기다리지 않고 바로 불량으로 낼 수 있다(2026-12-03).
        정상은 끝까지 봐야 알 수 있어 해당 없음."""
        t = self.tires.get(tid)
        return bool(t) and sum(1 for ok, _ in t["frames"].values() if not ok) >= self.min_ng

    def mark_done(self, tid, now):
        self.done[tid] = now

    def is_done(self, tid):
        return tid in self.done

    def prune(self, now, keep_s=30.):
        for tid in [t for t, at in self.done.items() if now - at >= keep_s]:
            del self.done[tid]

    def finish(self, tid):
        """(ok, max_score, frames, ng_frames, best_index, stamp). 모은 장이 없으면 None."""
        t = self.tires.pop(tid, None)
        if not t or not t["frames"]:
            return None
        frames = t["frames"]
        ng = sum(1 for ok, _ in frames.values() if not ok)
        need = min(self.min_ng, len(frames))
        best = max(frames, key=lambda i: frames[i][1])
        self.boxes[tid] = t.get("boxes", {}).get(best)
        return ng < need, frames[best][1], len(frames), ng, best, t["stamp"]


def verdict_payload(tid, result, model, box=None, kind=None):
    """box: 불량일 때 최고 점수 장(frame)의 문제 부분 [x0, y0, x1, y1] (0~1). 정상이면 싣지 않는다."""
    ok, score, n, ng, best, stamp = result
    data = {"tire_id": tid, "ok": bool(ok), "score": float(score), "model": model, "stamp": float(stamp),
            "frames": n, "ng_frames": ng, "frame": best}
    if box is not None and not ok:
        data["box"] = [round(float(v), 4) for v in box]
    if kind is not None and not ok:
        data["kind"], data["kind_conf"] = kind      # inspection/kind.py: 박스 부분의 불량 종류
    return json.dumps(data, ensure_ascii=False)


def image_to_rgb(msg) -> np.ndarray:
    data = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    channels = 4 if msg.encoding in ("rgba8", "bgra8") else 3
    img = data.reshape(msg.height, msg.step)[:, :msg.width * channels].reshape(msg.height, msg.width, channels)
    if msg.encoding.startswith("bgr"):
        img = img[..., [2, 1, 0]]
    return img[..., :3]


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--backend", choices=("stub", "anomalib", "yolo"), default="stub")
    p.add_argument("--model", type=Path, help="anomalib Torch 모델(model.pt) 또는 YOLO best.pt")
    p.add_argument("--conf", type=float, default=0.25, help="yolo: 이 신뢰도 이상 박스만 결함")
    p.add_argument("--threshold", type=float, default=None, help="이 점수 이상이면 그 장은 불량(없으면 모델 라벨)")
    p.add_argument("--src-focal", type=float, default=MAP_FOCAL,
                   help="원본 영상을 보낸 카메라 초점거리(mm). 512x512 모델 입력이 오면 쓰지 않는다")
    p.add_argument("--min-ng", type=int, default=2, help="이 장 수 이상 NG면 타이어 NG")
    p.add_argument("--idle-s", type=float, default=1.5, help="inspect_end가 없어도 이만큼 새 장이 없으면 판정")
    p.add_argument("--kind-bank", type=Path, default=None,
                   help="불량 종류 예시 은행(inspection/kind.py build). 주면 NG 판정에 kind를 싣는다")
    p.add_argument("--reject-ids", default="", help="stub: 쉼표로 구분한 불량 tire_id")
    p.add_argument("--reject-prob", type=float, default=0.0, help="stub: 장마다 무작위 불량 확률")
    args = p.parse_args(argv)

    if args.backend == "anomalib":
        if not args.model:
            p.error("--backend anomalib에는 --model이 필요하다")
        judge = AnomalibJudge(args.model, args.threshold, args.src_focal)
    elif args.backend == "yolo":
        if not args.model:
            p.error("--backend yolo에는 --model(best.pt)이 필요하다")
        judge = YoloJudge(args.model, args.conf, args.src_focal)
    else:
        judge = StubJudge([v.strip() for v in args.reject_ids.split(",") if v.strip()], args.reject_prob)
    vote = FrameVote(args.min_ng, args.idle_s)
    lock = threading.Lock()
    kinds = None
    if args.kind_bank:
        from .kind import KindClassifier
        kinds = KindClassifier(args.kind_bank)
    best_img = {}       # tid -> (점수, 512 영상, 박스): 가장 이상한 장으로 종류를 정한다
    best_kind = {}      # tid -> (점수, (종류, 신뢰도)): YOLO처럼 판별기가 종류를 직접 내는 경우

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image
    from std_msgs.msg import String

    os.environ.setdefault("ROS_DOMAIN_ID", os.environ.get("CN7_ROS_DOMAIN", "103"))   # 기본 운영 도메인 103
    rclpy.init()
    node = rclpy.create_node("tire_judge")
    qos = QoSProfile(depth=30, reliability=ReliabilityPolicy.RELIABLE)
    pub = node.create_publisher(String, VERDICT_TOPIC, 10)
    log = node.get_logger()

    def publish(tid):
        with lock:
            result = vote.finish(tid)
            box = vote.boxes.pop(tid, None)
            best = best_img.pop(tid, None)
            direct = best_kind.pop(tid, None)
        if result is None:
            return
        kind = direct[1] if direct and not result[0] else None
        if kinds is not None and not result[0] and best is not None and best[2]:
            try:
                kind = kinds.predict(best[1], best[2])
            except Exception as error:
                log.warn(f"{tid}: 종류 판별 실패 {error}")
        pub.publish(String(data=verdict_payload(tid, result, judge.name, box, kind)))
        ok, score, n, ng, best, _ = result
        log.info(f"{tid}: {'OK' if ok else 'NG'} (NG {ng}/{n}장, 최고 {score:.3f} @{best})")

    def on_image(msg):
        tid, index = parse_frame_id(msg.header.frame_id)
        if vote.is_done(tid):
            return          # 이미 불량을 낸 타이어의 남은 장: 추론하지 않는다
        t0 = time.perf_counter()
        rgb = image_to_rgb(msg)
        ok, score = judge(tid, rgb)
        box = getattr(judge, "last_box", None)
        own_kind = getattr(judge, "last_kind", None)
        if own_kind and not ok and score > best_kind.get(tid, (-1,))[0]:
            with lock:
                best_kind[tid] = (score, own_kind)
        if kinds is not None and not ok and box and score > best_img.get(tid, (-1,))[0]:
            best_img[tid] = (score, model_input(rgb, args.src_focal), box)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        with lock:
            vote.add(tid, index, ok, score, time.monotonic(), stamp, box)
            early = vote.ng_reached(tid)
        if early:           # NG가 min_ng장 쌓였다: 타이어가 구간을 나가기를 기다리지 않고 바로 불량 판정
            publish(tid)
            with lock:
                vote.mark_done(tid, time.monotonic())
        log.debug(f"{tid}@{index}: {'OK' if ok else 'NG'} {score:.3f} ({1000 * (time.perf_counter() - t0):.0f} ms)")

    def on_event(msg):
        try:
            e = json.loads(msg.data)
        except ValueError:
            return
        if e.get("event") == "inspect_end":
            if vote.is_done(e["tire_id"]):
                return      # 이미 조기에 불량을 냈다(중복 판정 방지)
            publish(e["tire_id"])

    def on_timer():
        with lock:
            vote.prune(time.monotonic())
            due = vote.idle(time.monotonic())
        for tid in due:
            publish(tid)

    node.create_subscription(Image, IMAGE_TOPIC, on_image, qos)
    node.create_subscription(String, EVENT_TOPIC, on_event, qos)
    node.create_timer(0.2, on_timer)
    log.info(f"tire_judge ready ({judge.name}, NG {args.min_ng}장 이상): {IMAGE_TOPIC} -> {VERDICT_TOPIC}")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # pm2 stop(SIGINT)·재부팅·kill(SIGTERM)
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
