"""배출구 타이어 판별 기록: /tire_inspection/image + /tire_inspection/verdict -> tire_inspections 표 + MinIO 이미지.

이미지는 한 타이어에 여러 장 온다(frame_id "car1/FL#0@3", 센서 구간 10 Hz). 판정이 오면 판정이 고른 장
(verdict의 "frame", 점수가 가장 높은 장)을, 없으면 가운데 장을 그 타이어 이미지로 쓴다. 불량(reject)·시간 초과 이미지는 항상, 정상은 keep_ok 비율만
PNG로 MinIO에 올린다(오검출 확인·재학습용). 이미지 없이 판정만 와도 줄은 남긴다.
ROS·DB·MinIO를 직접 모르게 두고, collector.py가 이어 준다.
"""
from __future__ import annotations

import hashlib
import io
import json
import random
import uuid
from dataclasses import dataclass, field

INSPECTION_COLS = ("inspection_id", "run_id", "tire_id", "vehicle", "station", "attempt", "sim_s", "ok",
                   "decision", "score", "model", "frames", "ng_frames", "frame",
                   "bucket", "object_key", "size_bytes", "sha256")


def split_frame_id(value: str):
    """car1/FL#0@3 -> ("car1/FL#0", 3). 장 번호가 없으면 0."""
    tid, _, index = value.partition("@")
    return tid, int(index) if index.isdigit() else 0


def split_tire_id(tid: str):
    """car1/FL#0 -> (1, "FL", 0). 형식이 다르면 (None, tid, 0)."""
    try:
        car, rest = tid.split("/", 1)
        station, attempt = rest.split("#", 1)
        return int(car.removeprefix("car")), station, int(attempt)
    except (ValueError, AttributeError):
        return None, tid, 0


def object_key(run_id, tid: str) -> str:
    car, station, attempt = split_tire_id(tid)
    name = f"car{car}_{station}_{attempt}" if car is not None else tid.replace("/", "_").replace("#", "_")
    return f"inspection/{run_id or 'norun'}/{name}.png"


def rgb_from_image(msg):
    """sensor_msgs/Image(rgb8/bgr8/rgba8/bgra8) -> HxWx3 uint8."""
    import numpy as np
    channels = 4 if msg.encoding in ("rgba8", "bgra8") else 3
    data = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.step)
    img = data[:, :msg.width * channels].reshape(msg.height, msg.width, channels)
    if msg.encoding.startswith("bgr"):
        img = img[..., [2, 1, 0]]
    return np.ascontiguousarray(img[..., :3])


def encode_png(rgb) -> bytes:
    from PIL import Image
    buf = io.BytesIO()
    Image.fromarray(rgb).save(buf, format="PNG")
    return buf.getvalue()


@dataclass
class InspectionJob:
    values: dict
    png: bytes | None = None

    @property
    def object_key(self):
        return self.values.get("object_key") or self.values["tire_id"]


@dataclass
class InspectionLog:
    """이미지·판정 짝 맞추기. 이미지는 최근 max_images개만 들고 있는다."""

    keep_ok: float = 0.05
    max_images: int = 64          # 들고 있는 타이어 수
    max_frames: int = 40          # 타이어 한 개에 들고 있는 장 수
    rng: random.Random = field(default_factory=random.Random)
    images: dict = field(default_factory=dict)     # tire_id -> {장 번호: rgb(HxWx3 uint8)}

    def on_image(self, name: str, rgb):
        tid, index = split_frame_id(name)
        frames = self.images.pop(tid, {})
        frames[index] = rgb
        while len(frames) > self.max_frames:
            frames.pop(next(iter(frames)))
        self.images[tid] = frames
        while len(self.images) > self.max_images:
            self.images.pop(next(iter(self.images)))

    def _pick(self, tid, index):
        frames = self.images.pop(tid, None)
        if not frames:
            return None, None
        if index not in frames:
            keys = sorted(frames)
            index = keys[len(keys) // 2]
        return frames[index], index

    def on_verdict(self, text: str, run_id, sim_s=None, decision=None) -> InspectionJob:
        v = json.loads(text)
        tid = v["tire_id"]
        ok = bool(v["ok"])
        decision = decision or ("pass" if ok else "reject")
        car, station, attempt = split_tire_id(tid)
        values = dict(inspection_id=str(uuid.uuid4()), run_id=run_id, tire_id=tid, vehicle=car, station=station,
                      attempt=attempt, sim_s=sim_s if sim_s is not None else v.get("stamp"), ok=ok,
                      decision=decision, score=v.get("score"), model=v.get("model") or None,
                      frames=v.get("frames"), ng_frames=v.get("ng_frames"))
        rgb, index = self._pick(tid, v.get("frame"))
        values["frame"] = index
        keep = decision != "pass" or self.rng.random() < self.keep_ok
        png = encode_png(rgb) if (rgb is not None and keep) else None
        if png is not None:
            values.update(object_key=object_key(run_id, tid), size_bytes=len(png),
                          sha256=hashlib.sha256(png).hexdigest())
        return InspectionJob(values, png)

    def on_event(self, text: str, run_id):
        """Isaac 쪽 timeout 이벤트도 판정 줄로 남긴다(모델 응답 없음)."""
        e = json.loads(text)
        if e.get("event") != "timeout":
            return None
        verdict = json.dumps({"tire_id": e["tire_id"], "ok": True, "score": None, "model": "timeout",
                              "stamp": e.get("stamp")})
        return self.on_verdict(verdict, run_id, decision="timeout")


def insert_inspection(conn, values: dict):
    cols = [c for c in INSPECTION_COLS if values.get(c) is not None]
    sql = (f"INSERT INTO tire_inspections ({', '.join(cols)}) VALUES ({', '.join(['%s'] * len(cols))}) "
           "ON CONFLICT (inspection_id) DO NOTHING")
    try:
        with conn.cursor() as cur:
            cur.execute(sql, [values[c] for c in cols])
        conn.commit()
    except Exception:
        conn.rollback()
        raise
