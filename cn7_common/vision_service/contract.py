"""손목 카메라 비전 서비스 계약(2026-12-02): Isaac 셀이 찍은 RGB-D를 보내고, 비전 노드(인식 PC)가 계산해 돌려준다.

요청  /cn7_vision/request  sensor_msgs/CompressedImage, format=FORMAT, data = pack(fn, rid, arrays, meta)
응답  /cn7_vision/result   std_msgs/String JSON {"id", "fn", "ok", "result" | "error", "compute_ms", "node"}

- 찍을 때만 보낸다(연속 스트림 아님). 로봇 이동·재촬영 판단은 Isaac이, 영상 계산은 이 계약의 fn이 맡는다.
- fn은 compute.FUNCTIONS의 이름. 같은 함수를 Isaac 안(REMOTE=False)에서도 그대로 불러 결과가 같다.
- 순수 파이썬+numpy(시퀀서·노드·Isaac 모두 import).
"""
from __future__ import annotations

import io
import json
import os
import zlib

import numpy as np

REQUEST_TOPIC = "/cn7_vision/request"
RESULT_TOPIC = "/cn7_vision/result"
FORMAT = "cn7_npz"
NODE_NAME = "cn7_vision"

# 계산 위치. 통합 모드는 외부 비전 노드(이 노트북 10.10.0.4). 검증 모드(같은 시드 재현·회귀)는 CN7_VISION_REMOTE=0으로
# Isaac 안에서 같은 함수를 부른다. 실행 환경 선택이라 환경변수로 둔다(공정 값 아님).
REMOTE = os.environ.get("CN7_VISION_REMOTE", "1") == "1"
TIMEOUT_S = 20.0     # 벽시계 s. 응답이 없으면 그 비전은 실패(내부 계산으로 몰래 넘어가지 않음). 1280x720 RGB-D 한 장 ≈ 6 MB
_META = "__meta__"


def _plain(value):
    """JSON으로 보낼 수 있게 numpy 값을 파이썬 값으로."""
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError("JSON으로 바꿀 수 없음: %r" % type(value))


def dumps(obj) -> str:
    return json.dumps(obj, default=_plain, ensure_ascii=False)


def _encode(a: np.ndarray):
    """무손실 압축(계산 결과가 Isaac 안 계산과 같아야 해서 JPEG·16비트 깊이는 쓰지 않는다).
    uint8 HxWx3(RGB) → PNG, 그 밖(깊이 float32 등) → 바이트 셔플 + zlib 1(실수 값의 같은 자리 바이트끼리 모아 잘 줄어든다)."""
    a = np.ascontiguousarray(a)
    if a.dtype == np.uint8 and a.ndim == 3 and a.shape[2] == 3:
        import cv2
        ok, buf = cv2.imencode(".png", a, [cv2.IMWRITE_PNG_COMPRESSION, 1])
        if ok:
            return "png", buf.reshape(-1)
    raw = a.view(np.uint8).reshape(-1, a.dtype.itemsize).T.copy() if a.size else a.view(np.uint8)
    return "shuf", np.frombuffer(zlib.compress(raw.tobytes(), 1), np.uint8)


def _decode(codec, blob, dtype, shape):
    if codec == "png":
        import cv2
        return cv2.imdecode(blob, cv2.IMREAD_UNCHANGED)
    dt = np.dtype(dtype)
    raw = np.frombuffer(zlib.decompress(blob.tobytes()), np.uint8)
    if raw.size:
        raw = raw.reshape(dt.itemsize, -1).T.copy()
    return raw.view(dt).reshape(shape)


def pack(fn: str, rid: str, arrays: dict, meta: dict | None = None) -> bytes:
    """배열마다 무손실 압축한 덩어리 + JSON 머리(__meta__)를 npz(무압축 컨테이너)로 묶는다. pickle을 쓰지 않는다."""
    items, codecs = {}, {}
    for k, v in arrays.items():
        v = np.asarray(v)
        codec, blob = _encode(v)
        items[k] = blob
        codecs[k] = [codec, v.dtype.str, list(v.shape)]
    items[_META] = np.array(dumps({"fn": fn, "id": rid, "meta": meta or {}, "codecs": codecs}))
    buf = io.BytesIO()
    np.savez(buf, **items)
    return buf.getvalue()


def unpack(data: bytes):
    """pack의 반대. (fn, rid, arrays, meta)"""
    with np.load(io.BytesIO(bytes(data)), allow_pickle=False) as z:
        head = json.loads(str(z[_META]))
        arrays = {k: _decode(*head["codecs"][k][:1], z[k], *head["codecs"][k][1:]) for k in z.files if k != _META}
    return head["fn"], head["id"], arrays, head["meta"]
