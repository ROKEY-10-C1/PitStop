"""비전 서비스 계약: 묶기·풀기, JSON 변환, 로컬(검증 모드) 호출이 원격과 같은 모양인지."""
import json
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from services.vision.vision_service import client, compute, contract  # noqa: E402


def test_pack_roundtrip_keeps_arrays_and_meta():
    rgb = np.random.randint(0, 255, (72, 128, 3), np.uint8)
    depth = np.random.rand(72, 128).astype(np.float32)
    depth[0, 0] = np.nan
    data = contract.pack("mount_wheel", "abc", {"rgb": rgb, "depth": depth}, {"gap": .034, "robot": "L"})
    fn, rid, arrays, meta = contract.unpack(data)
    assert (fn, rid, meta) == ("mount_wheel", "abc", {"gap": .034, "robot": "L"})
    assert arrays["rgb"].dtype == np.uint8 and np.array_equal(arrays["rgb"], rgb)
    assert arrays["depth"].dtype == np.float32 and np.array_equal(arrays["depth"], depth, equal_nan=True)


def test_dumps_converts_numpy():
    text = contract.dumps({"a": np.eye(2), "b": np.float32(1.5), "c": np.bool_(True), "d": None})
    assert json.loads(text) == {"a": [[1., 0.], [0., 1.]], "b": 1.5, "c": True, "d": None}


def test_local_call_matches_remote_shape(monkeypatch):
    monkeypatch.setattr(client, "REMOTE", False)
    monkeypatch.setitem(compute.FUNCTIONS, "echo", lambda a, m: {"sum": a["x"].sum(), "robot": m["robot"]})
    p = client.call("echo", {"x": np.arange(4.)}, robot="mount_Left")
    assert p.done() and p.value() == {"sum": 6.0, "robot": "mount_Left"}


def test_local_call_error_raises_on_value(monkeypatch):
    monkeypatch.setattr(client, "REMOTE", False)

    def boom(a, m):
        raise ValueError("bad frame")
    monkeypatch.setitem(compute.FUNCTIONS, "boom", boom)
    p = client.call("boom", {})
    assert p.done()
    with pytest.raises(RuntimeError, match="bad frame"):
        p.value()


def test_wait_yields_until_done(monkeypatch):
    p = client.Pending("x", rid="r1")
    held = []
    gen = client.wait(p, hold=lambda: held.append(1))
    next(gen)
    with client._LOCK:
        client._REPLIES["r1"] = {"id": "r1", "ok": True, "result": {"v": 1}}
    with pytest.raises(StopIteration) as stop:
        next(gen)
    assert stop.value.value == {"v": 1} and held == [1]
