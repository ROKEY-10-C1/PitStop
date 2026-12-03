"""services/collectors/inspection.py 순수 시험 (ROS·DB·MinIO 없이)."""
import json
import random
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from services.collectors import inspection  # noqa: E402

RUN = "11111111-1111-1111-1111-111111111111"


def verdict(tid, ok, score=0.5):
    return json.dumps({"tire_id": tid, "ok": ok, "score": score, "model": "patchcore", "stamp": 12.5})


def test_split_frame_id():
    assert inspection.split_frame_id("car1/FL#0@12") == ("car1/FL#0", 12)
    assert inspection.split_frame_id("car1/FL#0") == ("car1/FL#0", 0)


def test_split_and_key():
    assert inspection.split_tire_id("car2/RL#1") == (2, "RL", 1)
    assert inspection.split_tire_id("odd") == (None, "odd", 0)
    assert inspection.object_key(RUN, "car2/RL#1") == f"inspection/{RUN}/car2_RL_1.png"
    assert inspection.object_key(None, "car1/FL#0") == "inspection/norun/car1_FL_0.png"


def test_reject_keeps_best_frame_and_row():
    log = inspection.InspectionLog(keep_ok=0.0)
    for i in range(3):
        log.on_image(f"car1/FL#0@{i}", np.full((4, 6, 3), i, np.uint8))
    text = json.dumps({"tire_id": "car1/FL#0", "ok": False, "score": 0.9, "model": "patchcore", "stamp": 12.5,
                       "frames": 3, "ng_frames": 2, "frame": 2})
    job = log.on_verdict(text, RUN)
    assert (job.values["frames"], job.values["ng_frames"], job.values["frame"]) == (3, 2, 2)
    from PIL import Image
    import io
    assert np.asarray(Image.open(io.BytesIO(job.png))).max() == 2          # 고른 장(2번)을 저장
    v = job.values
    assert (v["vehicle"], v["station"], v["attempt"], v["decision"], v["ok"]) == (1, "FL", 0, "reject", False)
    assert v["sim_s"] == 12.5 and v["model"] == "patchcore"
    assert job.png is not None and job.png[:8] == b"\x89PNG\r\n\x1a\n"
    assert v["object_key"].endswith("car1_FL_0.png") and v["size_bytes"] == len(job.png)
    assert "car1/FL#0" not in log.images


def test_pass_is_sampled_and_missing_image_still_logged():
    log = inspection.InspectionLog(keep_ok=0.0, rng=random.Random(0))
    log.on_image("car1/FR#0", np.zeros((2, 2, 3), np.uint8))
    job = log.on_verdict(verdict("car1/FR#0", True), RUN)
    assert job.png is None and "object_key" not in job.values and job.values["decision"] == "pass"
    alone = log.on_verdict(verdict("car1/RR#0", False), RUN)
    assert alone.png is None and alone.values["decision"] == "reject"


def test_timeout_event_and_image_buffer_limit():
    log = inspection.InspectionLog(max_images=2)
    for i in range(3):
        log.on_image(f"car1/FL#{i}@0", np.zeros((1, 1, 3), np.uint8))
    assert list(log.images) == ["car1/FL#1", "car1/FL#2"]
    job = log.on_event(json.dumps({"event": "timeout", "tire_id": "car1/FL#2", "stamp": 3.0}), RUN)
    assert job.values["decision"] == "timeout" and job.png is not None
    assert log.on_event(json.dumps({"event": "inspect", "tire_id": "x"}), RUN) is None


def test_rgb_from_image_handles_bgra():
    rgb = np.arange(2 * 2 * 3, dtype=np.uint8).reshape(2, 2, 3)
    bgra = np.concatenate([rgb[..., ::-1], np.full((2, 2, 1), 255, np.uint8)], axis=2)
    msg = SimpleNamespace(data=bgra.tobytes(), height=2, width=2, step=8, encoding="bgra8")
    assert np.array_equal(inspection.rgb_from_image(msg), rgb)
