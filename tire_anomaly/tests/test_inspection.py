from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[2]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from tire_anomaly.inspection import contract, judge_node  # noqa: E402


def test_tire_id_round_trip():
    tid = contract.tire_id("FL", 0, 2)
    assert tid == "car2/FL#0"
    assert contract.parse_tire_id(tid) == ("2", "FL", 0)


def test_verdict_json_round_trip():
    v = contract.parse_verdict(contract.verdict_json("car1/RR#1", False, 0.9, "stub", 3.5))
    assert v["tire_id"] == "car1/RR#1" and v["ok"] is False and v["score"] == pytest.approx(0.9)
    with pytest.raises(ValueError):
        contract.parse_verdict('{"ok": true}')


def test_frame_id_round_trip():
    assert contract.frame_id("car1/FL#0", 3) == "car1/FL#0@3"
    assert contract.parse_frame_id("car1/FL#0@3") == ("car1/FL#0", 3)
    assert contract.parse_frame_id("car1/FL#0") == ("car1/FL#0", 0)


def test_inspector_streams_only_inside_zone_then_ends():
    ins = contract.OutletInspector(zone_x0=1.0, zone_x1=2.0, hz=10.0)
    assert ins.update(0.0, {"car1/FL#0": 3.0}) == []                     # 구간 위: 보내지 않음
    assert ins.update(1.0, {"car1/FL#0": 1.9}) == [("frame", "car1/FL#0")]
    assert ins.update(1.05, {"car1/FL#0": 1.8}) == []                   # 10 Hz보다 빠르면 건너뜀
    assert ins.update(1.10, {"car1/FL#0": 1.7}) == [("frame", "car1/FL#0")]
    assert ins.update(1.20, {"car1/FL#0": 1.5}) == [("frame", "car1/FL#0")]
    assert ins.frames["car1/FL#0"] == 3
    assert ins.update(1.30, {"car1/FL#0": 0.9}) == [("end", "car1/FL#0")]  # 구간을 나감
    assert ins.update(1.40, {"car1/FL#0": 0.8}) == []                   # 한 번만 촬영
    assert ins.on_verdict("car1/FL#0", False) == [("reject", "car1/FL#0"), ("replace", "car1/FL#1")]
    assert ins.on_verdict("car1/FL#0", True) == []
    assert ins.results == {"car1/FL#0": "reject"}


def test_inspector_ends_when_tire_disappears_and_times_out():
    ins = contract.OutletInspector(zone_x0=0.0, zone_x1=1.0, timeout_s=2.0, timeout_policy="reject")
    ins.update(0.0, {"car1/RL#0": 0.5})
    assert ins.update(0.5, {}) == [("end", "car1/RL#0")]
    assert ins.update(2.0, {}) == []
    assert ins.update(2.6, {}) == [("timeout", "car1/RL#0"), ("reject", "car1/RL#0"), ("replace", "car1/RL#1")]
    ok = contract.OutletInspector(zone_x0=0.0, zone_x1=1.0, timeout_s=1.0)
    ok.update(0.0, {"a/FL#0": 0.5})
    ok.update(0.2, {})
    assert ok.update(1.5, {}) == [("timeout", "a/FL#0"), ("pass", "a/FL#0")]


def test_verdict_during_stream_stops_it():
    ins = contract.OutletInspector(zone_x0=0.0, zone_x1=1.0)
    ins.update(0.0, {"t/FR#0": 0.5})
    assert ins.on_verdict("t/FR#0", True) == [("pass", "t/FR#0")]
    assert ins.update(0.2, {"t/FR#0": 0.4}) == []


def test_frame_vote_needs_two_ng():
    vote = judge_node.FrameVote(min_ng=2, idle_s=1.0)
    for i, (ok, s) in enumerate([(True, .4), (False, .7), (True, .45)]):
        vote.add("a/FL#0", i, ok, s, now=0.0)
    ok, score, n, ng, best, _ = vote.finish("a/FL#0")
    assert (ok, n, ng, best) == (True, 3, 1, 1) and score == pytest.approx(.7)   # NG 1장: 통과
    for i in range(3):
        vote.add("b/FL#0", i, i == 0, .9 - .1 * i, now=0.0)
    assert vote.finish("b/FL#0")[0] is False                                    # NG 2장: 불량
    vote.add("c/RR#0", 0, False, .9, now=0.0)
    assert vote.finish("c/RR#0")[0] is False                                    # 1장뿐이면 그 1장
    vote.add("d/RR#0", 0, True, .1, now=0.0)
    assert vote.idle(0.5) == [] and vote.idle(1.0) == ["d/RR#0"]
    assert vote.finish("zzz") is None


def test_verdict_payload_fields():
    text = judge_node.verdict_payload("a/FL#0", (False, .9, 13, 4, 6, 2.5), "anomalib:patchcore")
    v = contract.parse_verdict(text)
    assert (v["ok"], v["frames"], v["ng_frames"], v["frame"], v["model"]) == (False, 13, 4, 6, "anomalib:patchcore")


def test_match_focal_crops_to_train_view():
    rgb = np.zeros((1080, 1920, 3), np.uint8)
    out = judge_node.match_focal(rgb, 18.0, 23.0)
    assert out.shape[:2] == (round(1080 * 18 / 23), round(1920 * 18 / 23))
    assert judge_node.model_input(rgb).shape == (512, 512, 3)
    view = np.full((512, 512, 3), 7, np.uint8)
    assert judge_node.model_input(view) is not view and np.array_equal(judge_node.model_input(view), view)


def test_stub_judge_and_image_decode():
    judge = judge_node.StubJudge(reject_ids=["car1/FL#0"])
    assert judge("car1/FL#0", None) == (False, 1.0)
    assert judge("car1/FR#0", None) == (True, 0.0)
    rgb = np.arange(2 * 3 * 3, dtype=np.uint8).reshape(2, 3, 3)
    msg = SimpleNamespace(data=rgb.tobytes(), height=2, width=3, step=9, encoding="rgb8")
    assert np.array_equal(judge_node.image_to_rgb(msg), rgb)
    bgr = SimpleNamespace(data=rgb[..., ::-1].tobytes(), height=2, width=3, step=9, encoding="bgr8")
    assert np.array_equal(judge_node.image_to_rgb(bgr), rgb)


def test_anomaly_box_wraps_hottest_blob_and_rides_on_ng_verdict():
    amap = np.zeros((64, 64), np.float32)
    amap[10:20, 30:40] = 1.0        # 가장 센 덩어리
    amap[50:52, 2:4] = 0.65         # 약한 잡음 덩어리(scipy가 있으면 빠진다)
    box = judge_node.anomaly_box(amap)
    assert box[0] == 30 / 64 and box[1] == 10 / 64 and box[2] == 40 / 64 and box[3] == 20 / 64
    assert judge_node.anomaly_box(np.zeros((8, 8))) is None
    vote = judge_node.FrameVote(min_ng=1)
    vote.add("a/FL#0", 0, False, .4, 0.0, box=[.1, .1, .2, .2])
    vote.add("a/FL#0", 1, False, .9, 0.0, box=box)
    result = vote.finish("a/FL#0")
    assert vote.boxes.pop("a/FL#0") == box and result[4] == 1
    import json
    assert json.loads(judge_node.verdict_payload("a/FL#0", result, "m", box))["box"] == [round(v, 4) for v in box]
    ok = (True,) + result[1:]
    assert "box" not in json.loads(judge_node.verdict_payload("a/FL#0", ok, "m", box))


def test_monitor_boxed_draws_red_frame():
    from tire_anomaly.inspection.monitor import boxed
    img = np.zeros((100, 100, 3), np.uint8)
    out = boxed(img, [.4, .4, .6, .6], pad=0.0, width=2)
    assert tuple(out[40, 50]) == (230, 40, 40) and tuple(out[50, 50]) == (0, 0, 0)
    assert img.max() == 0                       # 원본은 그대로
    assert tuple(boxed(img, None, width=2)[0, 0]) == (230, 40, 40)


def test_tire_view_crops_around_tire():
    from tire_anomaly.inspection import view

    rgb = np.zeros((1080, 1920, 3), np.uint8)
    left, top, side = view.tire_box(1920, 1080, 18.0, 0.0, 0.0)
    assert (left + side / 2, top + side / 2) == pytest.approx((960, 540), abs=1)
    _, top_dn, _ = view.tire_box(1920, 1080, 18.0, 0.15, 0.0)
    assert top_dn > top                                        # 월드 +x = 화면 아래
    assert view.tire_view(rgb, 18.0, 0.2, 0.05).shape == (512, 512, 3)


def test_view_box_matches_model_input_crop():
    from tire_anomaly.inspection.view import view_box
    # 18 mm 1920x1080: 화각 맞춤 1503x845 -> 가운데 845 정사각형 (left 537, top 117)
    assert view_box((537, 117, 537 + 845, 117 + 845), 1920, 1080, 18.0) == [0.0, 0.0, 1.0, 1.0]
    b = view_box((537 + 845 / 4, 117, 537 + 845 / 2, 117 + 845 / 4), 1920, 1080, 18.0)
    assert [round(v, 3) for v in b] == [0.25, 0.0, 0.5, 0.25]
    assert view_box((0, 0, 100, 100), 1920, 1080, 18.0) is None        # 잘려 나간 박스
