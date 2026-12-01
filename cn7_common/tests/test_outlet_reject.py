"""리플레이 스케줄의 배출구 카메라 불량·교체 (tire_anomaly/inspection)."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from cn7_common.cell import process  # noqa: E402


def cars(**kw):
    return list(process.schedule(False, start=10., **kw))


def at_x(path, x):
    """경로(시각, (x, y))에서 x를 지나는 시각."""
    for (t0, (x0, _)), (t1, (x1, _)) in zip(path, path[1:]):
        if min(x0, x1) - 1e-9 <= x <= max(x0, x1) + 1e-9 and x0 != x1:
            return t0 + (t1 - t0) * (x - x0) / (x1 - x0)
    raise ValueError(x)


def test_no_reject_keeps_trunk_slots():
    first = cars()[0]
    lead = process.OUTLET_LEAD
    assert lead == pytest.approx(2.0)
    launches = {name: path[0][0] for name, path in first["deliveries"].items()}
    assert launches == pytest.approx({"FL": 10. - lead, "FR": 14.2 - lead, "RL": 18.4 - lead, "RR": 22.6 - lead})
    # 배출구가 0.6 m 길어져도 예전 배출 지점(supply_x+0.95)·브리지 도착 시각은 그대로
    old_outlet = process.LAYOUT.supply_x + .95
    assert at_x(first["deliveries"]["FL"], old_outlet) == pytest.approx(10.)
    assert first["outlet_rejects"] == {}


def test_inspect_zone_under_camera():
    assert process.TIRE_CAMERA_X == process.TIRE_OUTLET_MOUTH_X
    assert process.TIRE_OUTLET_X > process.TIRE_CAMERA_X + process.INSPECT_HALF  # 구간 밖(위)에서 나타난다
    assert process.TIRE_OUTLET_X - process.TIRE_CAMERA_X == pytest.approx(.70)


def test_front_reject_hidden_after_camera_and_replaced():
    base, rej = cars()[0], cars(outlet_rejects={"car1/FL#0"})[0]
    out = rej["outlet_rejects"]["FL"]
    (t0, p0), (t1, p1) = out["path"][0], out["path"][1]
    assert t0 == pytest.approx(10. - process.OUTLET_LEAD) and p0 == (process.TIRE_OUTLET_X, 0.)
    assert p1 == (process.TIRE_OUTLET_MOUTH_X - process.INSPECT_HALF, 0.)
    assert out["hide"] == pytest.approx(t1 + process.OUTLET_JUDGE_S)
    # 교체 타이어는 FR 다음 빈 자리(10 + 8.4)로 나가고, 같은 FL 자리까지 간다
    assert rej["deliveries"]["FL"][0][0] == pytest.approx(18.4 - process.OUTLET_LEAD)
    assert rej["deliveries"]["FL"][-1][1] == base["deliveries"]["FL"][-1][1]
    # 뒷바퀴와 장착은 그만큼 늦어진다
    assert rej["deliveries"]["RL"][0][0] == pytest.approx(22.6 - process.OUTLET_LEAD)
    assert rej["seat"]["F"] > base["seat"]["F"]


def test_rear_reject_uses_slot_and_replacement_after_rr():
    rej = cars(outlet_rejects={"car1/RL#0"})[0]
    lead = process.OUTLET_LEAD
    assert rej["outlet_rejects"]["RL"]["path"][0][0] == pytest.approx(18.4 - lead)
    assert rej["deliveries"]["RR"][0][0] == pytest.approx(22.6 - lead)
    assert rej["deliveries"]["RL"][0][0] == pytest.approx(26.8 - lead)


def test_reject_only_on_named_car():
    data = cars(outlet_rejects={"car2/FR#0"})
    assert data[0]["outlet_rejects"] == {} and set(data[1]["outlet_rejects"]) == {"FR"}
