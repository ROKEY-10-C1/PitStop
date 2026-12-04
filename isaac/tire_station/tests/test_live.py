from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace

from pxr import Usd, UsdGeom, UsdPhysics

REPO = Path(__file__).resolve().parents[3]
for _p in (REPO, REPO / "isaac"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from tire_station.live import LiveOutletInspection  # noqa: E402


class FakeOutlet:
    """OutletStation 대신: 미리 정한 행동을 step마다 하나씩 낸다."""

    def __init__(self):
        self.script = []

    def step(self, now):
        return self.script.pop(0) if self.script else []

    def close(self):
        pass


def make():
    stage = Usd.Stage.CreateInMemory()
    stations = {}
    for name in ("FL", "FR", "RL", "RR"):
        paths = {}
        for part in ("Tire", "Wheel"):
            prim = UsdGeom.Xform.Define(stage, f"/World/Live/{name}/{part}").GetPrim()
            UsdPhysics.RigidBodyAPI.Apply(prim)
            paths[part.lower()] = str(prim.GetPath())
        stations[name] = SimpleNamespace(**paths)
    fake = FakeOutlet()
    return stage, stations, fake, LiveOutletInspection(stage, stations, car=1, start=0.0, station=fake)


def run(live, t0, t1, dt=0.1):
    """t0~t1을 dt 간격으로 진행한다. 프록시는 경로 끝에서 실제 타이어 자세까지 몇 스텝에 걸쳐 따라가 겹친 뒤 넘긴다(2026-12-03)."""
    t = t0
    while t <= t1 + 1e-9:
        live.step(t)
        t += dt


def visible(stage, path):
    return UsdGeom.Imageable(stage.GetPrimAtPath(path)).ComputeVisibility() != UsdGeom.Tokens.invisible


def test_launch_slots_and_gate():
    stage, stations, fake, live = make()
    assert [p["launch"] for p in live.proxies.values()] == [0.0, 4.2, 8.4, 12.600000000000001]
    assert not live.cleared("L")
    fake.script = [[("pass", "car1/FL#0"), ("pass", "car1/RL#0")]]
    run(live, 0.0, 60.0)               # 배출구 → B1 경로 약 11.9 m, 0.3 m/s
    assert live.cleared("L") and not live.cleared("R")


def test_reject_hides_real_tire_until_replacement_passes():
    stage, stations, fake, live = make()
    fake.script = [[("reject", "car1/FR#0"), ("replace", "car1/FR#1")], [("pass", "car1/FR#1")]]
    live.step(6.0)
    tire = stations["FR"].tire
    assert not visible(stage, tire)
    # 숨기기만 하고 물리는 그대로 둔다: Play 중 RigidBodyEnabled를 껐다 켜면 PhysX가 멈췄다(2026-12-01, live._set_real)
    assert UsdPhysics.RigidBodyAPI(stage.GetPrimAtPath(tire)).GetRigidBodyEnabledAttr().Get() is not False
    assert "car1/FR#1" in live.proxies and live.proxies["car1/FR#1"]["launch"] >= 6.0
    assert live.state["FR"] == "reject"
    run(live, 6.1, 60.0)
    assert visible(stage, tire) and live.state["FR"] == "pass"


def test_proxies_move_down_the_outlet():
    from common.cell import process
    stage, stations, fake, live = make()
    live.step(1.0)
    p = live.proxies["car1/FL#0"]["path"]
    x = UsdGeom.Xformable(stage.GetPrimAtPath(p)).GetOrderedXformOps()[0].Get()[0]
    assert abs(x - (process.TIRE_OUTLET_X - process.SPEED)) < 1e-6
    assert not visible(stage, live.proxies["car1/RR#0"]["path"])     # 아직 출발 전


def test_forced_and_random_defects_on_outlet_proxies():
    stage, stations, fake, _ = make()
    live = LiveOutletInspection(stage, stations, car=1, start=0.0, station=fake, root="/World/Forced",
                                defects={"car1/FL#0": "hole", "car1/FR#0": "deformation"}, defect_rate=0.0)
    assert live.truth == {"car1/FL#0": "hole", "car1/FR#0": "deformation", "car1/RL#0": None, "car1/RR#0": None}
    fl = live.proxies["car1/FL#0"]["path"]
    assert stage.GetPrimAtPath(fl + "/Defect").IsA(UsdGeom.Mesh)
    assert stage.GetPrimAtPath(fl).GetAttribute("cn7:defect").Get() == "hole"
    fr = live.proxies["car1/FR#0"]["path"]
    assert stage.GetPrimAtPath(fr + "/Deformed/MoldedRubber").IsA(UsdGeom.Mesh)
    live.step(1.0)
    assert not visible(stage, fr + "/Wheel") and visible(stage, fl + "/Wheel")
    # 교체 타이어(#1)는 정상
    fake.script = [[("reject", "car1/FL#0")]]
    live.step(2.0)
    assert live.truth["car1/FL#1"] is None


def test_defect_rate_is_seeded_and_first_tyre_only():
    def run(seed):
        stage, stations, fake, _ = make()
        live = LiveOutletInspection(stage, stations, car=2, start=0.0, station=fake,
                                    root="/World/Seeded", defect_rate=1.0, seed=seed)
        return live.truth
    a = run("s")
    assert a == run("s") and all(a.values())


def test_abort_shows_real_tires_again():
    # 판별이 도중에 꺼지면(2026-12-02: 맵에 /World/TireOutletCam이 없어 첫 스텝에서 오류) 숨겼던 B1 실제 타이어를 다시 보여야
    # 장착 손목 D405가 타이어를 본다. 안 보이면 집기 비전이 '구멍 후보 0'으로 실패하고 AMR이 B에서 허가를 못 받는다.
    stage, stations, fake, live = make()
    assert not visible(stage, stations["FL"].tire)
    live.abort()
    for s in stations.values():
        assert visible(stage, s.tire) and visible(stage, s.wheel)
    assert not live.proxies
    assert all(not visible(stage, p) for p in [str(c.GetPath()) for c in stage.GetPrimAtPath(live.root).GetChildren()])


def test_missing_outlet_camera_refuses_before_hiding_tires():
    stage, stations, _, _ = make()
    for s in stations.values():
        UsdGeom.Imageable(stage.GetPrimAtPath(s.tire)).MakeVisible()
    try:
        LiveOutletInspection(stage, stations, car=2, start=0.0)
    except RuntimeError as error:
        assert "TireOutletCam" in str(error)
    else:
        raise AssertionError("카메라 없이 판별을 시작함")
    assert all(visible(stage, s.tire) for s in stations.values())
