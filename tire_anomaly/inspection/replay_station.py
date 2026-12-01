"""리플레이 맵(wheel_cell 키프레임 장면)에 배출구 판별을 붙인다. Isaac GUI 안에서 실행한다.

    # Isaac GUI(장면을 연 상태) Script Editor 또는 VS Code 확장에서
    import sys; sys.path.insert(0, "<repo>")
    from tire_anomaly.inspection import replay_station
    replay_station.start()          # 재생하면 배출구 카메라 구간에 들어온 타이어만 한 장씩 보낸다
    replay_station.stop()

- 타이어: /World/Orders/CN7_<n>/SupplyWheel_<자리> -> car<n>/<자리>#0. 빌드 때 --outlet-rejects로 구운 불량 타이어
  (OutletReject_<자리>)가 있으면 그것이 #0, 교체 SupplyWheel이 #1이다.
- 판정은 ROS2 /tire_inspection/verdict로 받는다(판별 노드는 다른 PC에서 돌아도 된다: 같은 ROS_DOMAIN_ID).
- 불량이면 그 타이어를 지금 시각부터 숨긴다(키프레임). 교체 타이어는 빌드 때 구운 것만 나온다.
- 타임라인이 처음으로 돌아가면(되감기·반복 재생) 판별 기록을 새로 시작한다.
"""

from __future__ import annotations

import re

from .outlet_station import OutletStation

ORDERS = "/World/Orders"
import sys as _sys

# 모듈을 다시 불러와도(reload) 켜 둔 판별기·창을 끌 수 있게 sys에 둔다. 모듈 변수에 두면 reload 때 잃어버려
# 예전 창이 위에 겹쳐 남았다(2026-12-01).
_STATE = _sys.__dict__.setdefault("_tire_inspection_replay_state", {})


def replay_tires(stage):
    """{tire_id: prim_path} — 리플레이 장면의 배출구 타이어."""
    out = {}
    root = stage.GetPrimAtPath(ORDERS)
    if not root:
        return out
    for order in root.GetChildren():
        m = re.fullmatch(r"CN7_(\d+)", order.GetName())
        if not m:
            continue
        car = int(m.group(1))
        names = {c.GetName() for c in order.GetChildren()}
        for child in order.GetChildren():
            n = child.GetName()
            if n.startswith("SupplyWheel_"):
                station = n.removeprefix("SupplyWheel_")
                attempt = 1 if f"OutletReject_{station}" in names else 0
                out[f"car{car}/{station}#{attempt}"] = str(child.GetPath())
            elif n.startswith("OutletReject_"):
                out[f"car{car}/{n.removeprefix('OutletReject_')}#0"] = str(child.GetPath())
    return out


def _enable_ros_bridge():
    import omni.kit.app
    manager = omni.kit.app.get_app().get_extension_manager()
    for ext in ("isaacsim.ros2.bridge",):
        if not manager.is_extension_enabled(ext):
            manager.set_extension_enabled_immediate(ext, True)


def start(timeout_s=3.0, timeout_policy="pass", ros=True, monitor=True, save_dir=None, save_tag="p0", save_boxes=False):
    import omni.kit.app
    import omni.timeline
    import omni.usd
    from pxr import Usd

    stop()
    stage = omni.usd.get_context().get_stage()
    timeline = omni.timeline.get_timeline_interface()
    tps = stage.GetTimeCodesPerSecond()
    tires = replay_tires(stage)
    if not tires:
        raise RuntimeError(f"{ORDERS} 아래에 SupplyWheel이 없다: 리플레이 장면을 먼저 연다")
    if ros:
        _enable_ros_bridge()

    def time_code():
        return Usd.TimeCode(timeline.get_current_time() * tps)

    station = OutletStation(stage, lambda: tires, timeout_s=timeout_s, timeout_policy=timeout_policy,
                            ros=ros, time_code=time_code)
    if save_dir is not None:
        # 맵 카메라 학습 데이터: 빌드에 구운 불량(OutletReject_*)은 defect, 나머지는 good
        station.save_dir = save_dir
        station.save_tag = save_tag
        station.label_of = lambda tid: "defect" if "/OutletReject_" in tires.get(tid, "") else "good"
        if save_boxes:
            # YOLO 학습용: 결함 prim에 종류 라벨을 달고 박스 라벨(txt)도 같이 저장한다
            print(f"[tire_inspection] 결함 라벨 {label_defects(stage)}")
            station.enable_boxes()
    state = dict(station=station, last=None, monitor=None)
    if monitor:
        # 카메라 창 + 판별 패널(monitor.py). GUI가 없으면 건너뛴다.
        try:
            from .monitor import InspectionMonitor
            state["monitor"] = InspectionMonitor(station._camera)
        except Exception as error:
            print(f"[tire_inspection] 화면 창 없음: {error}")

    def on_update(_):
        if not timeline.is_playing():
            return
        now = timeline.get_current_time()
        if state["last"] is not None and now < state["last"] - 0.5:
            # 되감기·반복 재생: 같은 타이어를 다시 판별한다
            st = state["station"]
            st.inspector.seen.clear()
            st.inspector.pending.clear()
        state["last"] = now
        for kind, tid in state["station"].step(now):
            if kind != "frame":
                print(f"[tire_inspection] {now:7.2f}s {kind} {tid}")
        mon = _STATE.get("monitor", state["monitor"])     # 실행 중에 창을 바꿔 끼울 수 있게
        if mon is not None:
            mon.update(state["station"], now)

    state["sub"] = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
        on_update, name="tire_outlet_inspection")
    _STATE.update(state)
    print(f"[tire_inspection] 시작: 타이어 {len(tires)}개, 카메라 {station._camera}, ROS {'켬' if ros else '끔'}")
    return station


def stop():
    sub = _STATE.pop("sub", None)
    if sub is not None:
        sub.unsubscribe()
    station = _STATE.pop("station", None)
    if station is not None:
        station.close()
    mon = _STATE.pop("monitor", None)
    if mon is not None:
        mon.close()
    _STATE.clear()


DEFECT_COLORS = {"scratch": (.62, .62, .64), "hole": (.008, .008, .008), "wrong_material": (.46, .33, .19)}  # 옛 빌드


def defect_kind(prim):
    """맵 결함 prim(.../OutletDefect)의 종류. 빌드가 단 cell:defectKind, 없으면(옛 빌드) 색으로 안다."""
    from pxr import UsdGeom

    attr = prim.GetAttribute("cell:defectKind")
    if attr and attr.Get():
        return str(attr.Get())

    meshes = [prim] if prim.IsA(UsdGeom.Mesh) else [p for p in prim.GetChildren() if p.IsA(UsdGeom.Mesh)]
    for m in meshes:
        c = UsdGeom.Gprim(m).GetDisplayColorAttr().Get()
        if c:
            return min(DEFECT_COLORS, key=lambda k: sum((a - b) ** 2 for a, b in zip(DEFECT_COLORS[k], c[0])))
    return None


def label_defects(stage=None):
    """맵 결함 prim(.../OutletDefect)에 semantics class=종류를 단다(박스 라벨용). {종류: 개수}"""
    import omni.usd

    stage = stage or omni.usd.get_context().get_stage()
    counts = {}
    for prim in stage.Traverse():
        if prim.GetName() != "OutletDefect":
            continue
        kind = defect_kind(prim)
        if kind is None:
            continue
        _add_class(prim, kind)
        counts[kind] = counts.get(kind, 0) + 1
    return counts


def _add_class(prim, kind):
    try:
        from isaacsim.core.utils.semantics import add_labels
        add_labels(prim, labels=[kind], instance_name="class")
    except Exception:
        from pxr import Semantics
        sem = Semantics.SemanticsAPI.Apply(prim, "Semantics")
        sem.CreateSemanticTypeAttr().Set("class")
        sem.CreateSemanticDataAttr().Set(kind)


def randomize(seed=None, light_jitter=0.3, stage=None, spin_tires=True):
    """데이터 모으기 한 바퀴마다: 배출구 타이어의 회전(spin)과 장면 조명 세기·해 방향을 무작위로 바꾼다.

    리플레이 맵은 조명·배치가 고정이라 같은 영상만 나온다. 키프레임이 없는 기본값만 바꾸므로 공정 동작은 그대로다.
    """
    import random

    import omni.usd
    from pxr import Gf, UsdGeom, UsdLux

    rng = random.Random(seed)
    stage = stage or omni.usd.get_context().get_stage()
    spun = 0
    for tid, path in (replay_tires(stage).items() if spin_tires else ()):
        prim = stage.GetPrimAtPath(path)
        for op in UsdGeom.Xformable(prim).GetOrderedXformOps():
            if op.GetOpName() == "xformOp:rotateZ" and op.GetAttr().GetNumTimeSamples() == 0:
                op.Set(rng.uniform(0.0, 360.0))
                spun += 1
    lights = 0
    for prim in stage.Traverse():
        if prim.HasAPI(UsdLux.LightAPI) or prim.IsA(UsdLux.BoundableLightBase) or prim.IsA(UsdLux.NonboundableLightBase):
            attr = UsdLux.LightAPI(prim).GetIntensityAttr()
            if not attr or attr.GetNumTimeSamples():
                continue
            base = prim.GetCustomDataByKey("tire_inspection:baseIntensity")
            if base is None:
                base = float(attr.Get() or 0.0)
                prim.SetCustomDataByKey("tire_inspection:baseIntensity", base)
            attr.Set(base * rng.uniform(1 - light_jitter, 1 + light_jitter))
            lights += 1
    sun = stage.GetPrimAtPath("/World/Ambient")
    if sun:
        for op in UsdGeom.Xformable(sun).GetOrderedXformOps():
            if op.GetOpName() == "xformOp:rotateXYZ":
                op.Set(Gf.Vec3f(rng.uniform(25, 55), rng.uniform(-40, 40), 0))
    return dict(spun=spun, lights=lights)
