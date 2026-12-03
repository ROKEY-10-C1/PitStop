"""라이브 셀(cell CellPlant)에 붙이는 배출구 판별.

라이브 셀은 타이어를 처음부터 B1 벨트(물리)에 두되, 판별을 시작하면 숨긴다. 1F 배출구는 물리로 돌지 않으므로, 도킹해서
물리 셀이 켜질 때 네 자리 타이어를 배출구 카메라 구간에 차례로 흘리는 **보이기만 하는 프록시**로 촬영·판정한다.

- 통과: 프록시가 브리지·램프를 지나 B1 자리까지 가면 사라지고 실제 타이어(+휠)가 나타나 그 자리 타이어를 집을 수 있다.
- 불량: B1 위 실제 타이어(+휠)를 숨기고 물리를 끈다. 같은 자리 교체 타이어 프록시가 다음 빈 자리(gap)로 다시 나간다.
  교체가 통과하면 실제 타이어를 다시 보이고 물리를 켠다(= 교체 타이어가 도착).
- cleared(side): 그 쪽 타이어가 모두 통과했는가. CellPlant.pick_ready가 이것으로 장착 로봇의 집기를 막는다.

판정 노드가 없으면 OutletStation의 시간 초과 정책(기본 pass)을 따르므로 공정이 멈추지 않는다.

결함 타이어: 첫 타이어(#0)마다 defect_rate 확률로 학습 장면과 같은 결함(흠집·구멍·이질 재질·변형,
scene.add_defect)을 입혀 내보낸다. defects={"car1/FL#0": "hole"}로 직접 정할 수도 있다. 교체 타이어(#1~)는
정상이다. 정답은 self.truth와 프록시 prim의 `cn7:defect` 속성에 남는다(판정과 비교용).
"""

from __future__ import annotations

import random

from services.vision.tire_judge.contract import tire_id
from .outlet_station import CAMERA_PATH, OutletStation

WHEEL_ASSET_PRIM = "/Wheel_205_55R16/Visuals"
WHEEL_PROTO = "/AssetLibrary/Wheel_16"         # wheel_cell 맵 빌드의 R16 휠 원형
ORDER = ("FL", "FR", "RL", "RR")
PROXY_ROOT = "/World/OutletInspection"        # 배출구 → B1 프록시 타이어(녹화 isaac/replay.py도 이 아래를 기록)


def make_proxy(stage, path, defect=None, params=None):
    """보이기만 하는 프록시 타이어(R16 휠 원형 참조 + 결함 메시). 라이브 배출과 녹화 파일 재생이 같이 쓴다.
    params: scene.FrameParams 값(dict). 반환: Xform prim."""
    from pathlib import Path

    from pxr import Sdf, UsdGeom

    xf = UsdGeom.Xform.Define(stage, path)
    visual = UsdGeom.Xform.Define(stage, path + "/Wheel")
    if stage.GetPrimAtPath(WHEEL_PROTO):   # wheel_cell 맵 휠 원형(YOLO 학습 외형과 같다, 2026-12-01 통일)
        visual.GetPrim().GetReferences().AddInternalReference(WHEEL_PROTO)
    else:
        asset = Path(__file__).resolve().parents[2] / "isaac" / "assets" / "vehicle" / "CN7_Wheel_205-55R16.usd"
        visual.GetPrim().GetReferences().AddReference(str(asset), WHEEL_ASSET_PRIM)
    xf.GetPrim().CreateAttribute("cn7:defect", Sdf.ValueTypeNames.String).Set(defect or "")
    if defect and params:
        import json

        from tire_station import scene
        xf.GetPrim().CreateAttribute("cn7:defect_params", Sdf.ValueTypeNames.String).Set(json.dumps(params))
        scene.add_defect(stage, path, scene.FrameParams(**params), normal_visual=path + "/Wheel")
    return xf
CLOSE_AFTER_S = 0.2      # 이 차 타이어가 모두 통과한 뒤 판별 창을 더 보이는 시간(물리 s), 그 뒤 닫는다(12/02 10 → 5 s, 12/03 사용자: 1 → 0.2 s)
JUDGE_FRAMES = 2         # 타이어마다 판별 노드로 보내는 장 수. 정상도 2장으로 판정한다(2026-12-03 사용자, 예전 구간 전체 약 14장)
JUDGE_TIMEOUT_S = 10.0   # 촬영 구간을 나간 뒤 판별 노드 판정을 기다리는 시간(물리 s), 넘으면 통과로 본다. 판별 노드가 다른 PC라
                         # 3 s 안에 판정이 오지 않아 모두 시간 초과로 통과됐다(2026-12-03 사용자: 늘린다)


class LiveOutletInspection:
    def __init__(self, stage, stations, car=1, *, start=0.0, gap=4.2, speed=None, station=None, root=None,
                 defect_rate=0.0, defects=None, seed=None, monitor=True):
        from common.cell import process

        self.stage = stage
        self.defect_rate = float(defect_rate)
        self.defects = dict(defects or {})        # tire_id -> 결함 종류(강제)
        self.rng = random.Random(seed)
        self.truth = {}                           # tire_id -> 결함 종류 또는 None(정상)
        self.stations = stations                  # name -> object with .tire, .wheel (USD 경로)
        self.car = car
        self.gap = gap
        self.speed = speed or process.SPEED
        self.x0 = process.TIRE_OUTLET_X
        # 촬영 구간(센서 ± INSPECT_HALF)을 다 빠져나간 뒤 멈춰 판정을 기다린다
        self.x_end = process.TIRE_OUTLET_MOUTH_X - process.INSPECT_HALF - self.speed * process.OUTLET_JUDGE_S
        self.root = root or PROXY_ROOT
        self.proxies = {}                         # tire_id -> {"path", "launch", "name"}
        self.state = {}                           # station name -> "pending" | "pass" | "reject"
        self.attempt = {name: 0 for name in ORDER}
        self.next_slot = start
        self.paths = {name: self._route(name) for name in ORDER if name in stations}   # 배출구 → B1 자리
        if station is None and not stage.GetPrimAtPath(CAMERA_PATH):
            # 카메라가 없으면 첫 스텝에서 'No valid sensor paths'로 꺼진다. B1 타이어를 숨기기 전에 거절한다(2026-12-02)
            raise RuntimeError("배출구 카메라 %s 없음(맵 빌드에 없음)" % CAMERA_PATH)
        if station is None:
            try:
                station = OutletStation(stage, self._active, on_replace=None, timeout_s=JUDGE_TIMEOUT_S, max_frames=JUDGE_FRAMES)
            except Exception as error:       # ROS 없음: 판정 없이 시간 초과 정책(pass)으로만 돈다
                import traceback
                print(f"[tire_inspection] ROS 없이 시작합니다(이미지·판정 토픽 없음): {error!r}")
                traceback.print_exc()
                station = OutletStation(stage, self._active, on_replace=None, ros=False, timeout_s=JUDGE_TIMEOUT_S,
                                        max_frames=JUDGE_FRAMES)
        self.outlet = station
        self.monitor = None
        if monitor:
            # 배출구 카메라 영상 + 판별 결과 창(monitor.py, 리플레이와 같은 창). GUI가 없으면 건너뛴다.
            try:
                from .monitor import InspectionMonitor
                self.monitor = InspectionMonitor(station._camera)
            except Exception as error:
                print(f"[tire_inspection] 화면 창 없음: {error}")
        for name in ORDER:
            if name in stations:
                # B1의 실제 타이어는 배출구 판별을 통과해야 도착한 것으로 본다(2026-12-01 사용자): 그때까지 숨긴다
                self._set_real(name, False)
                self._launch(name)

    # ---------------------------------------------------------------- 프록시
    def _launch(self, name):
        from dataclasses import asdict

        from pxr import Gf

        tid = tire_id(name, self.attempt[name], self.car)
        path = f"{self.root}/{tid.replace('/', '_').replace('#', '_')}"
        defect = self._pick_defect(tid)
        self.truth[tid] = defect
        params = None
        if defect:
            from tire_station import scene
            params = asdict(scene.sample_defect(self.rng, defect, frame=len(self.truth)))
        xf = make_proxy(self.stage, path, defect, params)
        xf.AddTranslateOp().Set(Gf.Vec3d(self.x0, 0.0, self._z(self.x0)))
        self.proxies[tid] = dict(path=path, launch=self.next_slot, name=name, passed=None)
        self.state[name] = "pending"
        self.next_slot += self.gap

    def _pick_defect(self, tid):
        """강제 지정이 우선, 아니면 첫 타이어만 defect_rate 확률로 결함 종류를 고른다."""
        from tire_station.scene import CLASSES

        if tid in self.defects:
            return self.defects[tid] or None
        if not tid.endswith("#0") or self.rng.random() >= self.defect_rate:
            return None
        return self.rng.choice(CLASSES)

    def _z(self, x):
        from common.cell.process import CN7_R16, belt_height
        return belt_height(x) + CN7_R16.width / 2

    def _active(self):
        # 판정이 끝난(통과해 B1로 가는) 프록시는 판별 대상에서 뺀다
        return {tid: p["path"] for tid, p in self.proxies.items() if p["passed"] is None}

    def _route(self, name):
        """1F 배출구 → 브리지 가운데 → 이 쪽 줄 → 램프 → B1 위 실제 타이어 자리(process.route와 같은 길).
        반환: [(누적 거리, (x, y, z))]."""
        from math import dist

        from pxr import UsdGeom

        from common.cell import process
        from common.cell.layout import LAYOUT

        xf = UsdGeom.XformCache().GetLocalToWorldTransform(self.stage.GetPrimAtPath(self.stations[name].tire))
        xd, yd, zd = (float(v) for v in xf.ExtractTranslation())
        pts = [(x, y, self._z(x)) for x, y in ((self.x0, 0.), (LAYOUT.supply_x, 0.), (LAYOUT.supply_x, yd),
                                               (LAYOUT.ramp_top_x, yd), (LAYOUT.ramp_bottom_x, yd))]
        pts.append((xd, yd, zd))
        out, d = [(0., pts[0])], 0.
        for a, b in zip(pts, pts[1:]):
            d += dist(a, b)
            out.append((d, b))
        return out

    def _at(self, name, d):
        path = self.paths[name]
        for (d0, a), (d1, b) in zip(path, path[1:]):
            if d <= d1:
                u = (d - d0) / max(d1 - d0, 1e-9)
                return tuple(a[k] + (b[k] - a[k]) * u for k in range(3))
        return path[-1][1]

    def _move(self, now):
        """판정 전: 배출구에서 x_end까지 와서 판정을 기다린다. 통과 뒤: 같은 속도로 B1 자리까지 간다.
        반환: B1에 도착한 tire_id 목록."""
        from pxr import Gf, UsdGeom

        arrived = []
        wait = self.x0 - self.x_end                 # 첫 구간(y 0, x 감소) 위 대기 지점까지 거리
        for tid, p in self.proxies.items():
            t = now - p["launch"]
            prim = self.stage.GetPrimAtPath(p["path"])
            if t < 0:
                UsdGeom.Imageable(prim).MakeInvisible()
                continue
            d = min(wait, self.speed * t) if p["passed"] is None else wait + self.speed * (now - p["passed"])
            UsdGeom.Imageable(prim).MakeVisible()
            if d >= self.paths[p["name"]][-1][0]:
                # 경로 끝(빌드 때 실제 타이어 자리)에 닿았다. 숨긴 실제 타이어는 그 사이 벨트를 타고 멈춤 자리까지 가 있어서,
                # 여기서 프록시를 지우면 다른 타이어가 나타난 것처럼 보였다(2026-12-03 사용자). 실제 타이어의 현재 자세로
                # 같은 속도로 따라가 겹친 뒤에 넘긴다.
                if self._follow_real(p, prim, now):
                    arrived.append(tid)
                continue
            UsdGeom.Xformable(prim).GetOrderedXformOps()[0].Set(Gf.Vec3d(*self._at(p["name"], d)))
        return arrived

    def _live(self, name):
        """숨겨진 실제 타이어(휠 강체)의 현재 PhysX 자세: (위치 Vec3d, 회전 Quatd). 못 읽으면 None."""
        try:
            import omni.physx
            from pxr import Gf

            r = omni.physx.get_physx_interface().get_rigidbody_transformation(self.stations[name].wheel)
            if not r.get("ret_val"):
                return None
            q = r["rotation"]
            return Gf.Vec3d(*r["position"]), Gf.Quatd(q[3], Gf.Vec3d(q[0], q[1], q[2]))
        except Exception:
            return None

    def _follow_real(self, p, prim, now):
        """프록시를 실제 타이어 자세로 맞춘다. 겹치면(1 cm) True. 실제 자세를 못 읽으면 바로 True(예전 동작)."""
        from pxr import Gf, UsdGeom

        live = self._live(p["name"])
        if live is None:
            return True
        target, rot = live
        ops = UsdGeom.Xformable(prim).GetOrderedXformOps()
        pos = p.get("pos")
        if pos is None:
            pos = Gf.Vec3d(*self.paths[p["name"]][-1][1])
        step = self.speed * max(now - p.get("prev", now), 0.0)
        p["prev"] = now
        gap = target - pos
        dist = gap.GetLength()
        pos = target if dist <= max(step, 0.01) else pos + gap * (step / dist)
        p["pos"] = pos
        ops[0].Set(pos)
        if len(ops) < 2:
            ops = [ops[0], UsdGeom.Xformable(prim).AddOrientOp(UsdGeom.XformOp.PrecisionDouble)]
        ops[1].Set(rot)
        return (target - pos).GetLength() <= 0.01

    def _retire(self, tid):
        from pxr import UsdGeom

        p = self.proxies.pop(tid, None)
        if p is not None:
            UsdGeom.Imageable(self.stage.GetPrimAtPath(p["path"])).MakeInvisible()

    # ---------------------------------------------------------------- 실제 타이어
    def _set_real(self, name, enabled):
        """B1 위 실제 타이어(+휠)를 보이거나 숨긴다. 물리는 그대로 둔다: Play 중 RigidBodyEnabled를 껐다 켜면
        PhysX가 'Illegal BroadPhaseUpdateData'를 쏟아내고 시뮬레이션을 멈췄다(2026-12-01). 숨긴 동안에도 타이어는
        벨트 위에 가만히 있고, 장착 로봇은 cleared()가 참이 될 때까지 집지 않는다."""
        from pxr import UsdGeom

        s = self.stations[name]
        for path in (s.tire, s.wheel):
            prim = self.stage.GetPrimAtPath(path)
            if not prim:
                continue
            if enabled:
                UsdGeom.Imageable(prim).MakeVisible()
            else:
                UsdGeom.Imageable(prim).MakeInvisible()

    # ---------------------------------------------------------------- 매 스텝
    def step(self, now):
        for tid in self._move(now):
            name = self.proxies[tid]["name"]
            self._retire(tid)
            self._set_real(name, True)              # 통과한 타이어(또는 교체 타이어)가 B1 자리에 도착
            self.state[name] = "pass"
        actions = self.outlet.step(now)
        for kind, tid in actions:
            if tid not in self.proxies and kind not in ("replace",):
                continue
            name = self.proxies[tid]["name"] if tid in self.proxies else None
            if kind == "pass":
                if self.proxies[tid]["passed"] is None:
                    self.proxies[tid]["passed"] = now   # 판정 통과: 대기 자리에서 B1로 출발
            elif kind == "reject":
                self._retire(tid)
                self._set_real(name, False)
                self.state[name] = "reject"
                self.attempt[name] += 1
                self.next_slot = max(self.next_slot, now)
                self._launch(name)
                self.state[name] = "reject"         # 교체가 통과할 때까지 집지 않는다
        # 이 차의 모든 자리가 판정을 통과하면(불량 자리는 교체 타이어가 통과) CLOSE_AFTER_S 뒤 창을 닫는다(다음 차 판별 때
        # 다시 뜬다). B1 도착까지 기다리면 마지막 타이어가 벨트를 다 갈 때까지 창이 남았다(2026-12-03 사용자: 판정 끝 기준).
        if self.monitor is not None and self.state and all(self._judged(n) for n in self.state):
            done = self.__dict__.setdefault("_all_pass_t", now)
            if now - done >= CLOSE_AFTER_S:
                self.monitor.close()
                self.monitor = None
        if self.monitor is not None:
            try:
                self.monitor.update(self.outlet, now)
            except Exception as error:          # 창 오류로 공정이 멈추지 않게 한다
                print(f"[tire_inspection] 화면 갱신 실패: {error}")
                self.monitor = None
        return actions

    def _judged(self, name):
        """그 자리의 (마지막) 타이어가 판정을 통과했는가. B1 도착 여부와 무관하다(창 닫기용)."""
        if self.state.get(name) == "pass":
            return True
        return any(p["name"] == name and p["passed"] is not None for p in self.proxies.values())

    def cleared(self, side):
        """side 'L'/'R': 그 쪽 자리 타이어가 모두 통과했는가."""
        names = [n for n in ORDER if n.endswith(side) and n in self.stations]
        return all(self.state.get(n) == "pass" for n in names)

    def abort(self):
        """판별을 도중에 끈다: 프록시를 치우고 B1 실제 타이어를 모두 다시 보인다. 숨긴 채 두면 장착 손목 D405가 빈 벨트를 찍어
        집기 비전이 '구멍 후보 0'으로 실패하고, 시퀀서가 끝나 AMR이 B에서 허가를 못 받는다(2026-12-02)."""
        for tid in list(self.proxies):
            self._retire(tid)
        for name in ORDER:
            if name in self.stations:
                self._set_real(name, True)
                self.state[name] = "pass"
        try:
            self.close()
        except Exception as error:      # 닫기 실패로 공정이 멈추지 않게 한다
            print(f"[tire_inspection] 닫기 실패: {error}")

    def close(self):
        if self.monitor is not None:
            self.monitor.close()
            self.monitor = None
        self.outlet.close()
