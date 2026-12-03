"""통합 셀 체결 파트 반복 시험(로컬 전용, bench.sh로 실행).

omnigraph/run_headless.py를 수정하지 않고 그대로 돌린다(같은 장면·설비·체결 런타임·비전·명령 경로). 다른 점은:
- 그래프 ROS domain을 Play 전에 --domain으로 바꾼다(다른 셀·시퀀서와 섞이지 않게).
- 배출구 판별을 끈다(bench.sh: CN7_OUTLET_INSPECT=0).
- AMR 이동과 장착 로봇 단계 대신, 설비가 준비되면 물리 차(B 공칭 자리, 통합 셀 기본과 같음)에 휠을 허브 가조립
  자세(스터드-구멍 위상 일치, 축 방향 --wheel-gap-mm)로 옮기고 장착 결과를 mounted로 둔 뒤 설비를 B로 바꾼다.
- 체결 명령은 통합 셀 시퀀서와 같은 문자열을 런타임 receive로 넣는다(인터록·캐리지 이동·비전 그대로).
한 프로세스가 한 회를 하고 끝난다(bench.sh가 회마다 Isaac을 새로 띄움: 같은 프로세스에서 Stop → Play하면
physics.tensors 뷰가 무효가 되며 Isaac이 죽었다, 2026-12-02). 회마다 새 설비 시드(허브 회전각 0~72° 무작위).

기록(results/<시각>/runs.jsonl, 한 줄 = 한 회): 시드, 코너별 허브각·휠 안착, 비전(시도·프레임 품질·참값 대비
오차), 진입·안착 오차(참값), 상태별 시간, 결과·실패 사유. summary.md는 매 회 다시 쓴다(summarize.py).

게인(gains.py): 회마다 체결 로봇 관절 드라이브 값을 기록하고, 체결 제어 스텝마다 지령 FK 플랜지와 실제 플랜지의
차(추종 오차)·진입 위치 오차를 상태별로 남긴다. --gains로 후보 게인을 세션 레이어에 덮어쓰고, --step-test는
체결 대신 관절별 스텝 응답(Gain Tuner의 Step Function과 같은 지표)을 잰다.

비전 비교(bench.sh --vision=off·--compare=vision): CN7_FASTEN_VISION=0이면 통합 셀의 참값 체결(첫 접근 전 PARK
경유)로 돌고, 같은 시드의 비전 체결과 시간·정밀도를 비교한다.

차 어긋남(--car-offset-mm·--car-yaw-deg, bench.sh --sweep=car): 통합 셀이 AMR 위 차 어긋남(핀 틈 ±5 mm)을
반영할 때 쓰는 plant.seat_car로 물리 차·너클·허브를 B 공칭에서 옮긴 뒤 휠을 놓는다. 체결 로봇은 공칭 허브 앞에서
관측을 시작하므로, 비전이 어긋남을 찾아 맞추는지 본다(참값 체결은 실제 허브를 그대로 쓴다).
"""
import argparse
import builtins
import hashlib
import json
import os
import runpy
import subprocess
import sys
import time
import traceback

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gains  # noqa: E402

ap = argparse.ArgumentParser(description="통합 셀 체결 파트 반복 시험")
ap.add_argument("--map", required=True, help="cn7 map 저장소")
ap.add_argument("--out", required=True, help="결과 폴더")
ap.add_argument("--runs", type=int, default=5, help="전체 회수(bench.sh가 회마다 Isaac을 새로 띄운다)")
ap.add_argument("--run-index", type=int, default=1, help="이번 프로세스가 맡은 회 번호")
ap.add_argument("--corners", choices=("front", "all"), default="front",
                help="front: FL·FR 체결, all: 전륜 체결 → 장착 캐리지 P0 → 재장전 → 후륜 체결")
ap.add_argument("--domain", type=int, default=199, help="시험용 ROS 도메인")
ap.add_argument("--gui", action="store_true")
ap.add_argument("--capture-view", action="store_true", help="--gui에서 통합 셀 녹화 구도(고정 카메라·센서 창)로 띄운다")
ap.add_argument("--build", action="store_true", help="결과 폴더의 시험용 장면을 다시 빌드")
ap.add_argument("--settle", type=float, default=1.0, help="휠을 놓고 체결 명령까지 기다리는 물리 시간(s)")
ap.add_argument("--wheel-gap-mm", type=float, default=.1, help="휠을 놓는 축 방향 틈(허브 면에서 바깥)")
ap.add_argument("--run-timeout", type=float, default=None, help="한 회 물리 시간 상한(s), 기본 front 240 / all 600")
ap.add_argument("--label", default="")
ap.add_argument("--seed", type=int, help="설비 재현용 시드")
ap.add_argument("--depth-recovery", choices=("on", "off"), default="off")
ap.add_argument("--gains", choices=tuple(gains.PROFILES), default="asset", help="체결 로봇 관절 게인 후보(gains.py)")
ap.add_argument("--step-test", action="store_true", help="체결 대신 관절 스텝 응답만 잰다")
ap.add_argument("--step-amplitude", type=float, default=5., help="스텝 크기(°)")
ap.add_argument("--step-hold", type=float, default=.8, help="스텝마다 기록하는 물리 시간(s)")
ap.add_argument("--car-offset-mm", default="0,0",
                help="차의 B 공칭 대비 어긋남 dx,dy (AMR 기준 mm, 통합 셀 plant.seat_car와 같은 뜻)")
ap.add_argument("--car-yaw-deg", type=float, default=0., help="차의 B 공칭 대비 yaw 어긋남(°)")
args = ap.parse_args()
try:
    CAR_OFFSET_M = np.array([float(v) for v in args.car_offset_mm.split(",")]) / 1000.
    assert CAR_OFFSET_M.shape == (2,)
except (ValueError, AssertionError):
    ap.error("--car-offset-mm은 dx,dy 두 수(mm)")
CAR_ERROR = bool(np.any(CAR_OFFSET_M) or args.car_yaw_deg)
CAR_MOVE_TOL_MM = .5        # seat_car 뒤 허브가 기대 위치에서 이보다 벗어나면 그 회는 시험 오류로 끝낸다
VISION = os.environ.get("CN7_FASTEN_VISION", "1") == "1"
if not 0 <= args.domain <= 232:
    ap.error("--domain은 0 이상 232 이하여야 한다")
if args.seed is not None and not 0 <= args.seed < 2**31:
    ap.error("--seed must be between 0 and 2147483647")
TIMEOUT = args.run_timeout or (240. if args.corners == "front" else 600.)
HERE = os.path.dirname(os.path.abspath(__file__))
MAP = os.path.abspath(args.map)
OUT = os.path.abspath(args.out)
RUNS_PATH = os.path.join(OUT, "runs.jsonl")
SCENE_DIR = os.path.join(OUT, "scene")
BASE_SCENE = os.path.join(MAP, "scene", "wheel_cell.usda")


def say(*parts):
    print("BENCH", *parts, flush=True)


def jsonable(value):
    if isinstance(value, dict):
        return {str(k): jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [jsonable(v) for v in value]
    if isinstance(value, np.ndarray):
        return jsonable(value.tolist())
    if isinstance(value, (np.floating, float)):
        return None if not np.isfinite(value) else round(float(value), 4)
    if isinstance(value, (np.integer,)):
        return int(value)
    if isinstance(value, (str, int, bool)) or value is None:
        return value
    return str(value)


def git_state(path):
    def run(*cmd):
        return subprocess.run(["git", "-C", path, *cmd], capture_output=True, text=True).stdout.strip()
    diff = subprocess.check_output(["git", "-C", path, "diff", "--binary", "HEAD", "--"])
    return {"path": os.path.realpath(path), "commit": run("rev-parse", "HEAD"),
            "subject": run("log", "-1", "--format=%s"), "working_diff_sha256": hashlib.sha256(diff).hexdigest(),
            "dirty": [line for line in run("status", "--porcelain", "--untracked-files=no").splitlines() if line]}


def prepare_scene():
    """Use the same base USD while keeping generated files in the run directory."""
    from pxr import Sdf

    os.makedirs(SCENE_DIR, exist_ok=True)
    path = os.path.join(SCENE_DIR, "wheel_cell.usda")
    if os.path.isfile(path):
        return
    base = Sdf.Layer.FindOrOpen(BASE_SCENE)
    if base is None:
        raise RuntimeError(f"기준 장면을 열 수 없음: {BASE_SCENE}")
    wrapper = Sdf.Layer.CreateNew(path)
    wrapper.subLayerPaths = [base.identifier]
    wrapper.timeCodesPerSecond = base.timeCodesPerSecond
    wrapper.Save()


def write_meta():
    scene = {}
    paths = (BASE_SCENE, os.path.join(SCENE_DIR, "cell_scene.usda"), os.path.join(SCENE_DIR, "cell_overlay.usda"))
    for path in paths:
        if os.path.isfile(path):
            with open(path, "rb") as src:
                scene[path] = hashlib.sha256(src.read()).hexdigest()
    meta = {"started": time.strftime("%Y-%m-%d %H:%M:%S"), "args": vars(args), "timeout_s": TIMEOUT,
            "map": git_state(MAP), "scene": scene,
            "env": {k: v for k, v in os.environ.items() if k.startswith(("CN7_", "CELL_CONFIG"))}}
    with open(os.path.join(OUT, "meta.json"), "w") as f:
        json.dump(meta, f, ensure_ascii=False, indent=1)
    info = meta["map"]
    say("map %s%s %s" % (info["commit"][:8], " (수정 %d)" % len(info["dirty"]) if info["dirty"] else "",
                          info["subject"][:70]))


# ---------------------------------------------------------------------------------------------------- 시험
WHEELS = ("FL", "FR", "RL", "RR")


def rot_x(deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return np.array([[1., 0., 0.], [0., c, -s], [0., s, c]])



def quat_xyzw(R):
    from scipy.spatial.transform import Rotation
    return Rotation.from_matrix(R).as_quat()


def mat_xyzw(q):
    from scipy.spatial.transform import Rotation
    return Rotation.from_quat(q).as_matrix()


class Bench:
    def __init__(self):
        self.run = args.run_index - 1
        self.state = "wait_plant"
        self.patched = set()
        self.sub = None
        self.step_test = self.step_sub = None

    # ---- 장치 ----
    def start(self):
        import omni.kit.app
        self.sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
            self.tick, name="cn7_fasten_bench")
        say("시작: %d회, %s, domain %d, 결과 %s" % (args.runs, args.corners, args.domain, OUT))

    @staticmethod
    def runtime():
        entry = builtins.__dict__.get("_cn7_runtime", {}).get("/World/CellGraph")
        return entry[1] if entry else None

    def tick(self, _event):
        try:
            self._tick()
        except Exception:
            traceback.print_exc()
            say("오류: 시험 스크립트 예외 → 이번 회를 끝냄")
            self.finish("bench_error")

    def _tick(self):
        import omni.timeline
        tl = omni.timeline.get_timeline_interface()
        if self.state == "finished":
            return
        if not tl.is_playing():
            return
        rt = self.runtime()
        plant = rt.plant if rt is not None else None
        now = tl.get_current_time()
        if self.state == "wait_plant":
            if plant is not None and plant.state == "bound":
                if not os.path.isfile(os.path.join(OUT, "meta.json")):
                    write_meta()
                if args.step_test:
                    self.setup_step_test(rt, plant)
                elif CAR_ERROR:
                    self.seat_car(plant, now)
                else:
                    self.setup(rt, plant, now)
            elif plant is not None and plant.fault:
                self.rec = {"run": self.run + 1, "corners": {}}
                self.finish("plant_fault: %s" % plant.fault)
            return
        if plant is None:
            return
        if self.state == "seat_car":
            if now - self.t_seat >= .1:                            # 키네마틱 차의 새 자세가 PhysX에 반영된 뒤
                self.check_car(plant)
                self.setup(rt, plant, now)
            return
        if self.state == "step_test":
            if self.step_test.done:
                self.rec["step_test"] = self.step_test.summary()
                trace = os.path.join(OUT, "step_trace_%d.npz" % self.run)
                self.step_test.save_trace(trace)
                self.rec["step_trace"] = os.path.basename(trace)
                self.step_sub = None
                self.finish("done")
            elif now - self.t_place > 60.:
                self.finish("timeout (step test)")
            return
        if plant.fault:
            self.finish("plant_fault: %s" % plant.fault)
        elif self.state == "settle" and now - self.t_place >= args.settle:
            self.measure_seats(plant)
            self.t_cmd = now
            self.state = "running"
            for name in list(self.queues):
                self.send(name)
        elif self.state == "running":
            if all(not q for q in self.queues.values()) and not self.waiting:
                self.finish("command_failed" if self.rec.get("failed_commands") else "done")
            elif now - self.t_cmd > TIMEOUT:
                self.finish("timeout (%.0f s)" % TIMEOUT)

    # ---- 한 회 시작 ----
    def hub_positions(self, plant):
        api = plant.env.cell.api
        return {c: np.array(api.get_rigidbody_transformation(st.hub_path)["position"], float)
                for c, st in plant.stations.items()}

    def seat_car(self, plant, now):
        """통합 셀과 같은 plant.seat_car로 물리 차·허브를 B 공칭에서 (dx, dy, dyaw)만큼 옮긴다(AMR 기준)."""
        x0, y0, yaw0 = plant.deck()
        dyaw = np.radians(args.car_yaw_deg)
        c, s = np.cos(yaw0), np.sin(yaw0)
        shift = np.array([c * CAR_OFFSET_M[0] - s * CAR_OFFSET_M[1], s * CAR_OFFSET_M[0] + c * CAR_OFFSET_M[1], 0.])
        Rz = np.array([[np.cos(dyaw), -np.sin(dyaw), 0.], [np.sin(dyaw), np.cos(dyaw), 0.], [0., 0., 1.]])
        pivot = np.array([x0, y0, 0.])
        centre = np.mean(list(self.hub_positions(plant).values()), axis=0)
        if np.hypot(*(centre - pivot)[:2]) > 1.:                  # yaw 회전 중심이 차 아래 AMR이어야 한다
            raise RuntimeError("DockedAMR %s가 차 중심 %s에서 멂" % (pivot[:2].round(3), centre[:2].round(3)))
        self.hub_expected = {k: Rz @ (p - pivot) + pivot + shift for k, p in self.hub_positions(plant).items()}
        plant.hold_car()
        plant.seat_car(float(CAR_OFFSET_M[0]), float(CAR_OFFSET_M[1]), float(dyaw))
        self.t_seat, self.state = now, "seat_car"
        say("차 어긋남 적용: dx %+.1f mm, dy %+.1f mm, yaw %+.2f° (AMR %.3f, %.3f, %.2f°)" % (
            *(CAR_OFFSET_M * 1000), args.car_yaw_deg, x0, y0, np.degrees(yaw0)))

    def check_car(self, plant):
        moved = self.hub_positions(plant)
        error = {c: float(np.linalg.norm(moved[c] - p)) * 1000 for c, p in self.hub_expected.items()}
        self.car_check = {c: round(e, 3) for c, e in error.items()}
        if max(error.values()) > CAR_MOVE_TOL_MM:
            raise RuntimeError("seat_car 뒤 허브가 기대 위치와 다름(mm): %s" % self.car_check)

    def setup(self, rt, plant, now):
        from pxr import Usd
        self.run += 1
        self.rt, self.plant = rt, plant
        self.wall0 = time.perf_counter()
        corners = ("FL", "FR") if args.corners == "front" else WHEELS
        self.rec = {"run": self.run, "seed": int(getattr(plant.env, "seed", -1)), "corners": {},
                    "vision_mode": "vision" if VISION else "truth",
                    "car_error": {"offset_mm": (CAR_OFFSET_M * 1000.).round(3).tolist(), "yaw_deg": args.car_yaw_deg}}
        if CAR_ERROR:
            self.rec["car_error"]["hub_check_mm"] = self.car_check
        if args.seed is not None and args.seed != self.rec["seed"]:
            raise RuntimeError(f"설비 시드 불일치 (요청 {args.seed}, 실제 {self.rec['seed']})")
        for c in corners:
            self.rec["corners"][c] = {"frames": [], "states": [], "result": None}
        self.record_gains(plant)
        self.patch(rt, plant)
        with Usd.EditContext(plant.stage, plant.layer):
            for c in corners:
                self.place_wheel(plant, c)
                side = "L" if c.endswith("L") else "R"
                plant.units[side].results[c] = "mounted"           # 장착 판정 통과로 둔다(체결 인터록)
        with Usd.EditContext(plant.stage, plant.stage.GetSessionLayer()):
            plant.activate()                                       # B 도킹과 같은 교대(물리 차 보이기·설비 B)
        # 명령: 통합 셀 시퀀서와 같은 문자열(fasten_chain), 후륜은 장착 캐리지를 P0로 비킨 뒤
        self.queues, self.waiting, self.after = {}, {}, {}
        for side, (f, r) in (("left", ("FL", "RL")), ("right", ("FR", "RR"))):
            chain = [f"{f}:tighten"] + ([f"{f}:reload", f"{r}:tighten"] if args.corners == "all" else [])
            self.queues[f"fasten_{side}"] = chain
            if args.corners == "all":
                self.queues[f"rail_{side}"] = []
                self.after[(f"fasten_{side}", f"{f}:tighten")] = (f"rail_{side}", "P0:move")
        self.t_place = now
        self.state = "settle"
        say("회 %d/%d 시작: 시드 %s, 허브 %s" % (self.run, args.runs, self.rec["seed"], {
            c: v["hub_deg"] for c, v in self.rec["corners"].items()}))

    def record_gains(self, plant):
        self.rec["gain_profile"] = args.gains
        self.rec["gains"] = gains.read(plant.stage)                    # USD(자산) 값
        self.rec["gains_physx"] = gains.apply_physx(plant.env.sim_view, args.gains)
        say("체결 로봇 게인 %s: %s" % (args.gains, {s: v["after"] for s, v in self.rec["gains_physx"].items()}))

    def setup_step_test(self, rt, plant):
        """차·휠을 활성화하지 않고 두 체결 로봇의 관절 스텝 응답만 잰다."""
        from omni.physx import get_physx_interface
        self.run += 1
        self.rt, self.plant = rt, plant
        self.wall0 = time.perf_counter()
        self.rec = {"run": self.run, "seed": int(getattr(plant.env, "seed", -1)), "corners": {}, "mode": "step_test"}
        self.record_gains(plant)
        self.step_test = gains.StepTest(plant.stage, plant.env.sim_view, args.step_amplitude, args.step_hold)
        self.step_sub = get_physx_interface().subscribe_physics_step_events(self.step_test.on_physics_step)
        self.t_place = self.now()
        self.state = "step_test"
        say("회 %d/%d 스텝 응답 시작: 게인 %s, %.1f°, %.2f s" % (self.run, args.runs, args.gains,
                                                          args.step_amplitude, args.step_hold))

    def on_control(self, f, state, elapsed, track):
        rec = getattr(self, "rec", None)
        rec = rec["corners"].get(f.task.corner) if rec else None
        if rec is None or f.operation != "fasten" or track is None:
            return
        position = f.metrics.get("position_error_mm") if state in ("ALIGN", "ENGAGE") else None
        gains.add_sample(rec, state, elapsed, track, position)

    def patch(self, rt, plant):
        """런타임 상태 발행·비전 프레임·컨트롤러 상태 전이를 엿듣는다(동작은 바꾸지 않음)."""
        bench = self
        if id(rt) not in self.patched:
            self.patched.add(id(rt))
            original = rt.queue

            def queue(node, text):
                if text:
                    bench.on_state(node, text)
                return original(node, text)
            rt.queue = queue
        vcls = type(next(iter(plant.vision.values())))
        if not getattr(vcls, "_bench", False):
            vcls._bench = True
            estimate = vcls._estimate

            def _estimate(self, *a):
                out = estimate(self, *a)
                bench.on_frame(self.f.task.corner, self.attempt, self.log[-1] if self.log else "")
                return out
            vcls._estimate = _estimate
        fcls = type(next(iter(plant.fasten.values())))
        if not getattr(fcls, "_bench", False):
            fcls._bench = True
            enter = fcls.enter

            def _enter(self, state):
                enter(self, state)
                bench.on_enter(self, state)
            fcls.enter = _enter
            control = fcls.control

            def _control(self, obs):
                state, elapsed = self.state, self.elapsed
                try:
                    track = gains.control_sample(self, obs)
                except Exception:
                    track = None
                out = control(self, obs)
                try:
                    bench.on_control(self, state, elapsed, track)
                except Exception as error:
                    say("게인 기록 실패: %s" % error)
                return out
            fcls.control = _control

    def place_wheel(self, plant, corner):
        """휠·타이어를 허브 가조립 자세로: 휠 축 = 허브 축, 구멍 위상 = 스터드 위상, 허브 면에서 축 방향 gap."""
        from random import Random
        st = plant.stations[corner]
        api = plant.env.cell.api
        hub = api.get_rigidbody_transformation(st.hub_path)
        Rh, oh = mat_xyzw(hub["rotation"]), np.array(hub["position"], float)
        view = plant.env.sim_view.create_rigid_body_view([st.wheel, st.tire])
        T = np.array(view.get_transforms(), float)                  # px py pz qx qy qz qw
        Rw0, ow0 = mat_xyzw(T[0, 3:]), T[0, :3]
        Rt0, ot0 = mat_xyzw(T[1, 3:]), T[1, :3]
        Rw, ow = Rh.copy(), oh + Rh @ np.array([0., 0., args.wheel_gap_mm / 1000.])
        Rt, ot = Rw @ Rw0.T @ Rt0, ow + Rw @ (Rw0.T @ (ot0 - ow0))   # 타이어는 휠에 대한 상대 자세 유지
        new = np.array([[*ow, *quat_xyzw(Rw)], [*ot, *quat_xyzw(Rt)]], np.float32)
        idx = np.arange(2, dtype=np.int32)
        view.set_transforms(new, idx)
        view.set_velocities(np.zeros((2, 6), np.float32), idx)
        side = 1 if corner.endswith("L") else -1
        M = rot_x(-side * 90.).T @ Rh                                # corner.build_corner: Rx(-side·90)·Rz(angle)
        hub_deg = float(np.degrees(np.arctan2(M[1, 0], M[0, 0])) % 72.)
        top = (-side * 90.) % 72.                                    # 스터드가 12시인 허브각(왼 54, 오른 18)
        rec = self.rec["corners"][corner]
        rec["hub_deg"] = round(hub_deg, 3)
        rec["hub_from_top_deg"] = round((hub_deg - top + 36.) % 72. - 36., 3)
        rec["hub_deg_seed"] = round(Random(f"{self.rec['seed']}-{corner}-corner").uniform(0., 72.), 3)

    def measure_seats(self, plant):
        for c, rec in self.rec["corners"].items():
            rec["seat"] = self.wheel_on_hub(plant, c)

    @staticmethod
    def wheel_on_hub(plant, corner):
        """휠–허브 상대 자세(허브 좌표): 축 방향 틈, 반경 어긋남, 축 기울기, 위상."""
        api = plant.env.cell.api
        st = plant.stations[corner]
        h, w = (api.get_rigidbody_transformation(p) for p in (st.hub_path, st.wheel))
        Rh, Rw = mat_xyzw(h["rotation"]), mat_xyzw(w["rotation"])
        rel = Rh.T @ (np.array(w["position"]) - np.array(h["position"]))
        x = Rh.T @ Rw[:, 0]
        return {"axial_mm": round(float(rel[2]) * 1e3, 3),
                "radial_mm": round(float(np.hypot(rel[0], rel[1])) * 1e3, 3),
                "tilt_deg": round(float(np.degrees(np.arccos(np.clip(Rh[:, 2] @ Rw[:, 2], -1, 1)))), 4),
                "phase_deg": round(float((np.degrees(np.arctan2(x[1], x[0])) + 36.) % 72. - 36.), 3)}

    # ---- 명령 ----
    def cmd_node(self, name):
        for key, (robot, _) in self.rt.robots.items():
            if robot.name == name:
                return key
        raise KeyError(name)

    def send(self, name):
        queue = self.queues.get(name)
        if not queue or name in self.waiting:
            return
        cmd = queue.pop(0)
        self.waiting[name] = (cmd, self.now())
        self.rt.receive(self.cmd_node(name), cmd)
        say("  → %s %s" % (name, cmd))

    @staticmethod
    def now():
        import omni.timeline
        return omni.timeline.get_timeline_interface().get_current_time()

    def on_state(self, node, text):
        names = {state: robot.name for robot, state in self.rt.robots.values()}
        name = names.get(node)
        if name is None or name not in self.waiting:
            return
        cmd, t0 = self.waiting[name]
        parts = text.split(":")
        if ":".join(parts[:2]) != cmd or len(parts) < 3:
            return
        result = ":".join(parts[2:])
        if result == "busy" or result == "fail:not_ready":
            self.queues[name].insert(0, cmd)                       # 설비 준비 전: 다시 보낸다
            del self.waiting[name]
            return
        del self.waiting[name]
        corner, step = parts[0], parts[1]
        took = round(self.now() - t0, 2)
        say("  ← %s %s %s (%.1f s)" % (name, cmd, result, took))
        if step == "tighten" and corner in self.rec["corners"]:
            rec = self.rec["corners"][corner]
            f = self.plant.fasten[corner[-1]]
            rec["result"], rec["tighten_s"] = result, took
            rec["message"] = f.message
            rec["controller"] = jsonable({k: v for k, v in f.result().items()})
            rec["metrics"] = jsonable(f.metrics)
            self.record_vision_trace(corner, rec)
        if result != "done":
            self.rec.setdefault("failed_commands", []).append({"robot": name, "command": cmd, "result": result})
            self.queues[name] = []                                 # 그 쪽은 멈춘다(시퀀서와 같음)
            if name.startswith("fasten_"):
                self.queues[name.replace("fasten_", "rail_")] = []
            return
        follow = self.after.pop((name, cmd), None)
        if follow is not None:
            self.queues[follow[0]].append(follow[1])
            self.send(follow[0])
        self.send(name)

    def on_frame(self, corner, attempt, text):
        rec = self.rec["corners"].get(corner) if hasattr(self, "rec") else None
        if rec is not None:
            rec["frames"].append("%d:%s" % (attempt, text))

    def record_vision_trace(self, corner, rec):
        vision = getattr(self.plant, "vision", {}).get(corner[-1])
        trace = getattr(vision, "trace", {})
        if trace.get("corner") == corner:
            rec["vision_trace"] = jsonable(trace)

    def on_enter(self, f, state):
        if not hasattr(self, "rec"):
            return
        rec = self.rec["corners"].get(f.task.corner)
        if rec is None or f.operation != "fasten":
            return
        rec["states"].append([state, round(self.now(), 3)])
        try:
            if state == "APPROACH" and f.task.vision_target is not None and "vision" not in rec:
                rec["vision"] = self.vision_error(f)
                rec["vision"]["attempts"] = max((int(x.split(":")[0]) for x in rec["frames"]), default=None)
            elif state == "RUN_DOWN" and "entry" not in rec:
                rec["entry"] = self.score(f, "entry")
            elif state == "SEAT" and "seat_begin" not in rec:
                rec["seat_begin"] = self.score(f, "seat")
            elif state == "RETRACT" and "seat_truth" not in rec:
                rec["seat_truth"] = self.score(f, "seat")
                rec["seat_limit_mm"] = 1000 * f.config.seat_error
            elif state == "DONE" and "seat_after_retract" not in rec:
                rec["seat_after_retract"] = self.score(f, "seat")
                rec["wheel_final"] = self.wheel_on_hub(self.plant, f.task.corner)
        except Exception as error:
            rec.setdefault("bench_errors", []).append("%s: %s" % (state, error))

    @staticmethod
    def score(f, kind):
        from wheel_fasten_sim.vision import score
        return {k: round(v, 4) for k, v in score(f.task, kind).items()}

    @staticmethod
    def vision_error(f):
        """비전 목표(스터드 끝 5개·허브 축) − 참값."""
        from wheel_fasten_sim.vision import match_studs
        from wheel_fasten_sim.vision_geometry import angular_errors
        hub_v, tips_v = f.task.vision_target
        truth = f.task.observe(truth=True)
        tips_t = np.asarray(truth.tips, float)
        tips_v = match_studs(np.asarray(tips_v, float), tips_t)
        d = tips_v - tips_t
        outward = truth.hub.rotation[:, 2]
        lateral = d - np.outer(d @ outward, outward)
        tilt, twist = angular_errors(hub_v.rotation, truth.hub.rotation)
        return {"max_mm": round(float(np.max(np.linalg.norm(d, axis=1))) * 1e3, 4),
                "lateral_max_mm": round(float(np.max(np.linalg.norm(lateral, axis=1))) * 1e3, 4),
                "axial_mean_mm": round(float(np.mean(d @ outward)) * 1e3, 4),
                "center_mm": jsonable(np.round((tips_v.mean(0) - tips_t.mean(0)) * 1e3, 4)),
                "axis_deg": round(float(tilt), 4), "phase_deg": round(float(twist), 4)}

    # ---- 한 회 끝 ----
    def finish(self, end):
        rec = getattr(self, "rec", None) or {"run": self.run, "corners": {}}
        rec["end"] = end
        rec["wall_s"] = round(time.perf_counter() - getattr(self, "wall0", time.perf_counter()), 1)
        rec["sim_s"] = round(self.now(), 2)
        for name, (cmd, _) in getattr(self, "waiting", {}).items():
            corner = cmd.split(":")[0]
            c = rec["corners"].get(corner)
            if c is not None and c.get("result") is None:
                c["result"] = "unfinished (%s)" % end
                f = self.plant.fasten[corner[-1]] if getattr(self, "plant", None) else None
                if f is not None:
                    c["message"], c["controller_state"] = f.message, f.state
                    self.record_vision_trace(corner, c)
        with open(RUNS_PATH, "a") as out:
            out.write(json.dumps(jsonable(rec), ensure_ascii=False) + "\n")
        brief = {c: "%s %.1f° v%s" % (v.get("result"), v.get("hub_deg", float("nan")),
                                      (v.get("vision") or {}).get("max_mm"))
                 for c, v in rec["corners"].items()}
        say("회 %d 끝(%s, 실제 %.0f s): %s" % (rec["run"], end, rec["wall_s"], brief))
        try:
            sys.path.insert(0, HERE)
            import summarize
            summarize.write(OUT)
        except Exception as error:
            say("요약 실패: %s" % error)
        self.waiting, self.queues = {}, {}
        if hasattr(self, "rec"):
            del self.rec
        self.state = "finished"
        say("끝: %s" % os.path.join(OUT, "summary.md"))
        sys.stdout.flush()
        os._exit(0 if end == "done" else 1)


BENCH = Bench()


def main():
    os.makedirs(OUT, exist_ok=True)
    if args.seed is not None:
        os.environ["CN7_TEST_CELL_SEED"] = str(args.seed)
    os.environ.update(CN7_SCENE_DIR=SCENE_DIR, CN7_ROS_DOMAIN=str(args.domain), ROS_DOMAIN_ID=str(args.domain))
    import isaacsim
    original = isaacsim.SimulationApp

    class BenchApp(original):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            prepare_scene()
            from wheel_fasten_sim import pose_estimator         # map 8ffd812부터 기본 끔(통합 셀과 같게)
            pose_estimator.DEPTH_RECOVERY = args.depth_recovery == "on"
            BENCH.start()
    isaacsim.SimulationApp = BenchApp
    script = os.path.join(MAP, "omnigraph", "run_headless.py")
    sys.argv = [script, "--t-max", "1e9"] + (["--build"] if args.build else []) + \
               (["--gui", "--play"] if args.gui else []) + (["--capture-view"] if args.gui and args.capture_view else [])
    for path in (MAP, os.path.join(MAP, "omnigraph")):
        if path not in sys.path:
            sys.path.insert(0, path)
    runpy.run_path(script, run_name="__main__")


if __name__ == "__main__":
    main()
