"""장착 로봇 팔 게인 튜닝 시험 2: 공정 A/B (2026-12-02).

통합 셀 장면에서 장착 구간만 돈다(예전 장착 시험 셀 mount_test.py와 같은 구성: 같은 장면·같은 제어 cn7_common/mount·
같은 실제 센서 D405·레이저, 통합 셀과 같은 운반 속도 0.45). AMR 이송·라이다·시퀀서·체결 동작은 뺀다.
차는 B에 도킹, 장착 로봇 두 대가 P+에서 전륜 FL·FR을 장착한다. --gains로 팔 joint1..6 게인만 바꾼다.

    ~/isaacsim/python.sh wheel_mount_sim/gain_tune/mount_ab.py --seed 3 [--gui] [--gains C.json --cand zeta1] --out DIR
결과: OUT/events.jsonl(장착 이벤트 + gain_applied + gain_tracking), 마지막 줄 RESULT {...}.
gain_tracking: 단계(phase)별 팔 추종 오차 = |FK(명령 관절) − FK(실제 관절)|, 그리퍼 중심 기준 mm (명령은 정답이 아니라 제어기 자신의 값).
"""
import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
MOUNT = HERE.parent
sys.path.insert(0, str(MOUNT.parent))
sys.path.insert(0, str(MOUNT/"vision"))
sys.path.insert(0, str(HERE))

EVERY = 2       # 추종 오차 표본 간격(PhysX 스텝), 120 Hz


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--out", default=None)
    ap.add_argument("--t-max", type=float, default=90.)
    ap.add_argument("--gains", default=None, help="후보 게인 JSON (make_candidates.py 출력)")
    ap.add_argument("--cand", default="base")
    ap.add_argument("--windows", action="store_true",
                    help="GUI 캡처용: 통합 셀과 같은 손목 D405·레이저 창(omnigraph/cell_runtime/sensors.py MountSensors)을 띄운다")
    ap.add_argument("--shots", default=None,
                    help="GUI 캡처용: 이 폴더에 모든 뷰포트(메인·손목 창)를 0.5 s마다와 단계가 바뀔 때 PNG로 저장")
    ap.add_argument("--cam", default=None, help="GUI 캡처용: 메인 뷰 카메라(env.cams 이름: overview, left, hub_left, ...)")
    ap.add_argument("--accel", action="store_true",
                    help="move_line을 가속 제한 속도 프로파일로 덧씌운다(시험 전용, TS-24 6절): 속도를 smoothstep 램프로 올리고 내림")
    ap.add_argument("--ff", action="store_true",
                    help="팔 관절에 명령 궤적 속도를 목표 속도로 함께 넣는다(속도 피드포워드, 시험 전용 덧씌움)")
    args = ap.parse_args()
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": not args.gui, "width": 1600 if args.gui else 960,
                         "height": 900 if args.gui else 540, "multi_gpu": False})
    import numpy as np
    from cn7_common.mount import mount_control as MC
    import gains as G
    env = MC.CellEnv(app, args.seed, gui=args.gui, video=False, out=args.out)
    from gripper_camera import GripperCamera
    from laser_profiler import LaserProfiler
    env.wrist = {lab: GripperCamera(app, env.stage, lab) for lab in env.cell.mount_arms}
    for cam in env.wrist.values():
        cam.sync = env.sync_proxies
    env.laser = {lab: LaserProfiler(env.stage, lab, np.random.default_rng([args.seed, k, 7]))
                 for k, lab in enumerate(env.cell.mount_arms)}
    prof = MC.Profile(False, transfer_speed=.45)          # 통합 셀 plant.py와 같다
    front = env.stations(front=True)
    units = [MC.MountSide(env, lab, info, front[info["side"]], prof) for lab, info in env.cell.mount_arms.items()]
    if args.ff:
        import types

        def command_ff(self):
            """MountSide.command() + 팔 joint1..6 목표 속도 = 명령 관절의 스텝당 변화/DT (같은 PhysX 스텝에서 여러 번
            불려도 그 스텝의 값을 쓴다). 위치 명령은 그대로라 Kp 쪽은 같고, Kd 항만 q̇* − q̇가 된다."""
            k = self.env.step_i
            if getattr(self, "_ff_k", None) != k:
                self._ff_prev = getattr(self, "_ff_last", self.q[:6].copy())
                self._ff_k = k
            self._ff_last = self.q[:6].copy()
            type(self).command(self)
            v = np.array(self.av.get_dof_velocity_targets(), np.float32)
            v[0, :6] = (self.q[:6]-self._ff_prev)/self.env.DT
            self.av.set_dof_velocity_targets(v, self.IDX0)
    if args.accel:
        ACC_MAX, RAMP_MIN = .5, .2                       # m/s² 최대 가속, s 최소 램프 시간

        def move_line_accel(self, R_G, o0, o1, speed, stop=None):
            """MountSide.move_line과 같은 경로·IK(60 Hz 점, 그 사이 선형 보간)인데 경로 위치 s(t)만 가속 제한.
            속도 v(t)는 램프 Tr 동안 smoothstep(3x²−2x³)으로 0→v, 정속, 같은 모양으로 v→0(가속·저크 유한)."""
            o0, o1 = np.asarray(o0, float), np.asarray(o1, float)
            Lm = float(np.linalg.norm(o1-o0))
            v = float(speed)
            Tr = max(1.5*v/ACC_MAX, RAMP_MIN)              # smoothstep 램프 최대 가속 = 1.5·v/Tr
            if Lm < v*Tr:                                 # 짧은 이동: 정속 구간 없이 램프 둘
                v = Lm/Tr
            T = (Lm/v if v > 0 else 0.)+Tr

            def pos(t):
                """t초에 간 거리 비율. 올림 램프 거리 = v·Tr·(x³ − x⁴/2), 내림은 끝에서 거꾸로 본 같은 모양."""
                if Lm <= 0 or v <= 0:
                    return 1.
                if t <= Tr:
                    x = t/Tr
                    d = v*Tr*(x**3-x**4/2)
                elif t < T-Tr:
                    d = v*Tr/2+v*(t-Tr)
                else:
                    y = min(max((T-t)/Tr, 0.), 1.)
                    d = Lm-v*Tr*(y**3-y**4/2)
                return min(max(d/Lm, 0.), 1.)
            n = max(int(np.ceil(T*60)), 1)
            q_prev = self.q[:6].copy()
            sub_n = int(self.env.HZ/60)
            for i in range(1, n+1):
                o = o0+(o1-o0)*pos(i/60 if i < n else T)
                q_next = self.solve(R_G, o, q_prev)
                for j in range(1, sub_n+1):
                    self.q[:6] = q_prev+(q_next-q_prev)*j/sub_n
                    self.command()
                    yield
                    if stop and stop():
                        self.stopped_at = o
                        return
                q_prev = q_next
            self.stopped_at = o1
        MC.MountSide.move_line = move_line_accel
    for u in units:
        if args.ff:
            u.command = types.MethodType(command_ff, u)
        before = G.read(u)
        if args.cand != "base":
            g = json.loads(Path(args.gains).read_text())[args.cand]
            G.apply(u, g["kp_deg"], g["kd_deg"])
        u.event("gain_applied", cand=args.cand, ff=args.ff, accel=args.accel, before={k: [float(f"{x:.4g}") for x in v] for k, v in before.items()},
                **{k: [float(f"{x:.4g}") for x in v] for k, v in G.read(u).items()})
        u.command()
    env.warmup()
    extra = []
    if args.gui and args.windows:
        # 패키지 __init__(OmniGraph 런타임)은 읽지 않고 이 파일만(예전 장착 시험 셀 mount_test.py와 같은 방식)
        import importlib.util
        spec = importlib.util.spec_from_file_location("cn7_sensors", str(MOUNT.parent/"omnigraph"/"cell_runtime"/"sensors.py"))
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        sensors = mod.MountSensors(env.stage, {u.label[0]: u for u in units}, True, cams=env.wrist, lasers=env.laser)
        extra.append(sensors.step)
    if args.gui and args.shots:
        import os
        from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
        from omni.kit.viewport.window import get_viewport_window_instances
        os.makedirs(args.shots, exist_ok=True)
        main_vp = get_active_viewport()
        if args.cam:
            main_vp.camera_path = env.cams[args.cam]
        main_vp.resolution = (1920, 1080)
        print("SHOTS cams", sorted(env.cams), flush=True)
        last = {"t": -1., "ph": {}}

        def shooter():
            ph = {u.label: u.phase for u in units}
            changed = [f"{k}-{v}" for k, v in ph.items() if last["ph"].get(k) != v]
            if env.t-last["t"] < .5 and not changed:
                return
            last["t"], last["ph"] = env.t, ph
            tag = "%06.2f_%s" % (env.t, "_".join(changed) or "tick")
            for w in get_viewport_window_instances():
                vp = getattr(w, "viewport_api", None)
                if vp is None or not w.visible:
                    continue
                name = "".join(c if c.isalnum() else "_" for c in w.title)[:40]
                capture_viewport_to_file(vp, os.path.join(args.shots, f"{tag}__{name}.png"))
        extra.append(shooter)

    off = {}
    for u in units:
        Rf, of = u.pose(u.prefix+"/Arm/link6")
        RG, oG = u.grip_frame()
        off[u.label] = Rf.T@(oG-of)
    track = {u.label: {} for u in units}
    n = [0]

    def sampler():
        n[0] += 1
        if n[0] % EVERY:
            return
        for u in units:
            q = np.array(u.av.get_dof_positions()[0, :6], float)
            pc, Rc = u.ik.compute_forward_kinematics("link6", np.asarray(u.q[:6], float))
            pm, Rm = u.ik.compute_forward_kinematics("link6", q)
            e = np.linalg.norm((np.asarray(pc)+np.asarray(Rc)@off[u.label])-(np.asarray(pm)+np.asarray(Rm)@off[u.label]))
            track[u.label].setdefault(u.phase, []).append(e*1000)

    def sequence():
        for u in units:
            u.load(u.guarded(u.run_cycle()))
        while any(u.busy() for u in units):
            yield

    seq = sequence()
    done = [False]

    def seq_tick():
        if not done[0]:
            try:
                next(seq)
            except StopIteration:
                done[0] = True
    try:
        while env.t < args.t_max and not done[0]:
            env.tick([sampler, seq_tick]+[u.tick for u in units]+extra)
    except Exception as exc:
        print("ERROR", exc, flush=True)
        import traceback
        traceback.print_exc()
    for u in units:
        stats = {ph: dict(max_mm=round(float(np.max(v)), 4), p95_mm=round(float(np.percentile(v, 95)), 4),
                          mean_mm=round(float(np.mean(v)), 4), n=len(v)) for ph, v in track[u.label].items() if v}
        env.log_event(dict(t=round(env.t, 3), side=u.label, wheel=u.station.name, event="gain_tracking",
                           cand=args.cand, phases=stats))
    env.finish(dict(wheels={k: v for u in units for k, v in u.results.items()}, gain_cand=args.cand))
    env.cell.close()
    app.close()


if __name__ == "__main__":
    main()
