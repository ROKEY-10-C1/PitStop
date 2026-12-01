"""장착 시험 셀(2026-12-01): 통합 셀 장면에서 장착 구간만 빠르게 돌린다.

통합 셀(omnigraph, run_fabric.sh)과 같은 장면·같은 제어 코드(cn7_common/mount)·같은 실제 센서(손목 D405 WHEEL_MODE, 레이저
프로파일러 레이캐스트)를 쓰고, AMR 이송·라이다·시퀀서·체결 로봇 동작은 뺀다. 차는 처음부터 B에 도킹해 있고 장착 로봇은 P+
(전륜 두 대: FL, FR)에서 시작한다. 반복은 wheel_mount_sim/bench/run_mount_test.sh.

    ~/isaacsim/python.sh wheel_mount_sim/mount_test.py --seed 3 [--gui] [--out DIR]

허브 설계값 오차(제어가 허브 정답에 기대지 않는지 확인, 기본 0): MOUNT_HUB_NOMINAL_MM(위치, 축마다 ±),
MOUNT_HUB_NOMINAL_DEG(축 기울기 ±), MOUNT_HUB_NOMINAL_PHASE_DEG(스터드 각도 ±).
결과: OUT/events.jsonl, 마지막 줄 RESULT {...}.
"""
import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE/"vision"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--side", choices=["both", "left", "right"], default="both")
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--out", default=None)
    ap.add_argument("--t-max", type=float, default=90.)
    args = ap.parse_args()
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": not args.gui, "width": 1600 if args.gui else 960,
                         "height": 900 if args.gui else 540, "multi_gpu": False})
    import numpy as np
    from cn7_common.mount import mount_control as MC
    env = MC.CellEnv(app, args.seed, gui=args.gui, video=False, out=args.out)
    # 실제 센서: 통합 셀(omnigraph/cell_runtime/sensors.py)과 같은 클래스
    from gripper_camera import GripperCamera
    from laser_profiler import LaserProfiler
    env.wrist = {lab: GripperCamera(app, env.stage, lab) for lab in env.cell.mount_arms}
    for cam in env.wrist.values():
        cam.sync = env.sync_proxies
    env.laser = {lab: LaserProfiler(env.stage, lab, np.random.default_rng([args.seed, k, 7]))
                 for k, lab in enumerate(env.cell.mount_arms)}
    prof = MC.Profile(False, None, None)
    front = env.stations(front=True)
    units = [MC.MountSide(env, lab, info, front[info["side"]], prof) for lab, info in env.cell.mount_arms.items()
             if args.side == "both" or args.side == lab.lower()]
    for u in units:
        u.command()
    env.warmup()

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
            env.tick([seq_tick]+[u.tick for u in units])
    except Exception as exc:
        print("ERROR", exc, flush=True)
        import traceback
        traceback.print_exc()
    env.finish(dict(wheels={k: v for u in units for k, v in u.results.items()}))
    env.cell.close()
    app.close()


if __name__ == "__main__":
    main()
