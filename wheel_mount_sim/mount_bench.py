"""Standalone mount bench (our part only): the entry point that used to be mount_control.main().

cn7_common/mount/mount_control.py is the control library (CellEnv plant side, MountSide robot); the OmniGraph rail cell
(omnigraph/cell_runtime) imports it directly. This file only runs it standalone for precision regression, in the rail
cell scene (scene/cell_scene.usda): the car docked at B, the mount robots at P+, front pair from the flat belt.
The whole car (P+ front -> P0 rear, fastening at F/R) runs in the rail cell itself: ./omnigraph/run.sh.
    ~/isaacsim/python.sh wheel_mount_sim/mount_bench.py [--seed N] [--side both|left|right] [--car-dynamic] [--no-video]
(`python.sh wheel_mount_sim/mount_control.py ...` still works and calls this.)
"""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from cn7_common.mount import mount_control as MC  # noqa: E402


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--side", choices=["both", "left", "right"], default="both")
    ap.add_argument("--basic", action="store_true")
    ap.add_argument("--speed", type=float, default=None)
    ap.add_argument("--transfer-speed", type=float, default=None)
    ap.add_argument("--no-video", action="store_true")
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--close", action="store_true", help="GUI도 끝나면 닫는다(반복 벤치 wheel_mount_sim/bench)")
    ap.add_argument("--out", default=None)
    ap.add_argument("--stop-after", default=None)
    ap.add_argument("--diag", action="store_true")
    ap.add_argument("--replay", default=None, metavar="RUN_DIR")
    ap.add_argument("--replay-video", default=None, metavar="RUN_DIR",
                    help="render RUN_DIR/replay.npz headless to GIF/MP4 (MOUNT_CAMS=cam1,cam2 to choose views)")
    ap.add_argument("--t0", type=float, default=0.)
    ap.add_argument("--t1", type=float, default=None)
    ap.add_argument("--tag", default="video")
    ap.add_argument("--t-max", type=float, default=None)
    ap.add_argument("--car-dynamic", action="store_true", help="car body dynamic on the lift pads (AMR/lift held)")
    args = ap.parse_args()
    if args.replay:
        args.gui, args.no_video = True, True
    if args.replay_video:
        args.no_video = False
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": not args.gui, "width": 1600 if args.gui else 960,
                         "height": 900 if args.gui else 540, "renderer": "RayTracedLighting", "anti_aliasing": 1,
                         "multi_gpu": False})
    env = MC.CellEnv(app, args.seed, gui=args.gui, video=not args.no_video, diag=args.diag,
                  replay=bool(args.replay or args.replay_video), stop_after=args.stop_after,
                  car_dynamic=True if args.car_dynamic else None,
                  out=args.out or (str(Path(args.replay_video)/"_replay_tmp") if args.replay_video else None))
    if args.replay_video:
        MC.replay_video(env, args.replay_video, args.t0, args.t1, tag=args.tag)
        app.close()
        return
    if args.replay:
        MC.replay(env, args.replay)
        app.close()
        return
    import os
    if os.environ.get("MOUNT_PICK_CAMERA", "0") == "1":
        # 반복 벤치 C 단계: 장착 그리퍼 손목 카메라(D405 모델) + WHEEL_MODE (wheel_mount_sim/vision)
        sys.path.insert(0, str(HERE/"vision"))
        from gripper_camera import GripperCamera
        env.wrist = {lab: GripperCamera(app, env.stage, lab) for lab in env.cell.mount_arms}
        for cam in env.wrist.values():
            cam.sync = env.sync_proxies
    wrist_view = None
    if os.environ.get("MOUNT_FIG_DIR") and getattr(env, "writers", None):
        # 발표용 카메라 둘(그리퍼 뒤, 그리퍼–휠 틈 옆): 측정 순간 PNG(side_align._figure)
        sys.path.insert(0, str(HERE/"vision"))
        from gripper_camera import FigureCams
        env.fig_cams = FigureCams(env)
    if os.environ.get("MOUNT_LASER_REAL", "0") == "1":
        # 반복 벤치 C 단계: 그리퍼 레이저 프로파일러 2대(실제 빔 레이캐스트, wheel_mount_sim/vision/laser_profiler.py)
        sys.path.insert(0, str(HERE/"vision"))
        import numpy as _np
        from laser_profiler import LaserProfiler
        env.laser = {lab: LaserProfiler(env.stage, lab, _np.random.default_rng([args.seed, k, 7]))
                     for k, lab in enumerate(env.cell.mount_arms)}
    prof = MC.Profile(args.basic, args.speed, args.transfer_speed)
    front = env.stations(front=True)
    units = [MC.MountSide(env, lab, info, front[info["side"]], prof) for lab, info in env.cell.mount_arms.items()
             if args.side == "both" or args.side == lab.lower()]
    t_max = args.t_max or 120.
    for u in units:
        u.command()
    env.warmup()
    extra = []
    if getattr(env, "wrist", None) and args.gui:
        # GUI 화면 셋: 옆모습(메인) + 왼쪽 손목 카메라 RGB·깊이. 손목 카메라는 그리퍼를 따라간다(보기용, 측정은 grab)
        from gripper_camera import WristView
        wrist_view = WristView(env.wrist["Left"], side_camera=env.cams.get("left") and "/World/MountCams/Left")
        env.wrist_view = wrist_view
        by_label = {u.label: u for u in units}

        def follow_wrists(n=[0]):
            n[0] += 1
            if n[0] % 4:
                return
            for lab, cam in env.wrist.items():
                if lab in by_label:
                    cam.follow(*by_label[lab].grip_frame())
                    if getattr(env, "laser", None):
                        env.laser[lab].follow(*by_label[lab].grip_frame())   # 빔은 측정할 때만 켜짐
            wrist_view.update()
        extra.append(follow_wrists)

    def sequence():
        """Front pair at B (robots at P+)."""
        for u in units:
            u.load(u.guarded(u.run_cycle()))
        while any(u.busy() for u in units):
            yield

    seq = sequence()
    seq_done = [False]

    def seq_tick():
        if not seq_done[0]:
            try:
                next(seq)
            except StopIteration:
                seq_done[0] = True
    try:
        while env.t < t_max and not seq_done[0]:
            env.tick([seq_tick]+[u.tick for u in units]+extra)
    except Exception as exc:
        print("ERROR", exc, flush=True)
        import traceback
        traceback.print_exc()
    env.finish(dict(wheels={k: v for u in units for k, v in u.results.items()}))
    if args.gui and not args.close:
        while app.is_running():
            app.update()
    env.cell.close()
    app.close()


if __name__ == "__main__":
    main()
