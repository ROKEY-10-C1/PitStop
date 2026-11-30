"""Standalone mount bench (fixed cell, our part only): the entry point that used to be mount_control.main().

cn7_common/mount/mount_control.py is the control library (CellEnv plant side, MountSide robot); the OmniGraph rail cell
(omnigraph/cell_runtime) imports it directly. This file only runs it standalone for precision regression:
    ~/isaacsim/python.sh wheel_mount_sim/mount_bench.py [--seed N] [--car] [--car-dynamic] [--fasten] [--no-video]
(`python.sh wheel_mount_sim/mount_control.py ...` still works and calls this.)
"""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from cn7_common.mount import mount_control as MC  # noqa: E402


class StopProcess(Exception):
    """--fasten: the process stops (a fastening robot failed)."""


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
    ap.add_argument("--index-anyway", action="store_true", help="index A->B even if a front wheel failed (tests)")
    ap.add_argument("--car-dynamic", action="store_true", help="car body dynamic on the lift pads (AMR/lift held)")
    ap.add_argument("--car", action="store_true",
                    help="whole car: front wheels at dock A, fake index move A->B (+wheelbase), rear wheels at B")
    ap.add_argument("--fasten", action="store_true",
                    help="with --car: wheel_fasten_sim fastening robots — front nuts at B in parallel with the rear "
                         "mounting, reload while the car moves B->C (+wheelbase), rear nuts at C")
    args = ap.parse_args()
    if args.fasten:
        args.car = True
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
                  car_dynamic=True if args.car_dynamic else None, fasten=args.fasten,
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
    t_max = args.t_max or (300. if args.fasten else 200. if args.car else 120.)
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
    FC = {}                                 # side letter -> FastenController (--fasten)
    if args.fasten:
        from cn7_common.fasten import FastenController, FastenTask
        for side in ("L", "R"):
            FC[side] = FastenController(FastenTask(env.stage, "F"+side), autostart=False, return_to_park=False)

    def fasten_tick():
        for f in FC.values():
            before = f.state
            f.update(env.DT)
            if f.state != before:
                print("FASTEN", round(env.t, 2), f.task.corner, f.operation, f.state, flush=True)

    def fasten_wait(tag):
        while not all(f.state in ("DONE", "FAILED") for f in FC.values()):
            yield
        for f in FC.values():
            env.log_event(dict(t=round(env.t, 3), side="Fasten", event=f"{tag}_{f.task.corner}", **f.result()))
        failed = [f for f in FC.values() if f.state == "FAILED"]
        if failed:
            raise StopProcess(f"{tag}: " + "; ".join(f"{f.task.corner} {f.message}" for f in failed))

    def transport_holds(on):
        """Rear wheels held to their hubs for the B->C move (as FastenCell.begin_move), released at C."""
        reader = FC["L"].task
        cache = MC.UsdGeom.XformCache()
        for corner in ("RL", "RR"):
            path = f"/World/TransportHolds/{corner}"
            if on:
                root = env.ROOT+"/"+corner
                frame, wheel = (reader.get_world_pose(f"{root}/{part}", cache) for part in ("Hub", "Wheel"))
                FastenController.fixed_joint(env.stage, path, root+"/Hub", root+"/Wheel", frame, wheel).Set(True)
            else:
                MC.UsdPhysics.FixedJoint.Get(env.stage, path).GetJointEnabledAttr().Set(False)

    def sequence():
        """Phase-1 sequencer (phase 2 moves this into a ROS 2 node): front pair at A, index, rear pair at B."""
        for u in units:
            u.load(u.guarded(u.run_cycle()))
        while any(u.busy() for u in units):
            yield
        if not args.car:
            return
        if not args.index_anyway and not all(r == "mounted" for u in units for r in u.results.values()):
            env.log_event(dict(t=round(env.t, 3), side="Cell", event="index_held",
                               reason="front wheel not mounted", wheels={k: v for u in units for k, v in u.results.items()}))
            return
        env.log_event(dict(t=round(env.t, 3), side="Cell", event="index_start", dx_m=MC.process.WHEELBASE))
        yield from env.car_move(MC.process.WHEELBASE)
        env.log_event(dict(t=round(env.t, 3), side="Cell", event="index_done", car_dx_m=round(env.car_dx, 4)))
        rear = env.stations(front=False)
        for u in units:
            u.station = rear[u.side]
            u.result, u.fail_reason = "incomplete", None
            u.load(u.guarded(u.run_cycle()))
        for side, f in FC.items():             # B: front nuts in parallel with the rear mounting
            f.request_fasten("F"+side)
        while any(u.busy() for u in units):
            yield
        if not FC:
            return
        wheels = {k: v for u in units for k, v in u.results.items()}
        if not all(wheels.get(w) == "mounted" for w in ("RL", "RR")) and not args.index_anyway:
            env.log_event(dict(t=round(env.t, 3), side="Cell", event="index_held",
                               reason="rear wheel not mounted", wheels=wheels))
            return
        yield from fasten_wait("front_fastened")
        transport_holds(True)
        env.log_event(dict(t=round(env.t, 3), side="Cell", event="index_c_start", dx_m=MC.process.WHEELBASE))
        yield from env.car_move(MC.process.WHEELBASE)
        env.log_event(dict(t=round(env.t, 3), side="Cell", event="index_c_done", car_dx_m=round(env.car_dx, 4)))
        # reload at C, after the move (AGENTS.md: "2.720 m 추가 전진 → 재장전·후륜 체결"). Reloading spawns the nut
        # batch (new rigid bodies + joints); with Fabric on, that USD change while the car moved made PhysX re-read a
        # stale car pose and the car jumped 142 mm back on the lift pads (fx_fasten1, 2026-11-29).
        for f in FC.values():
            f.request_reload()
        yield from fasten_wait("reloaded")
        transport_holds(False)
        for side, f in FC.items():
            f.request_fasten("R"+side)
        yield from fasten_wait("rear_fastened")
        env.log_event(dict(t=round(env.t, 3), side="Cell", event="process_done"))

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
            env.tick([seq_tick]+[u.tick for u in units]+([fasten_tick] if FC else [])+extra)
    except StopProcess as exc:
        print("ERROR process", exc, flush=True)
        env.log_event(dict(t=round(env.t, 3), side="Cell", event="process_stopped", message=str(exc)))
    except Exception as exc:
        print("ERROR", exc, flush=True)
        import traceback
        traceback.print_exc()
    env.finish(dict(wheels={k: v for u in units for k, v in u.results.items()},
                    fasten={f.task.corner: f.result() for f in FC.values()} if FC else None))
    if args.gui and not args.close:
        while app.is_running():
            app.update()
    env.cell.close()
    app.close()


if __name__ == "__main__":
    main()
