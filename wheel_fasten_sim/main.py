"""독립 B→C 시험: SimulationApp → USD 세션 → World 물리 스텝 → Task 관측 → Controller.

제어와 물리 상태는 런타임 세션에서만 변경된다. GUI는 결괏값을 확인하도록
최종 프레임을 유지한다. --headless는 자동 검증용이다.
"""
import argparse
import json
import os
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE.parent) not in sys.path:
    sys.path.insert(0, str(HERE.parent))

from wheel_fasten_sim.config import GUI_RENDER_INTERVAL, VISION_CORNER

WRITEBACK_KEYS = (
    "/physics/updateToUsd",
    "/physics/updateVelocitiesToUsd",
    "/physics/updateParticlesToUsd",
    "/physics/updateForceSensorsToUsd",
    "/physics/updateResidualsToUsd",
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--vision", action="store_true", help="Fasten from the wrist D455 observation")
    args = parser.parse_args()
    if args.vision:
        import torch

        if not torch.cuda.is_available():
            print('VISION_RESULT {"status": "FAILED", "reason": "RGB-D capture requires a CUDA-capable GPU"}',
                  flush=True)
            return 1
        prepare_isaac_ros()

    from isaacsim import SimulationApp

    options = {"headless": args.headless, "multi_gpu": False}
    if args.vision:
        options["extra_args"] = ["--/app/asyncRendering=false", "--/app/asyncRenderingLowLatency=false"]
    app = SimulationApp(options)
    try:
        return run(app, args.headless, vision=args.vision)
    finally:
        app.close()


def prepare_isaac_ros():
    """Load Isaac's Python 3.11 Jazzy libraries before Kit starts."""
    root = Path(os.environ.get("ISAAC_PATH", Path.home() / "isaacsim"))
    lib = str(root / "exts/isaacsim.ros2.bridge/jazzy/lib")
    libraries = os.environ.get("LD_LIBRARY_PATH", "").split(os.pathsep)
    if libraries[0] != lib:
        env = dict(os.environ, ROS_DISTRO="jazzy",
                   LD_LIBRARY_PATH=os.pathsep.join([lib, *filter(None, libraries)]))
        env.setdefault("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")
        env.pop("AMENT_PREFIX_PATH", None)
        env["PYTHONPATH"] = os.pathsep.join(
            path for path in env.get("PYTHONPATH", "").split(os.pathsep)
            if path and not path.startswith("/opt/ros/"))
        os.execve(sys.executable, [sys.executable, "-B", *sys.argv], env)

def run(app, headless, through="full", fabric=True, *, vision=False):
    import omni.usd

    context = omni.usd.get_context()
    if vision:
        from isaacsim.core.utils.extensions import enable_extension

        enable_extension("isaacsim.ros2.bridge")
        app.update()
        from wheel_fasten_sim.vision import VisionPublisher

        with VisionPublisher() as monitor:
            return run_loop(app, context, headless, through, False, monitor)
    return run_loop(app, context, headless, through, fabric, None)


def run_loop(app, context, headless, through, fabric, monitor):
    wait_for_play = False
    while True:
        code, restart = run_session(app, headless, through, context, wait_for_play, fabric, monitor)
        if not restart:
            return code
        wait_for_play = True

def run_session(app, headless, through, context, wait_for_play, fabric=False, monitor=None):
    import carb
    import omni.kit.app
    import omni.timeline
    from isaacsim.core.api import World
    from isaacsim.core.simulation_manager import SimulationManager

    settings = carb.settings.get_settings()
    before = {key: settings.get(key) for key in WRITEBACK_KEYS}
    manager = omni.kit.app.get_app().get_extension_manager()
    fabric_before = manager.is_extension_enabled("omni.physx.fabric")
    try:
        if monitor is not None:
            from wheel_fasten_sim.vision_session import run_session as run_vision

            return run_vision(app, context, headless, wait_for_play, VISION_CORNER, monitor)
        return _run_session(app, headless, through, context, wait_for_play, fabric)
    finally:
        try:
            timeline = omni.timeline.get_timeline_interface()
            if not timeline.is_stopped():
                timeline.stop()
            World.clear_instance()
            if context.get_stage():
                context.close_stage()
        finally:
            SimulationManager.enable_fabric(fabric_before)
            for key, value in before.items():
                restore_bool_setting(settings, key, value)


def restore_bool_setting(settings, key, value):
    if value is None:
        settings.destroy_item(key)
    else:
        settings.set_bool(key, value)


def await_play(app):
    import carb
    import omni.timeline

    timeline = omni.timeline.get_timeline_interface()
    print("READY_FOR_PLAY", flush=True)
    player = carb.settings.get_settings()
    play_setting = "/app/player/playSimulations"
    play_before = player.get(play_setting)
    player.set_bool(play_setting, False)
    try:
        while app.is_running() and not timeline.is_playing():
            app.update()
        return app.is_running()
    finally:
        restore_bool_setting(player, play_setting, play_before)


def _run_session(app, headless, through, context, wait_for_play, fabric):
    import carb
    import omni.timeline
    from isaacsim.core.api import World
    from isaacsim.core.utils.viewports import set_camera_view
    from pxr import PhysxSchema
    from fastening import FastenCell, FastenController, FastenTask, author_phase_zero_home

    if not context.open_stage(str(HERE / "wheel_fasten_compact.usda")):
        raise RuntimeError("Could not load wheel_fasten_compact.usda")
    while context.get_stage_loading_status()[2]:
        app.update()
    stage = context.get_stage()
    stage.SetEditTarget(stage.GetSessionLayer())
    for side, label in ((1, "Left"), (-1, "Right")):
        author_phase_zero_home(stage, f"/World/{label}FastenRobot", side)
    timeline = omni.timeline.get_timeline_interface()
    if wait_for_play and not await_play(app):
        return 1, False
    scene = PhysxSchema.PhysxSceneAPI(stage.GetPrimAtPath("/World/Physics"))
    hz = scene.GetTimeStepsPerSecondAttr().Get()
    dt = 1. / hz

    world = World(
        physics_dt=dt,
        rendering_dt=GUI_RENDER_INTERVAL,
        physics_prim_path="/World/Physics",
        set_defaults=False
    )


    world.get_physics_context().enable_fabric(fabric)
    settings = carb.settings.get_settings()
    if fabric:
        for key in WRITEBACK_KEYS:
            settings.set_bool(key, False)

    print(f"FABRIC: {fabric}", flush=True)

    if not headless:
        set_camera_view(eye=[10., 7.5, 5.7], target=[4.1, 0., 1.0])
    controller = (FastenController(FastenTask(stage, through)) if through in ("FL", "FR")
                  else FastenCell(stage, through))
    robots = controller.controllers if isinstance(controller, FastenCell) else (controller,)
    for robot in robots:
        robot.task.retain_prefit()
    world.reset()
    if fabric:
        print(
            "USD_WRITEBACK:",
            {key: settings.get(key) for key in WRITEBACK_KEYS},
            flush=True
        )
    stop_requested = False

    def on_stop(_event):
        nonlocal stop_requested
        stop_requested = True

    # World.reset() 자체도 Stop을 발생시킬 수 있으므로 초기화 후 구독한다.
    stop_subscription = timeline.get_timeline_event_stream().create_subscription_to_pop_by_type(
        int(omni.timeline.TimelineEventType.STOP), on_stop
    )
    previous = None
    frame = 0

    wall_start = time.perf_counter()
    next_render = wall_start
    rendered_frames = 0

    prof = {
        "control": 0.0,
        "physics": 0.0,
        "render": 0.0
    }

    while app.is_running() and not stop_requested:
        if not world.is_playing():
            if headless or world.is_stopped():
                break
            app.update()
            continue

        # 1. 로봇 제어 연산
        tic = time.perf_counter()
        state = controller.update(dt)
        prof["control"] += time.perf_counter() - tic

        if state != previous:
            print(f"{through} {frame*dt:6.2f}s {state}", flush=True)
            previous = state

        if state in ("DONE", "FAILED"):
            break

        # 2. 물리 연산: 240Hz
        tic = time.perf_counter()
        # Isaac Sim 5.1의 render()가 GUI 프레임에서 Fabric을 갱신한다.
        world.step(render=False)
        prof["physics"] += time.perf_counter() - tic

        # 물리가 느린 구간에서도 고정 개수의 물리 스텝을 기다리지 않는다.
        if not headless:
            tic = time.perf_counter()
            if tic >= next_render:
                world.render()
                prof["render"] += time.perf_counter() - tic
                rendered_frames += 1
                next_render = tic + GUI_RENDER_INTERVAL

        frame += 1

        # 4. 물리 시간 5초마다 성능 출력
        if frame % max(1, round(5 * hz)) == 0:
            sim_time = frame * dt
            wall_time = time.perf_counter() - wall_start
            rtf = sim_time / max(wall_time, 1e-9)

            print(
                f"SPEED sim {sim_time:.1f}s "
                f"wall {wall_time:.1f}s x{rtf:.2f}",
                {k: round(v, 1) for k, v in prof.items()},
                flush=True
            )

    stopped = stop_requested or world.is_stopped()
    terminal = controller.state in ("DONE", "FAILED")
    sim_time = frame * dt
    wall_time = time.perf_counter() - wall_start
    rtf = sim_time / max(wall_time, 1e-9)

    print(
        f"PERF sim {sim_time:.2f}s "
        f"wall {wall_time:.2f}s "
        f"RTF {rtf:.3f}",
        flush=True
    )

    for name, elapsed in prof.items():
        percentage = 100 * elapsed / max(wall_time, 1e-9)
        print(
            f"  {name}: {elapsed:.2f}s ({percentage:.1f}%)",
            flush=True
        )
    if not headless:
        print(f"GUI render calls {rendered_frames} ({rendered_frames / max(wall_time, 1e-9):.1f}/s)",
              flush=True)

    if terminal:
        world.pause()
        if not headless:
            world.render()
    result = controller.result()
    if not terminal:
        result.update(state="STOPPED", message="Simulation stopped before completion")
    print("RESULT", json.dumps(result, ensure_ascii=False), flush=True)
    if not headless:
        while app.is_running():
            if stopped or stop_requested or world.is_stopped():
                del stop_subscription
                return int(controller.state != "DONE"), True
            if world.is_playing():
                world.pause()
            app.update()
    return int(controller.state != "DONE"), False


if __name__ == "__main__":
    raise SystemExit(main())
