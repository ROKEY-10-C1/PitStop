"""독립 B→C 시험: SimulationApp → USD 세션 → World 물리 스텝 → Task 관측 → Controller.

제어와 물리 상태는 런타임 세션에서만 변경된다. GUI는 결괏값을 확인하도록
최종 프레임을 유지한다. --headless는 자동 검증용이다.
"""
import argparse
import json
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
GUI_RENDER_INTERVAL = 1. / 30.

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
    parser.add_argument("--through", choices=("FL", "FR", "front", "reload", "move", "full"), default="full")
    parser.add_argument("--fabric", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--compact-head", action=argparse.BooleanOptionalAction, default=True,
                        help="Use the compact five-axis head USD (default)")
    args = parser.parse_args()

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": args.headless, "multi_gpu": False})
    try:
        return run(app, args.headless, args.through, args.fabric, compact_head=args.compact_head)
    finally:
        app.close()


def run(app, headless, through, fabric=False, *, compact_head=False):
    import omni.usd
    if str(HERE.parent) not in sys.path:
        sys.path.insert(0, str(HERE.parent))          # fastening.py가 cn7_common을 import한다

    context = omni.usd.get_context()
    stage_name = "wheel_fasten_compact.usda" if compact_head else "wheel_fasten.usda"
    wait_for_play = False
    while True:
        code, restart = run_session(
            app, headless, through, context, wait_for_play, fabric, stage_name
        )
        if not restart:
            return code
        # SimulationApp.is_running()는 스테이지가 닫힌 동안 False다.
        # 다음 루프에서 먼저 원본을 열고, 새 스테이지에서 Play를 기다린다.
        wait_for_play = True


def run_session(app, headless, through, context, wait_for_play, fabric=False, stage_name="wheel_fasten.usda"):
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
        return _run_session(app, headless, through, context, wait_for_play, fabric, stage_name)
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


def _run_session(app, headless, through, context, wait_for_play, fabric, stage_name):
    import carb
    import omni.timeline
    from isaacsim.core.api import World
    from isaacsim.core.utils.viewports import set_camera_view
    from pxr import PhysxSchema
    from fastening import FastenCell, FastenController, FastenTask, author_phase_zero_home

    if not context.open_stage(str(HERE / stage_name)):
        raise RuntimeError(f"Could not load {stage_name}")
    while context.get_stage_loading_status()[2]:
        app.update()
    stage = context.get_stage()
    stage.SetEditTarget(stage.GetSessionLayer())
    for side, label in ((1, "Left"), (-1, "Right")):
        author_phase_zero_home(stage, f"/World/{label}FastenRobot", side)
    timeline = omni.timeline.get_timeline_interface()
    if wait_for_play:
        print("READY_FOR_PLAY", flush=True)
        player = carb.settings.get_settings()
        play_setting = "/app/player/playSimulations"
        play_before = player.get(play_setting)
        player.set_bool(play_setting, False)
        try:
            while app.is_running() and not timeline.is_playing():
                app.update()
        finally:
            restore_bool_setting(player, play_setting, play_before)
        if not app.is_running():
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
