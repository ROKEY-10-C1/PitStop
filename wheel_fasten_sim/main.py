"""Run standalone D455 vision fastening in Isaac Sim."""

import argparse
import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE.parent) not in sys.path:
    sys.path.insert(0, str(HERE.parent))

from wheel_fasten_sim.config import VISION_CORNER

WRITEBACK_KEYS = (
    "/physics/updateToUsd",
    "/physics/updateVelocitiesToUsd",
    "/physics/updateParticlesToUsd",
    "/physics/updateForceSensorsToUsd",
    "/physics/updateResidualsToUsd",
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Run without the Isaac Sim window")
    args = parser.parse_args()

    import torch

    if not torch.cuda.is_available():
        print('VISION_RESULT {"status": "FAILED", "reason": "RGB-D capture requires a CUDA-capable GPU"}',
              flush=True)
        return 1
    prepare_isaac_ros()

    from isaacsim import SimulationApp

    app = SimulationApp({
        "headless": args.headless,
        "multi_gpu": False,
        "extra_args": ["--/app/asyncRendering=false", "--/app/asyncRenderingLowLatency=false"],
    })
    try:
        return run(app, args.headless)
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

def run(app, headless):
    import omni.usd
    from isaacsim.core.utils.extensions import enable_extension

    try:
        enable_extension("isaacsim.ros2.bridge")
    except Exception as error:
        print(f"Could not enable vision monitor transport: {error}", file=sys.stderr, flush=True)
    app.update()

    from wheel_fasten_sim.vision import VisionPublisher

    context = omni.usd.get_context()
    wait_for_play = False
    monitor_process = None

    def start_monitor():
        nonlocal monitor_process
        try:
            if monitor_process is not None and monitor_process.poll() is None:
                return
            env = dict(os.environ)
            isaac_root = Path(env.get("ISAAC_PATH", Path.home() / "isaacsim")).resolve()
            env["LD_LIBRARY_PATH"] = os.pathsep.join(
                path for path in env.get("LD_LIBRARY_PATH", "").split(os.pathsep)
                if path and not Path(path).resolve().is_relative_to(isaac_root))
            for key in ("PYTHONPATH", "LD_PRELOAD", "PYTHONHOME", "QT_PLUGIN_PATH", "QT_QPA_PLATFORM_PLUGIN_PATH"):
                env.pop(key, None)
            monitor_process = subprocess.Popen([
                "/bin/bash", "-c", 'source /opt/ros/jazzy/setup.bash && exec /usr/bin/python3 -B "$1"',
                "cn7-fasten-monitor", str(HERE / "monitor.py"),
            ], env=env, stdin=subprocess.DEVNULL)
        except (OSError, ValueError, RuntimeError) as error:
            print(f"Could not start vision monitor: {error}", file=sys.stderr, flush=True)

    try:
        with VisionPublisher() as monitor:
            while True:
                code, restart = run_session(
                    app, headless, context, wait_for_play, monitor, None if headless else start_monitor)
                if not restart:
                    return code
                wait_for_play = True
    finally:
        try:
            if monitor_process is not None and monitor_process.poll() is None:
                monitor_process.terminate()
                try:
                    monitor_process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    monitor_process.kill()
                    monitor_process.wait(timeout=2)
        except (OSError, subprocess.SubprocessError) as error:
            print(f"Could not close vision monitor: {error}", file=sys.stderr, flush=True)


def run_session(app, headless, context, wait_for_play, monitor, start_monitor=None):
    import carb
    import omni.kit.app
    import omni.timeline
    from isaacsim.core.api import World
    from isaacsim.core.simulation_manager import SimulationManager

    settings = carb.settings.get_settings()
    before = {key: settings.get(key) for key in WRITEBACK_KEYS}
    manager = omni.kit.app.get_app().get_extension_manager()
    fabric_before = manager.is_extension_enabled("omni.physx.fabric")
    from wheel_fasten_sim.vision_session import run_session as run_vision

    try:
        return run_vision(app, context, headless, wait_for_play, VISION_CORNER, monitor, start_monitor)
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



if __name__ == "__main__":
    raise SystemExit(main())
