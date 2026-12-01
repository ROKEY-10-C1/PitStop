"""Run the standalone, continuous CN7 vision ALIGN demo in Isaac Sim."""

import argparse
from contextlib import contextmanager
from pathlib import Path
import sys
from time import perf_counter

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("hub", "wheel"), default="hub", help="initial tracking target")
    args = parser.parse_args()

    import torch

    if not torch.cuda.is_available():
        parser.exit(1, "Vision ALIGN requires an NVIDIA GPU available to Isaac Sim for RGB-D rendering.\n")

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": False, "multi_gpu": False, "extra_args": [
        "--/app/asyncRendering=false", "--/app/asyncRenderingLowLatency=false",
    ]})
    try:
        run(app, args.mode)
    finally:
        app.close()


@contextmanager
def capture(camera_path, resolution):
    import omni.replicator.core as rep

    rep.orchestrator.set_capture_on_play(False)
    product = rep.create.render_product(str(camera_path), resolution, force_new=True)
    attached = []
    try:
        for name in ("rgb", "distance_to_image_plane"):
            annotator = rep.AnnotatorRegistry.get_annotator(name)
            annotator.attach([product.path])
            attached.append(annotator)
        yield attached
    finally:
        for annotator in reversed(attached):
            annotator.detach([product.path])
        product.destroy()


def run(app, mode):
    import carb
    import numpy as np
    import omni.physics.tensors as tensors
    import omni.replicator.core as rep
    import omni.timeline
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.utils.viewports import set_camera_view
    from pxr import PhysxSchema, UsdGeom, UsdPhysics

    from wheel_fasten_sim.fastening import FastenTask, Pose

    from vision_alignment_demo import scene, settings as cfg
    from vision_alignment_demo.hub_detection import estimate_hub
    from vision_alignment_demo.panel import Panel
    from vision_alignment_demo.tracking import Align, TargetFilter, world_target
    from vision_alignment_demo.wheel_detection import estimate_wheel

    context = omni.usd.get_context()
    context.new_stage()
    stage = context.get_stage()
    arm, base, camera, socket_phase, view_point = scene.build(stage, mode)
    align = Align(arm, base, socket_phase, view_point)
    relative = UsdGeom.XformCache().ComputeRelativeTransform(camera.GetPrim(), stage.GetPrimAtPath(cfg.FLANGE))[0]
    lens = np.array(relative.ExtractTranslation())
    optical_rotation = FastenTask._rotation_matrix(relative) @ np.diag([1., -1., -1.])
    width, height = cfg.RESOLUTION
    focal = width * camera.GetFocalLengthAttr().Get() / camera.GetHorizontalApertureAttr().Get()
    # OpenCV indexes pixel centers at integers. On an even image the optical
    # center lies halfway between its two central pixels.
    k = np.array([[focal, 0., (width - 1) / 2], [0., focal, (height - 1) / 2], [0., 0., 1.]])

    hz = PhysxSchema.PhysxSceneAPI.Get(stage, cfg.PHYSICS).GetTimeStepsPerSecondAttr().Get()
    tick = cfg.PHYSICS_STEPS_PER_FRAME / hz
    world = World(physics_dt=1 / hz, rendering_dt=tick, physics_prim_path=cfg.PHYSICS, set_defaults=False,
                  backend="numpy", device="cpu")
    world.get_physics_context().enable_fabric(False)
    set_camera_view(eye=[5.1, 3.4, 2.4], target=[3.12, 1.5, .95])
    timeline = omni.timeline.get_timeline_interface()
    drives = [UsdPhysics.DriveAPI.Get(stage.GetPrimAtPath(f"{cfg.ROBOT}/Joints/joint_{i}"), "angular")
              .GetTargetPositionAttr() for i in range(1, 7)]

    def command_arm(q):
        for drive, value in zip(drives, np.rad2deg(q)):
            drive.Set(float(value))

    panel = Panel(mode)
    selection = context.get_selection()
    selection.set_selected_prim_paths([cfg.TARGETS[mode]])
    settings = carb.settings.get_settings()
    play_key = "/app/player/playSimulations"
    previous_setting = settings.get_as_bool(play_key)
    world.reset()
    settings.set_bool(play_key, False)
    try:
        with capture(camera.GetPath(), cfg.RESOLUTION) as (rgb_stream, depth_stream):
            tracker = TargetFilter()
            sim = last_frame = command = None
            holding = False
            needs_hold = False
            fps = 0.
            while app.is_running() and context.get_stage() == stage:
                if panel.requested_mode != mode:
                    mode = panel.requested_mode
                    scene.set_mode(stage, mode)
                    selection.set_selected_prim_paths([cfg.TARGETS[mode]])
                    tracker = TargetFilter()
                    needs_hold = True
                    panel.clear(f"{mode.title()}  |  Acquiring")

                if not timeline.is_playing():
                    if timeline.is_stopped():
                        sim = None
                    tracker.missing()
                    needs_hold = True
                    last_frame = None
                    panel.show_state(f"{mode.title()}  |  Paused")
                    app.update()
                    continue

                if sim is None or not sim.is_valid:
                    sim = tensors.create_simulation_view("numpy")
                    joints = sim.create_articulation_view(cfg.ROBOT)
                    indices = [joints.shared_metatype.dof_names.index(f"joint_{i}") for i in range(1, 7)]
                    needs_hold = True

                if needs_hold:
                    q = np.asarray(joints.get_dof_positions()[0], dtype=float)[indices]
                    command = np.clip(q, arm.lower, arm.upper)
                    command_arm(command)
                    holding = True
                    needs_hold = False
                for _ in range(cfg.PHYSICS_STEPS_PER_FRAME):
                    world.step(render=False)

                # Manual PhysX steps finish before sampling joints. The render step holds
                # simulation time so both annotators use this same articulated pose.
                q = np.asarray(joints.get_dof_positions()[0], dtype=float)[indices]
                xyz, rotation, _ = arm.fk(np.zeros(3), q)[-1]
                flange = Pose(base.point(xyz), base.rotation @ rotation)
                optics = Pose(flange.point(lens), flange.rotation @ optical_rotation)
                rep.orchestrator.step(rt_subframes=cfg.RENDER_SUBFRAMES, delta_time=0., pause_timeline=False)
                if (context.get_stage() != stage or not timeline.is_playing()
                        or not sim.is_valid or panel.requested_mode != mode):
                    continue

                now = perf_counter()
                if last_frame is not None:
                    rate = 1. / max(now - last_frame, 1e-6)
                    fps = .8 * fps + .2 * rate if fps else rate
                last_frame = now
                rgb = np.asarray(rgb_stream.get_data())
                depth = np.asarray(depth_stream.get_data(), dtype=np.float32)
                target = errors = goal = None
                if (rgb.dtype == np.uint8 and rgb.shape in ((height, width, 3), (height, width, 4))
                        and depth.shape in ((height, width), (height, width, 1))
                        and np.any(np.isfinite(depth) & (depth > 0))):
                    rgb, depth = rgb[..., :3], depth.reshape(height, width)
                    stamp = round(now * 1e9)
                    result = (estimate_hub(rgb, depth, k, stamp, tracker.predicted_optical(optics)) if mode == "hub"
                              else estimate_wheel(depth, k, stamp))
                    panel.show_frame(rgb, depth, result, k)
                    if result.quality == "FULL":
                        target = tracker.update(world_target(result, optics))
                        message = "Hold · confirming pose change"
                    else:
                        tracker.missing()
                        message = f"Hold · {result.detected_feature_count}/5 features"
                else:
                    tracker.missing()
                    panel.clear("Hold · waiting for RGB-D")
                    message = "Hold · waiting for RGB-D"

                if target is not None:
                    errors = align.errors(target, flange, optics)
                    if errors.within_deadband():
                        message = "Aligned"
                    else:
                        goal = align.solve(target, q, flange)
                        message = "ALIGN" if goal is not None else "Hold · IK unavailable"
                if goal is not None:
                    command = align.interpolate(command, goal, tick)
                    command_arm(command)
                    holding = False
                elif not holding:
                    command = np.clip(q, arm.lower, arm.upper)
                    command_arm(command)
                    holding = True
                panel.show_state(f"{mode.title()}  |  {message}", target, errors, fps)
    finally:
        settings.set_bool(play_key, previous_setting)
        timeline.stop()


if __name__ == "__main__":
    main()
