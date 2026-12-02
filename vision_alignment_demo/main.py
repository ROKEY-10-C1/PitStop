"""Run the standalone, continuous CN7 vision ALIGN demo in Isaac Sim."""

import argparse
from contextlib import contextmanager
import json
from pathlib import Path
import sys
from time import perf_counter

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("hub", "wheel"), default="hub", help="initial tracking target")
    parser.add_argument("--resolution", nargs=2, type=int, metavar=("WIDTH", "HEIGHT"), default=(960, 720))
    parser.add_argument("--output", type=Path, default=Path.home() / "cn7-vision-recordings")
    parser.add_argument("--replay", type=Path, help="recording.json to replay and render anew")
    parser.add_argument("--mount-wheel", action="store_true",
                        help="show the hub with its wheel pre-assembled (FASTEN_MODE view)")
    args = parser.parse_args()
    if min(args.resolution) < 2:
        parser.error("--resolution requires width and height of at least 2 pixels")
    replay = None
    if args.replay:
        replay = json.loads(args.replay.read_text(encoding="utf-8"))
        if not replay.get("complete") or not replay.get("hub_trajectory"):
            parser.error("--replay requires a completed hub recording")

    import torch

    if not torch.cuda.is_available():
        parser.exit(1, "Vision ALIGN requires an NVIDIA GPU available to Isaac Sim for RGB-D rendering.\n")

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": False, "multi_gpu": False, "extra_args": [
        "--/app/asyncRendering=false", "--/app/asyncRenderingLowLatency=false",
    ]})
    try:
        run(app, "hub" if replay else args.mode, tuple(args.resolution), args.output, replay, args.mount_wheel)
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


def run(app, mode, resolution, output, replay=None, wheel_on_hub=False):
    import carb
    import numpy as np
    import omni.physics.tensors as tensors
    import omni.replicator.core as rep
    import omni.timeline
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.utils.viewports import set_camera_view
    from pxr import PhysxSchema, UsdGeom, UsdPhysics
    from scipy.spatial.transform import Rotation

    from wheel_fasten_sim.fastening import FastenTask, Pose

    from vision_alignment_demo import scene, settings as cfg
    from vision_alignment_demo.hub_detection import estimate_hub
    from vision_alignment_demo.panel import Panel
    from vision_alignment_demo.recording import Recording
    from vision_alignment_demo.tracking import Align, TargetFilter, world_target
    from vision_alignment_demo.wheel_detection import estimate_wheel

    context = omni.usd.get_context()
    context.new_stage()
    stage = context.get_stage()
    arm, base, camera, socket_phase, view_point = scene.build(stage, mode, resolution, wheel_on_hub)
    align = Align(arm, base, socket_phase, view_point)
    relative = UsdGeom.XformCache().ComputeRelativeTransform(camera.GetPrim(), stage.GetPrimAtPath(cfg.FLANGE))[0]
    lens = np.array(relative.ExtractTranslation())
    optical_rotation = FastenTask._rotation_matrix(relative) @ np.diag([1., -1., -1.])
    width, height = resolution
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

    reference = np.deg2rad([drive.Get() for drive in drives])
    record = None
    preparing = replay is not None
    replay_samples = replay["hub_trajectory"] if replay else ()
    replay_cursor = 0
    fixed_goal = np.asarray(replay["initial_joint_rad"]) if replay else reference

    def pose_row(xyz, rotation):
        return {"xyz_m": xyz.tolist(), "quaternion_xyzw": Rotation.from_matrix(rotation).as_quat().tolist()}

    def command_arm(q):
        for drive, value in zip(drives, np.rad2deg(q)):
            drive.Set(float(value))

    panel = Panel(mode)
    panel.record_button.enabled = replay is None
    selection = context.get_selection()
    selection.set_selected_prim_paths([cfg.TARGETS[mode]])
    settings = carb.settings.get_settings()
    play_key = "/app/player/playSimulations"
    previous_setting = settings.get_as_bool(play_key)
    world.reset()
    settings.set_bool(play_key, False)
    if replay:
        timeline.play()
    try:
        stable_ticks = record_tick = preparation_ticks = 0
        with capture(camera.GetPath(), resolution) as (rgb_stream, depth_stream):
            tracker = TargetFilter()
            sim = last_frame = command = None
            holding = False
            needs_hold = False
            fps = 0.
            while app.is_running() and context.get_stage() == stage:
                if panel.record_requested:
                    panel.record_requested = False
                    if record is None and not preparing and replay is None:
                        panel.requested_mode = "hub"
                        scene.reset_hub(stage)
                        selection.set_selected_prim_paths([cfg.TARGETS["hub"]])
                        tracker = TargetFilter()
                        preparing = True
                        stable_ticks = preparation_ticks = 0
                        panel.record_button.enabled = False
                        panel.record_state.text = "Moving to the reference view"

                fixed = preparing or record is not None
                if fixed:
                    panel.requested_mode = "hub"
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
                        stable_ticks = 0
                        if record is not None:
                            panel.record_state.text = f"Partial capture: {record.finish(False).parent.name}"
                            record = None
                            panel.record_button.enabled = replay is None
                            if replay:
                                return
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
                    if record is None:
                        command = np.clip(q, arm.lower, arm.upper)
                    if not fixed:
                        command_arm(command)
                    holding = True
                    needs_hold = False
                if preparing:
                    command = align.interpolate(command, fixed_goal, tick)
                    command_arm(command)
                    preparation_ticks += 1
                elif record is not None:
                    command_arm(command)
                    if replay:
                        while (replay_cursor + 1 < len(replay_samples)
                               and replay_samples[replay_cursor + 1]["sim_time_s"] <= record_tick * tick + 1e-9):
                            replay_cursor += 1
                        scene.set_hub_pose(stage, replay_samples[replay_cursor]["hub_world"])
                elapsed = record_tick * tick
                for _ in range(cfg.PHYSICS_STEPS_PER_FRAME):
                    world.step(render=False)
                if record is not None:
                    record_tick += 1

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

                if preparing:
                    stable_ticks = stable_ticks + 1 if np.max(np.abs(q - fixed_goal)) < np.deg2rad(.08) else 0
                    if stable_ticks * tick >= .5:
                        if replay:
                            expected = replay["initial_camera_world"]
                            delta = Rotation.from_quat(expected["quaternion_xyzw"]).inv() * Rotation.from_matrix(optics.rotation)
                            if (np.linalg.norm(optics.xyz - expected["xyz_m"]) > .001
                                    or delta.magnitude() > np.deg2rad(.2)):
                                raise RuntimeError("Replay camera did not return to the recorded initial pose")
                        command = fixed_goal.copy()
                        preparing = False
                        record = Recording(output, resolution, k, pose_row(optics.xyz, optics.rotation), command,
                                           duration_s=int(replay["duration_s"]) if replay else None,
                                           wheel_on_hub=wheel_on_hub,
                                           **({"segments": replay["segments"]} if replay and "segments" in replay else {}))
                        elapsed = 0.
                        record_tick = 0 if replay else 1
                        if replay:
                            # The next render is the first authored replay frame.
                            continue
                    elif preparation_ticks * tick >= 20:
                        if replay:
                            raise RuntimeError("Replay could not reach the reference view")
                        preparing = False
                        panel.record_button.enabled = True
                        panel.record_state.text = "Reference view did not settle"

                now = perf_counter()
                if last_frame is not None:
                    rate = 1. / max(now - last_frame, 1e-6)
                    fps = .8 * fps + .2 * rate if fps else rate
                last_frame = now
                rgb = np.asarray(rgb_stream.get_data())
                depth = np.asarray(depth_stream.get_data(), dtype=np.float32)
                target = errors = goal = None
                valid_pair = (rgb.dtype == np.uint8 and rgb.shape in ((height, width, 3), (height, width, 4))
                        and depth.shape in ((height, width), (height, width, 1))
                        and np.any(np.isfinite(depth) & (depth > 0)))
                if record is not None:
                    hub_xyz, hub_rotation, studs = scene.hub_ground_truth(stage)
                    record.save_sample(elapsed, pose_row(hub_xyz, hub_rotation),
                                       pose_row(optics.xyz, optics.rotation), studs,
                                       rgb[..., :3] if valid_pair else None,
                                       depth.reshape(height, width) if valid_pair else None)
                    panel.record_state.text = f"{max(0., record.duration_s - elapsed):.1f}s  |  {record.saved_count} frames"
                    if elapsed >= record.duration_s:
                        path = record.finish(True)
                        print(f"VISION_RECORDING {path}", flush=True)
                        panel.record_state.text = f"Saved {record.saved_count} frames: {path.parent.name}"
                        record = None
                        panel.record_button.enabled = replay is None
                        tracker = TargetFilter()
                        if replay:
                            return
                if valid_pair:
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
                    elif not fixed:
                        goal = align.solve(target, q, flange)
                        message = "ALIGN" if goal is not None else "Hold · IK unavailable"
                if fixed:
                    message = "Fixed camera"
                elif goal is not None:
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
        if record is not None:
            print(f"VISION_RECORDING_PARTIAL {record.finish(False)}", flush=True)


if __name__ == "__main__":
    main()
