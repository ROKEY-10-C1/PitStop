"""Isaac Sim standalone publisher for the manual FL observation scene."""

import argparse
from array import array
from collections import Counter
from pathlib import Path
from time import perf_counter
import zlib

import config as cfg


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--resolution", nargs=2, type=int, default=cfg.RESOLUTION, metavar=("WIDTH", "HEIGHT"))
    parser.add_argument("--camera-hz", type=float, default=cfg.DEFAULT_HZ)
    parser.add_argument("--raw-depth", action="store_true", help="Publish standard uncompressed 32FC1 Depth.")
    parser.add_argument("--observation-distance", type=float, choices=tuple(cfg.OBSERVATION_JOINT_DEG),
                        default=cfg.DEFAULT_OBSERVATION_DISTANCE, help="Initial lens-to-stud distance in metres.")
    parser.add_argument("--vehicle-offset", nargs=3, type=float, default=(0., 0., 0.), metavar=("X", "Y", "Z"))
    args = parser.parse_args()
    if min(args.resolution) <= 0 or not 0 < args.camera_hz <= cfg.VIEWPORT_HZ:
        parser.error("Resolution must be positive and camera rate must be within (0, 15] Hz.")

    from isaacsim import SimulationApp

    # Choose the render queue before any viewport or Render Product is created.
    app = SimulationApp({"headless": False, "multi_gpu": False, "extra_args": [
        "--/app/asyncRendering=false",
        "--/app/asyncRenderingLowLatency=false",
    ]})
    try:
        run(app, args)
    finally:
        app.close()


def setup_scene(stage, offset, observation_distance):
    from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics

    live = stage.GetPrimAtPath("/World/Live")
    live.GetAttribute("xformOp:translate").Set(Gf.Vec3d(*offset))

    # Initialize the articulation and its drive targets together before the first physics step.
    # These settings are only authored into the vision experiment's session layer.
    for index, angle in enumerate(cfg.OBSERVATION_JOINT_DEG[observation_distance], start=1):
        path = f"{cfg.ROBOT}/Joints/joint_{index}"
        joint = UsdPhysics.RevoluteJoint.Get(stage, path)
        if not joint or not joint.GetLowerLimitAttr().Get() <= angle <= joint.GetUpperLimitAttr().Get():
            raise RuntimeError(f"Invalid observation angle {angle} degrees for {path}")
        joint_prim = joint.GetPrim()
        drive = UsdPhysics.DriveAPI.Get(joint_prim, "angular")
        drive.CreateTargetPositionAttr(angle)
        state = PhysxSchema.JointStateAPI.Apply(joint_prim, "angular")
        state.CreatePositionAttr(angle)
        state.CreateVelocityAttr(0.)

    # Session-only fixed joints preserve the authored temporary fit, including its gap.
    cache = UsdGeom.XformCache()
    for corner in ("FL", "FR"):
        root = f"/World/Live/{corner}"
        hub, wheel = (stage.GetPrimAtPath(f"{root}/{part}") for part in ("Hub", "Wheel"))
        relative = cache.GetLocalToWorldTransform(wheel) * cache.GetLocalToWorldTransform(hub).GetInverse()
        joint = UsdPhysics.FixedJoint.Define(stage, f"/World/VisionTemporaryFit_{corner}")
        joint.CreateBody0Rel().SetTargets([hub.GetPath()])
        joint.CreateBody1Rel().SetTargets([wheel.GetPath()])
        joint.CreateLocalPos0Attr(Gf.Vec3f(relative.ExtractTranslation()))
        joint.CreateLocalRot0Attr(Gf.Quatf(relative.ExtractRotationQuat().GetNormalized()))
        joint.CreateLocalPos1Attr(Gf.Vec3f(0.))
        joint.CreateLocalRot1Attr(Gf.Quatf(1.))
        joint.CreateCollisionEnabledAttr(False)
        joint.CreateExcludeFromArticulationAttr(True)


def tip_geometry(stage):
    import numpy as np
    from pxr import Gf, UsdGeom

    tips = []
    for index in range(cfg.COUNT):
        mesh = UsdGeom.Mesh.Get(stage, f"{cfg.ROOT}/Hub/Visual/Stud_{index}")
        points = np.asarray(mesh.GetPointsAttr().Get(), dtype=float)
        face = points[np.isclose(points[:, 2], points[:, 2].max(), atol=1e-7, rtol=0.)]
        center = face.mean(axis=0)
        diameter = 2 * np.linalg.norm(face[:, :2] - center[:2], axis=1).max()
        if not np.isclose(diameter, cfg.FACE_DIAMETER, atol=.0001):
            raise RuntimeError(f"Unexpected rendered stud cap diameter: {diameter} m")
        tips.append((mesh.GetPrim(), Gf.Vec3d(*center)))
    cache = UsdGeom.XformCache()
    world = np.array([list(cache.GetLocalToWorldTransform(prim).Transform(point)) for prim, point in tips])
    hub = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(cfg.ROOT + "/Hub")).GetInverse()
    local = np.array([list(hub.Transform(Gf.Vec3d(*point))) for point in world])
    expected = cfg.PATTERN + cfg.HUB_TO_STUD_CENTER
    if not np.allclose(local, expected, atol=.0002, rtol=0.):
        raise RuntimeError("Unexpected rendered Hub-to-Stud transform or vertex ordering")
    diameter = 2 * np.linalg.norm(world - world.mean(axis=0), axis=1).mean()
    if not np.isclose(diameter, cfg.PCD, atol=.0002):
        raise RuntimeError(f"Unexpected rendered PCD: {diameter} m")
    return tips


def snapshot(prim, tips):
    import numpy as np
    from pxr import UsdGeom

    cache = UsdGeom.XformCache()
    camera = cache.GetLocalToWorldTransform(prim)
    # USD camera looks down -Z with +Y up. ROS optical looks down +Z with +Y down.
    rotation = np.asarray(camera.ExtractRotationMatrix()).T @ np.diag([1., -1., -1.])
    points = np.array([list(cache.GetLocalToWorldTransform(p).Transform(x)) for p, x in tips])
    hub = cache.GetLocalToWorldTransform(prim.GetStage().GetPrimAtPath(cfg.ROOT + "/Hub"))
    return (np.asarray(camera.ExtractTranslation()), rotation, points,
            np.asarray(hub.ExtractRotationMatrix()).T, np.asarray(hub.ExtractTranslation()))


def run(app, args):
    import numpy as np
    import omni.replicator.core as rep
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.utils.extensions import enable_extension
    from isaacsim.core.utils.viewports import set_active_viewport_camera
    from pxr import PhysxSchema, UsdGeom

    enable_extension("isaacsim.ros2.bridge")
    enable_extension("omni.physx.supportui")
    app.update()
    import rclpy

    context = omni.usd.get_context()
    if not context.open_stage(str(Path(__file__).with_name("wrist_d455.usda"))):
        raise RuntimeError("Could not open wrist_d455.usda")
    while context.get_stage_loading_status()[2]:
        app.update()
    stage = context.get_stage()
    stage.SetEditTarget(stage.GetSessionLayer())
    prim = stage.GetPrimAtPath(cfg.CAMERA)
    if not prim.IsA(UsdGeom.Camera) or UsdGeom.GetStageMetersPerUnit(stage) != 1.:
        raise RuntimeError("Expected the D455 Camera prim in a metre-based stage.")
    setup_scene(stage, args.vehicle_offset, args.observation_distance)
    tips = tip_geometry(stage)
    hz = PhysxSchema.PhysxSceneAPI.Get(stage, "/World/Physics").GetTimeStepsPerSecondAttr().Get()
    world = World(physics_dt=1 / hz, rendering_dt=1 / cfg.VIEWPORT_HZ,
                  physics_prim_path="/World/Physics", set_defaults=False)
    # Read the same USD xforms used by the renderer, including Physics Inspector edits.
    world.get_physics_context().enable_fabric(False)
    world.reset()

    # An explicit square-pixel aperture for this render resolution. Keep the USD xform stack.
    lens = UsdGeom.Camera(prim)
    width, height = args.resolution
    horizontal = lens.GetHorizontalApertureAttr().Get()
    focal = lens.GetFocalLengthAttr().Get()
    if (lens.GetProjectionAttr().Get() != "perspective"
            or lens.GetHorizontalApertureOffsetAttr().Get() or lens.GetVerticalApertureOffsetAttr().Get()):
        raise RuntimeError("Expected a centered perspective optical camera.")
    lens.GetVerticalApertureAttr().Set(horizontal * height / width)
    f = width * focal / horizontal
    intrinsics = np.array([[f, 0., width / 2], [0., f, height / 2], [0., 0., 1.]])
    product = rep.create.render_product(cfg.CAMERA, tuple(args.resolution), force_new=True)
    capture = CameraCapture(context, product, rep)
    set_active_viewport_camera(cfg.CAMERA)
    # Let Hydra and the annotator graph initialize without stepping physics.
    for _ in range(2):
        world.render()

    rclpy.init()
    node = rclpy.create_node("cn7_vision_source")
    try:
        stream(app, context, stage, world, hz, prim, capture, intrinsics, tips, node, args)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        capture.close()
        product.destroy()



class CameraCapture:
    """Read both annotators in the NEW_FRAME callback for this render product."""

    def __init__(self, context, product, rep):
        import omni.graph.core as og
        import omni.syntheticdata._syntheticdata as syntheticdata
        import omni.usd

        self.og = og.Controller
        self.sdg = syntheticdata.acquire_syntheticdata_interface()
        self.path = product.path
        self.annotators = [
            rep.AnnotatorRegistry.get_annotator(name)
            for name in ("ReferenceTime", "rgb", "distance_to_image_plane")
        ]
        for annotator in self.annotators:
            annotator.attach([self.path])
        self.graph = self.og.graph("/Render/PostProcess/SDGPipeline")
        self.frame = None
        self.requested = False
        self.event = context.get_rendering_event_stream().create_subscription_to_pop_by_type(
            int(omni.usd.StageRenderingEventType.NEW_FRAME), self.on_frame,
            name="cn7.rgbd.capture", order=1000)

    def on_frame(self, event):
        if not self.requested:
            return
        data = self.sdg.parse_rendered_simulation_event(
            event.payload["product_path_handle"], event.payload["results"])
        if data[0] == self.path:
            self.og.evaluate_sync(graph_id=self.graph)
            ref, rgb, depth = (annotator.get_data() for annotator in self.annotators)
            self.frame = ref, rgb, depth
            if ref is not None and getattr(rgb, "size", 0) and getattr(depth, "size", 0):
                self.requested = False

    def read(self, render):
        self.frame = None
        self.requested = True
        try:
            # Allow newly attached annotators to populate without stepping physics.
            for _ in range(3):
                render()
                if not self.requested:
                    break
            return self.frame
        finally:
            self.requested = False

    def close(self):
        self.event = None
        for annotator in reversed(self.annotators):
            annotator.detach([self.path])

def stream(app, context, stage, world, hz, prim, capture, intrinsics, tips, node, args):
    import numpy as np
    from builtin_interfaces.msg import Time
    from geometry_msgs.msg import Pose, PoseArray, TransformStamped
    from rosgraph_msgs.msg import Clock
    from scipy.spatial.transform import Rotation
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image
    from tf2_ros import TransformBroadcaster

    rgb_pub = node.create_publisher(Image, cfg.RGB, cfg.image_qos())
    depth_pub = (node.create_publisher(Image, cfg.DEPTH, cfg.image_qos()) if args.raw_depth
                 else node.create_publisher(CompressedImage, cfg.COMPRESSED_DEPTH, cfg.image_qos()))
    info_pub = node.create_publisher(CameraInfo, cfg.INFO, cfg.image_qos())
    truth_pub = node.create_publisher(PoseArray, cfg.TRUTH, cfg.image_qos())
    clock_pub = node.create_publisher(Clock, "/clock", cfg.image_qos())
    broadcaster = TransformBroadcaster(node)
    width, height = args.resolution
    fx, fy, cx, cy = intrinsics[0, 0], intrinsics[1, 1], intrinsics[0, 2], intrinsics[1, 2]
    info = CameraInfo(width=width, height=height, distortion_model="plumb_bob", d=[0.] * 5,
                      k=intrinsics.ravel().tolist(), r=np.eye(3).ravel().tolist(),
                      p=[fx, 0., cx, 0., 0., fy, cy, 0., 0., 0., 1., 0.])
    info.header.frame_id = cfg.OPTICAL
    next_render = next_capture = tick = 0
    next_capture_wall = 0.
    render_ticks = hz / cfg.VIEWPORT_HZ
    capture_ticks = hz / args.camera_hz
    capture_period = 1. / args.camera_hz
    last_frame = None
    profile = dict(physics=0., rendering=0., publish=0.)
    captured = 0
    drops = Counter()
    start = perf_counter()
    start_tick = 0
    paused_at = None
    print(f"FASTEN_MODE FL | {width}x{height} | {args.camera_hz:g} Hz requested | physics {hz} Hz", flush=True)
    while app.is_running() and context.get_stage() == stage:
        if not world.is_playing():
            if world.is_stopped() and tick:
                clock_pub.publish(Clock(clock=Time()))
                next_render = next_capture = tick = start_tick = 0
                next_capture_wall = 0.
                last_frame = None
                profile = dict.fromkeys(profile, 0.)
                captured = 0
                drops.clear()
                start = paused_at = perf_counter()
            if paused_at is None:
                paused_at = perf_counter()
            world.render()
            continue

        if paused_at is not None:
            start += perf_counter() - paused_at
            paused_at = None
        tic = perf_counter()
        world.step(render=False)
        profile["physics"] += perf_counter() - tic
        tick += 1
        if tick < next_render:
            continue
        next_render += render_ticks
        now = perf_counter()
        # A fast physics loop can otherwise send several times the requested rate over DDS.
        due = tick >= next_capture and now >= next_capture_wall
        if due:
            next_capture = tick + capture_ticks
            next_capture_wall = now + capture_period
            before = snapshot(prim, tips)
        tic = perf_counter()
        if due:
            frame = capture.read(world.render)
        else:
            world.render()
        profile["rendering"] += perf_counter() - tic
        if not world.is_playing():
            continue

        seconds, ns = divmod(round(tick * 1_000_000_000 / hz), 1_000_000_000)
        stamp = Time(sec=seconds, nanosec=ns)
        clock_pub.publish(Clock(clock=stamp))
        if due:
            tic = perf_counter()
            ref, rgb, depth = frame if frame is not None else (None, None, None)
            ref_key = tuple(sorted(ref.items())) if isinstance(ref, dict) else ref
            rgb = np.asarray(rgb)
            depth = np.asarray(depth, dtype="<f4")
            after = snapshot(prim, tips)
            reason = ""
            if frame is None:
                reason = "no_render_event"
            elif ref_key is None or ref_key == last_frame:
                reason = "missing_or_repeated_reference"
            elif rgb.dtype != np.uint8 or rgb.shape not in ((height, width, 4), (height, width, 3)):
                reason = f"rgb_{rgb.dtype}_{rgb.shape}"
            elif depth.shape not in ((height, width), (height, width, 1)):
                reason = f"depth_{depth.shape}"
            elif any(not np.allclose(a, b, atol=1e-8, rtol=0.) for a, b in zip(before, after)):
                reason = "pose_changed_during_render"
            if reason:
                drops[reason] += 1
            else:
                last_frame = ref_key
                position, rotation, points, hub_rotation, hub_position = after
                tf = TransformStamped()
                tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, cfg.WORLD, cfg.OPTICAL
                tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = position.tolist()
                q = Rotation.from_matrix(rotation).as_quat().tolist()
                tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = q
                broadcaster.sendTransform(tf)

                truth = PoseArray()
                truth.header.stamp, truth.header.frame_id = stamp, cfg.WORLD
                hub_q = Rotation.from_matrix(hub_rotation).as_quat().tolist()
                # Keep the first five entries compatible with the stud-only stream.
                for point in (*points, hub_position):
                    pose = Pose()
                    pose.position.x, pose.position.y, pose.position.z = point.tolist()
                    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = hub_q
                    truth.poses.append(pose)
                truth_pub.publish(truth)
                info.header.stamp = stamp
                info_pub.publish(info)

                rgb_msg = Image(width=width, height=height, encoding="rgb8", step=3*width,
                                header=info.header)
                rgb_data = array("B")
                rgb_data.frombytes(np.ascontiguousarray(rgb[..., :3]))
                rgb_msg.data = rgb_data
                depth_bytes = np.ascontiguousarray(depth)
                if args.raw_depth:
                    depth_msg = Image(width=width, height=height, encoding="32FC1", step=4*width,
                                      header=info.header)
                    data = array("B")
                    data.frombytes(depth_bytes)
                else:
                    depth_msg = CompressedImage(header=info.header, format=cfg.DEPTH_FORMAT)
                    data = array("B", zlib.compress(depth_bytes, level=1))
                depth_msg.data = data
                rgb_pub.publish(rgb_msg)
                depth_pub.publish(depth_msg)
                captured += 1
            profile["publish"] += perf_counter() - tic

        if tick - start_tick >= 5 * hz:
            wall = perf_counter() - start
            print(f"RTF {(tick-start_tick)/hz/wall:.2f} | published {captured} ({captured/wall:.2f} Hz wall) "
                  f"dropped {sum(drops.values())} {dict(drops)} | "
                  + " ".join(f"{key}={value*1000:.0f}ms" for key, value in profile.items()), flush=True)
            start, start_tick = perf_counter(), tick
            profile = dict.fromkeys(profile, 0.)
            captured = 0
            drops.clear()


if __name__ == "__main__":
    main()
