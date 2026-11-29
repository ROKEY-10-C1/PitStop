"""ROS 2 Jazzy/OpenCV live monitor. Run with the system Python."""

import argparse
from collections import OrderedDict
from functools import lru_cache
from time import monotonic
import zlib

import cv2
import message_filters
import numpy as np
import rclpy
from PIL import Image as PillowImage, ImageDraw, ImageFont
from geometry_msgs.msg import PoseArray
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from tf2_ros import Buffer, TransformException, TransformListener

import config as cfg
from evaluator import evaluate, to_world
from pose_estimator import PoseResult, estimate, project

GREEN, RED, YELLOW, BLUE = (100, 226, 58), (90, 92, 249), (52, 216, 255), (247, 171, 76)
WHITE, MUTED = (232, 235, 240), (155, 163, 176)
WINDOW = "CN7 | 스터드 자세 추정 모니터"
KOREAN_FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
MODE_NAMES = {
    cfg.ObservationMode.FASTEN: "체결 검사",
    cfg.ObservationMode.HUB: "허브 관측",
    cfg.ObservationMode.WHEEL: "휠 관측",
}


def nanoseconds(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def decode(image, dtype, channels):
    itemsize = np.dtype(dtype).itemsize
    endian = ">" if image.is_bigendian else "<"
    if image.step < image.width * channels * itemsize or len(image.data) != image.height * image.step:
        raise ValueError(f"Malformed {image.encoding} image")
    shape = (image.height, image.width, channels)
    return np.ndarray(shape, np.dtype(dtype).newbyteorder(endian), buffer=image.data,
                      strides=(image.step, itemsize * channels, itemsize))


def decode_depth(image, shape):
    if isinstance(image, Image):
        if image.encoding != "32FC1":
            raise ValueError("Expected 32FC1 Depth")
        return decode(image, "f4", 1)[..., 0]
    if image.format != cfg.DEPTH_FORMAT:
        raise ValueError("Unsupported compressed Depth format")
    size = shape[0] * shape[1] * 4
    decoder = zlib.decompressobj()
    data = decoder.decompress(image.data, size + 1)
    if len(data) != size or not decoder.eof or decoder.unused_data:
        raise ValueError("Compressed Depth does not match the RGB grid")
    return np.frombuffer(data, "<f4").reshape(shape)


@lru_cache(maxsize=2)
def dashboard_font(size):
    return ImageFont.truetype(KOREAN_FONT, size, index=1)


def pixel(point):
    return tuple(np.rint(point).astype(int))


def depth_view(depth):
    valid = np.isfinite(depth) & (depth > 0)
    color = np.zeros(depth.shape, np.uint8)
    if np.any(valid):
        sample = depth[::4, ::4]
        sample = sample[np.isfinite(sample) & (sample > 0)]
        lo, hi = np.percentile(sample if sample.size else depth[valid], (3, 97))
        color[valid] = (255 * np.clip((depth[valid]-lo) / max(hi-lo, 1e-6), 0., 1.)).astype(np.uint8)
    view = cv2.applyColorMap(color, cv2.COLORMAP_TURBO)
    view[~valid] = (20, 23, 29)
    return view


def annotate(rgb, depth, optical, k, truth_camera):
    left, right = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), depth_view(depth)
    for index, feature in enumerate(optical.features):
        cv2.ellipse(left, feature.ellipse, GREEN, 1, cv2.LINE_AA)
        if optical.valid:
            center = pixel(feature.ellipse[0])
            cv2.circle(left, center, 2, GREEN, -1)
            cv2.putText(left, f"P{index+1}", (center[0]+5, center[1]-6),
                        cv2.FONT_HERSHEY_SIMPLEX, .48, GREEN, 1, cv2.LINE_AA)
        u, v = feature.roi.T
        left[v, u] = BLUE
        right[v, u] = BLUE

    if optical.valid:
        pattern = project(optical.fitted_feature_points, k)
        center = optical.position_xyz
        rotation = Rotation.from_quat(optical.orientation_quaternion).as_matrix()
        axes = project(np.vstack((center, center + .026 * rotation.T)), k)
        if np.all(np.isfinite(pattern)):
            cv2.polylines(left, [np.rint(pattern).astype(np.int32)], True, YELLOW, 1, cv2.LINE_AA)
        if np.all(np.isfinite(axes)):
            cv2.drawMarker(left, pixel(axes[0]), YELLOW, cv2.MARKER_CROSS, 10, 1)
            for endpoint, color in zip(axes[1:], (RED, GREEN, BLUE)):
                cv2.line(left, pixel(axes[0]), pixel(endpoint), color, 1, cv2.LINE_AA)
    if truth_camera is not None:
        for point in project(truth_camera, k):
            if np.all(np.isfinite(point)) and np.all(np.abs(point) < 100_000):
                cv2.drawMarker(left, pixel(point), RED, cv2.MARKER_CROSS, 8, 1)
    return left, right


def dashboard(record, mode, stale, stats, display_size):
    width, height = display_size
    margin, gap, header, footer = 16, 12, 72, 244
    # Store OpenCV's BGR channel bytes in the Pillow canvas throughout.
    canvas = PillowImage.new("RGB", (2*width + 2*margin + gap, header + height + footer), (24, 22, 20))
    draw = ImageDraw.Draw(canvas)

    def label(value, point, color=WHITE, size=15):
        draw.text(point, value, font=dashboard_font(size), fill=color, anchor="ls")

    valid = not stale and record is not None and record["world"].valid
    status = "수신 대기" if record is None else "최신 영상 없음" if stale else "유효" if valid else "무효"
    label("CN7  |  스터드 자세 추정 모니터", (margin, 28), WHITE, 21)
    label(f"{MODE_NAMES[mode]}    앞왼쪽 (FL)    {status}", (margin, 52), GREEN if valid else YELLOW)
    label("RGB / 스터드 검출", (margin, header - 5), MUTED)
    label("깊이 / 끝면 측정 영역", (margin + width + gap, header - 5), MUTED)
    if record is None:
        label("시각이 일치하는 RGB·깊이 영상을 기다리는 중", (margin + 12, header + 35), MUTED)
        return np.asarray(canvas)

    for image, x in zip(record["images"], (margin, margin + width + gap)):
        canvas.paste(PillowImage.fromarray(cv2.resize(image, (width, height))), (x, header))
    y = header + height + 23
    world, comparison = record["world"], record["comparison"]
    state_text = "마지막 RGB·깊이 영상 표시 중" if stale else record["reason"]
    label(f"월드 자세  |  {state_text or '촬영 시각 좌표 변환 정상'}", (margin, y))
    pos = world.position_xyz if world.valid and not stale else None
    truth = comparison.get("center") if not stale else None
    q_est = world.orientation_quaternion if pos is not None else None
    q_gt = comparison.get("quaternion") if truth is not None else None
    fmt = lambda values, places=4: " / ".join(f"{v:+.{places}f}" for v in values) if values is not None else "-"
    label(f"추정 XYZ (m)  {fmt(pos)}     쿼터니언 XYZW  {fmt(q_est)}", (margin, y+22), GREEN)
    label(f"기준 XYZ (m)      {fmt(truth)}     쿼터니언 XYZW  {fmt(q_gt)}", (margin, y+42), RED)
    if pos is not None and truth is not None:
        delta = comparison["delta"] * 1000
        label(f"XYZ 오차 (mm)  {fmt(delta, 3)}   전체 {np.linalg.norm(delta):.3f}   "
              f"축 오차 {comparison['tilt']:.3f}°   위상 오차 {comparison['phase_error']:.3f}°",
              (margin, y+64))
        names = {"measured": "직접 측정", "fitted": "모델 정합"}
        for row, name in enumerate(names):
            values = comparison[name] * 1000
            label(f"{names[name]} P1–P5 (mm)  {fmt(values, 3)}   평균 {values.mean():.3f}   최대 {values.max():.3f}",
                  (margin, y+104+row*20))
    if pos is not None:
        phase_gt = f"{comparison['phase']:.2f}" if truth is not None else "-"
        label(f"위상 추정/기준 {world.pattern_rotation:.2f}/{phase_gt}°   "
              f"PCD {world.pcd_diameter*1000:.2f}/{cfg.PCD*1000:.1f} mm   "
              f"평면/패턴 RMSE {world.plane_rmse*1000:.3f}/{world.pattern_rmse*1000:.3f} mm",
              (margin, y+84), MUTED)
    optical = record["optical"]
    label(f"{record['source_size']}   촬영 {world.timestamp/1e9:.6f} s   RGB·깊이 시차 0 ms   "
          f"스터드 후보 {optical.detected_feature_count}/5   처리 시간 {optical.processing_time*1000:.1f} ms",
          (margin, y+154), MUTED)
    label(f"RGB/깊이 수신 {stats['rgb']:.1f}/{stats['depth']:.1f} Hz   "
          f"동기화 {stats['sync']:.0f}%   처리 {stats['vision']:.1f} FPS   폐기 {stats['dropped']}",
          (margin, y+175), MUTED)
    label(f"TF 실패 {stats['tf_fail']}   좌표 변환 확인 지연 {stats['tf_ms']:.1f} ms",
          (margin, y+195), MUTED)
    return np.asarray(canvas)


class Monitor:
    def __init__(self, node, mode, raw_depth=False):
        self.mode = mode
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node, spin_thread=False)
        self.info, self.truth = OrderedDict(), OrderedDict()
        self.latest = self.record = None
        self.last_pair = -1
        self.count = dict.fromkeys(("rgb", "depth", "pairs", "vision", "dropped", "tf_fail"), 0)
        self.tf_ms = 0.
        self.window_start = monotonic()
        self.previous = self.count.copy()
        self.stats = dict(rgb=0., depth=0., vision=0., sync=0., dropped=0, tf_fail=0, tf_ms=0.)
        qos = cfg.image_qos()
        depth_type, depth_topic = ((Image, cfg.DEPTH) if raw_depth
                                   else (CompressedImage, cfg.COMPRESSED_DEPTH))
        self.subs = [
            message_filters.Subscriber(node, Image, cfg.RGB, qos_profile=qos),
            message_filters.Subscriber(node, depth_type, depth_topic, qos_profile=qos),
        ]
        for name, sub in zip(("rgb", "depth"), self.subs):
            sub.registerCallback(self.count_image, name)
        self.sync = message_filters.TimeSynchronizer(self.subs, queue_size=3)
        self.sync.registerCallback(self.on_pair)
        node.create_subscription(CameraInfo, cfg.INFO, lambda msg: self.cache(self.info, msg), qos)
        node.create_subscription(PoseArray, cfg.TRUTH, lambda msg: self.cache(self.truth, msg), qos)
        self.reset_handle = node.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1), on_clock_change=True),
            post_callback=self.on_clock_reset)

    def count_image(self, _message, name):
        self.count[name] += 1

    def on_clock_reset(self, _jump):
        self.latest = None
        if self.record is not None:
            self.record["arrival"] = float("-inf")
        self.last_pair = -1
        self.info.clear()
        self.truth.clear()
        self.tf.clear()
        for queue in self.sync.queues:
            queue.clear()

    @staticmethod
    def cache(cache, msg):
        cache[nanoseconds(msg.header.stamp)] = msg
        while len(cache) > 4:
            cache.popitem(last=False)

    def on_pair(self, rgb, depth):
        stamp = nanoseconds(rgb.header.stamp)
        if stamp <= self.last_pair:
            self.count["dropped"] += 1
            return
        if self.latest is not None:
            self.count["dropped"] += 1
        self.last_pair = stamp
        self.latest = (stamp, rgb, depth, monotonic())
        self.count["pairs"] += 1

    def update(self, now):
        if self.latest is None:
            return False
        stamp, rgb_msg, depth_msg, arrived = self.latest
        age = now - arrived
        calibration = self.info.get(stamp)
        ground_truth = self.truth.get(stamp)
        frame_ok = rgb_msg.header.frame_id == depth_msg.header.frame_id == cfg.OPTICAL
        transform = None
        if frame_ok:
            try:
                transform = self.tf.lookup_transform(cfg.WORLD, cfg.OPTICAL,
                                                     Time.from_msg(rgb_msg.header.stamp))
            except TransformException:
                pass
        # Never wait in a callback. Retry this pending frame until the next GUI iteration.
        if age < .18 and (transform is None or calibration is None or ground_truth is None):
            return False
        self.latest = None
        self.count["vision"] += 1
        if transform is not None:
            self.tf_ms = age * 1000
        optical = PoseResult(self.mode, stamp, cfg.OPTICAL)
        world = optical
        reason = ""
        comparison, truth_camera = {}, None

        try:
            if rgb_msg.encoding != "rgb8":
                raise ValueError("Expected rgb8")
            rgb = decode(rgb_msg, "u1", 3)
            depth = decode_depth(depth_msg, rgb.shape[:2])
        except (ValueError, zlib.error):
            self.count["dropped"] += 1
            return True

        k = np.eye(3)
        calibrated = False
        if not frame_ok or rgb.shape[:2] != depth.shape:
            reason = "RGB·깊이 해상도 또는 광학 프레임 불일치"
        elif (calibration is None or calibration.header.frame_id != cfg.OPTICAL
              or (calibration.height, calibration.width) != depth.shape):
            reason = "카메라 정보 누락 또는 불일치"
        else:
            k = np.asarray(calibration.k).reshape(3, 3)
            if not np.all(np.isfinite(k)) or min(k[0, 0], k[1, 1]) <= 0:
                reason = "카메라 내참수 오류"
            else:
                calibrated = True
                optical = estimate(self.mode, rgb, depth, k, stamp)
                reason = optical.failure_reason
        if transform is None:
            self.count["tf_fail"] += 1
            reason = reason or "촬영 시각의 좌표 변환 누락"
        elif calibrated:
            t, q = transform.transform.translation, transform.transform.rotation
            translation = np.array([t.x, t.y, t.z])
            rotation = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
            world = to_world(optical, rotation, translation)
            if (ground_truth is not None and ground_truth.header.frame_id == cfg.WORLD
                    and len(ground_truth.poses) == cfg.COUNT):
                points = np.array([[p.position.x, p.position.y, p.position.z] for p in ground_truth.poses])
                hub_q = ground_truth.poses[0].orientation
                outward = Rotation.from_quat([hub_q.x, hub_q.y, hub_q.z, hub_q.w]).as_matrix()[:, 2]
                comparison = evaluate(world, points, outward)
                truth_camera = (points - translation) @ rotation
            else:
                reason = reason or "촬영 시각의 기준 자세 없음"
        self.record = dict(world=world, optical=optical, comparison=comparison, reason=reason,
                           source_size=f"{rgb_msg.width}x{rgb_msg.height}",
                           arrival=arrived, images=annotate(rgb, depth, optical, k, truth_camera))
        return True

    def rates(self, now):
        elapsed = now - self.window_start
        if elapsed >= 1.:
            delta = {key: value - self.previous[key] for key, value in self.count.items()}
            self.stats.update({key: delta[key] / elapsed for key in ("rgb", "depth", "vision")})
            self.stats["sync"] = 100 * delta["pairs"] / max(1, delta["rgb"], delta["depth"], delta["pairs"])
            self.previous = self.count.copy()
            self.window_start = now
        self.stats.update(dropped=self.count["dropped"], tf_fail=self.count["tf_fail"], tf_ms=self.tf_ms)
        return self.stats


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=[mode.value for mode in cfg.ObservationMode], default=cfg.ObservationMode.FASTEN.value)
    parser.add_argument("--vision-hz", type=float, default=cfg.DEFAULT_HZ)
    parser.add_argument("--raw-depth", action="store_true", help="Subscribe to standard uncompressed 32FC1 Depth.")
    args = parser.parse_args()
    if not 0 < args.vision_hz <= 15:
        parser.error("Vision rate must be within (0, 15] Hz.")
    mode = cfg.ObservationMode(args.mode)
    rclpy.init()
    node = rclpy.create_node("cn7_vision_monitor", parameter_overrides=[Parameter("use_sim_time", value=True)])
    try:
        monitor = Monitor(node, mode, raw_depth=args.raw_depth)
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WINDOW, 1080, 705)
        next_display = 0.
        next_vision = 0.
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.)
            now = monotonic()
            if now >= next_vision and monitor.update(now):
                next_vision = now + 1. / args.vision_hz
            if now >= next_display:
                stale = monitor.record is None or now - monitor.record["arrival"] > max(1., 3. / args.vision_hz)
                cv2.imshow(WINDOW, dashboard(monitor.record, mode, stale, monitor.rates(now), (518, 389)))
                next_display = now + 1. / args.vision_hz
            if cv2.waitKey(5) & 0xff in (27, ord("q")) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
