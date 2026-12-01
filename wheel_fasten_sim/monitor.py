"""Display the RGB-D frames and overlays published by the fastening controller."""

from io import BytesIO
from functools import lru_cache
import json
from pathlib import Path
import sys

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from wheel_fasten_sim import config

WINDOW = "CN7 | Vision fastening"
YELLOW = (52, 216, 255)
GREEN = (100, 226, 58)
RED = (90, 92, 249)
KOREAN_FONT = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")


def read_frame(data):
    with np.load(BytesIO(bytes(data)), allow_pickle=False) as packet:
        return (json.loads(packet["metadata"].item()), packet["rgb"], packet["depth"],
                packet["measured"], packet["fitted"], packet["agreed"])


def frame_view(frame, label):
    metadata, rgb, depth, measured, fitted, agreed = frame
    left = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    valid = np.isfinite(depth) & (depth > 0)
    shade = np.zeros(depth.shape, dtype=np.uint8)
    if valid.any():
        low, high = np.percentile(depth[valid], (5, 95))
        shade[valid] = np.clip((depth[valid] - low) * 255 / max(high - low, 1e-6), 0, 255)
    right = cv2.applyColorMap(shade, cv2.COLORMAP_TURBO)
    right[~valid] = 0
    for feature in metadata.get("overlays", []):
        center, size, angle = feature["ellipse"]
        cv2.ellipse(left, (tuple(center), tuple(size), angle), GREEN, 1, cv2.LINE_AA)
        if feature["box"] is not None:
            x0, y0, x1, y1 = feature["box"]
            cv2.rectangle(right, (x0, y0), (x1 - 1, y1 - 1), GREEN, 1)
    points = agreed if len(agreed) else fitted
    if len(points) == config.COUNT and np.isfinite(points).all():
        polygon = np.rint(points).astype(np.int32)
        for pane in (left, right):
            cv2.polylines(pane, [polygon], True, YELLOW, 2, cv2.LINE_AA)
    indices = metadata.get("measured_indices", range(len(measured)))
    for index, point in zip(indices, measured):
        if np.isfinite(point).all():
            center = tuple(np.rint(point).astype(int))
            cv2.circle(left, center, 3, GREEN, -1)
            cv2.putText(left, str(index + 1), (center[0] + 5, center[1] - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, .5, GREEN, 1, cv2.LINE_AA)
    for point in metadata.get("reference_px", []):
        if np.isfinite(point).all():
            cv2.drawMarker(left, tuple(np.rint(point).astype(int)), RED, cv2.MARKER_CROSS, 11, 1)
    ideal = (left.shape[1] // 2, left.shape[0] // 2)
    center = metadata.get("hub_center_px")
    for pane in (left, right):
        cv2.drawMarker(pane, ideal, (235, 235, 235), cv2.MARKER_CROSS, 16, 1)
        if center is not None and np.isfinite(center).all():
            detected = tuple(np.rint(center).astype(int))
            cv2.drawMarker(pane, detected, GREEN, cv2.MARKER_CROSS, 14, 2)
            cv2.line(pane, ideal, detected, GREEN, 1, cv2.LINE_AA)
    view = cv2.resize(np.hstack((left, right)), (1280, round(left.shape[0] * 640 / left.shape[1])))
    label += f"   RGB | Depth   frame {metadata['index']} {metadata['quality']}"
    if metadata.get("used_frames"):
        label += f"   consensus {metadata['used_frames']}"
    if center is not None:
        label += f"   error {center[0]-ideal[0]:+.1f}, {center[1]-ideal[1]:+.1f} px"
    cv2.rectangle(view, (0, 0), (view.shape[1], 26), (20, 20, 20), -1)
    cv2.putText(view, label, (12, 19), cv2.FONT_HERSHEY_SIMPLEX, .52, (232, 235, 240), 1)
    return view


@lru_cache(maxsize=1)
def diagnostic_font():
    return ImageFont.truetype(str(KOREAN_FONT), 16) if KOREAN_FONT.exists() else ImageFont.load_default()


def diagnostic_rows(frame, status):
    data = frame[0] if frame is not None else {}
    observation = status.get("observation") or data
    rows = []
    if data:
        rows.append(f"검출 {data.get('detected', 0)}/{config.COUNT} · {data['quality']} · "
                    f"처리 {data.get('processing_ms', 0):.1f} ms   |   초록 실측 · 노랑 정합 · 빨강 시뮬 기준")
        if data.get("failure_reason") or data.get("diagnostics"):
            rows.append(" / ".join(filter(None, (data.get("failure_reason"), data.get("diagnostics")))))
    if "hub_xyz_m" in data:
        fmt = lambda values, digits=3: "  ".join(f"{value:.{digits}f}" for value in values)
        rows.extend([
            f"허브 World XYZ (m) {fmt(data['hub_xyz_m'], 4)}   |   XYZW {fmt(data['quaternion_xyzw'], 4)}",
            f"위상 {data['phase_deg']:.2f}°   |   PCD {data['pcd_mm']:.2f} / {config.PCD*1000:.1f} mm   |   "
            f"평면 / 패턴 RMSE {data['plane_rmse_mm']:.3f} / {data['pattern_rmse_mm']:.3f} mm",
            f"스터드별 실측↔정합 (mm)   {fmt(data['measured_fit_mm'])}",
        ])
        if "reference_hub_xyz_m" in data:
            rows.extend([
                f"시뮬 기준 허브 XYZ (m) {fmt(data['reference_hub_xyz_m'], 4)}   |   "
                f"허브 XYZ 오차 (mm) {fmt(data['reference_hub_error_mm'])}",
                f"시뮬 기준 최대점 오차 (mm)  실측 {max(data['reference_measured_mm']):.3f}   "
                f"정합 {max(data['reference_fitted_mm']):.3f}   |   "
                f"축 {data['reference_axis_deg']:.3f}°   위상 {data['reference_phase_deg']:.3f}°",
                f"시뮬 기준 스터드별 오차 (mm)   실측 {fmt(data['reference_measured_mm'])}   |   "
                f"정합 {fmt(data['reference_fitted_mm'])}",
            ])
    if "full_frames" in observation:
        rows.append(f"3프레임 판정 · {observation['reason']}   |   "
                    f"FULL {observation['full_frames']}/{observation['required_frames']} 필요")
    if "compared_frames" in observation:
        limit_mm, limit_axis, limit_phase = observation["limits"]
        rows.append(f"비교 프레임 {observation['compared_frames']}   |   "
                    f"위치 {observation['max_spread_mm']:.3f}/{limit_mm:.3f} mm   "
                    f"축 {observation['max_axis_difference_deg']:.3f}/{limit_axis:.3f}°   "
                    f"위상 {observation['max_phase_difference_deg']:.3f}/{limit_phase:.3f}°")
    frames = observation.get("frames", [])
    if frames:
        rows.append("시도 내 프레임   " + "   ".join(
            f"{i} {entry['quality']}({entry.get('detected', 0)})" for i, entry in enumerate(frames, 1)))
        if not data or frames[-1].get("reason") == "Missing or invalid RGB-D buffer":
            rows.append(frames[-1].get("reason", ""))
    return rows


def display(frame, status, before=None):
    text = f"{status.get('corner', '')} {status.get('state', 'Waiting for vision fastening')}".strip()
    attempt = status.get("attempt", 1)
    text += f"   Reobservations {attempt - 1}/{config.MAX_OBSERVATION_RETRIES}"
    if frame is None:
        view = np.zeros((180, 1280, 3), dtype=np.uint8)
    elif before is not None and frame[0].get("attempt", 1) > 1:
        views = (frame_view(before, "Before correction"),
                 frame_view(frame, f"After correction {frame[0]['attempt'] - 1}"))
        rows = []
        for pane in views:
            width = min(1280, round(pane.shape[1] * 320 / pane.shape[0]))
            left = (1280 - width) // 2
            rows.append(cv2.copyMakeBorder(cv2.resize(pane, (width, 320)), 0, 0,
                                           left, 1280 - width - left, cv2.BORDER_CONSTANT))
        view = np.vstack(rows)
    else:
        view = frame_view(frame, "Observation")
    correction = status.get("correction")
    if correction:
        x, y = correction["center_error_px"]
        dx, dz = correction["shift_xz_mm"]
        text += f"   Last correction: error {x:+.1f}, {y:+.1f} px | shift X/Z {dx:+.1f}, {dz:+.1f} mm"
    rows = [text, status.get("message", ""), *diagnostic_rows(frame, status)]
    rows = [row for row in rows if row]
    footer = Image.new("RGB", (view.shape[1], 14 + 24 * len(rows)), (24, 22, 20))
    draw = ImageDraw.Draw(footer)
    for index, row in enumerate(rows):
        draw.text((12, 5 + 24 * index), row, font=diagnostic_font(), fill=(232, 235, 240))
    return np.vstack((view, np.asarray(footer)))


def main():
    import rclpy
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node("cn7_fasten_monitor")
    qos = config.monitor_qos()
    status, frame, before, dirty = {}, None, None, True

    def on_state(msg):
        nonlocal status, dirty
        status = json.loads(msg.data)
        dirty = True

    def on_frame(msg):
        nonlocal frame, before, dirty
        if msg.format == config.MONITOR_FRAME_FORMAT:
            frame = read_frame(msg.data)
            info = frame[0]
            if info.get("attempt", 1) == 1 and (
                    before is None or before[0]["session"] != info["session"]
                    or info.get("hub_center_px") is not None or before[0].get("hub_center_px") is None):
                before = frame
            dirty = True

    node.create_subscription(String, config.MONITOR_STATE_TOPIC, on_state, qos)
    node.create_subscription(CompressedImage, config.MONITOR_FRAME_TOPIC, on_frame, qos)
    try:
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.03)
            if dirty:
                current = frame if frame and frame[0]["session"] == status.get("session") else None
                initial = before if before and before[0]["session"] == status.get("session") else None
                cv2.imshow(WINDOW, display(current, status, initial))
                dirty = False
            if cv2.waitKey(1) & 0xff in (27, ord("q")) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
