"""Display the RGB-D frames and overlays published by the fastening controller."""

from io import BytesIO
import json
from pathlib import Path
import sys

import cv2
import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from wheel_fasten_sim import config

WINDOW = "CN7 | Vision fastening"
YELLOW = (52, 216, 255)
GREEN = (100, 226, 58)


def read_frame(data):
    with np.load(BytesIO(bytes(data)), allow_pickle=False) as packet:
        return (json.loads(packet["metadata"].item()), packet["rgb"], packet["depth"],
                packet["measured"], packet["fitted"], packet["agreed"])


def display(frame, status):
    text = f"{status.get('corner', '')} {status.get('state', 'Waiting for vision fastening')}".strip()
    if frame is None:
        view = np.zeros((180, 640, 3), dtype=np.uint8)
    else:
        metadata, rgb, depth, measured, fitted, agreed = frame
        left = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        valid = np.isfinite(depth) & (depth > 0)
        shade = np.zeros(depth.shape, dtype=np.uint8)
        if valid.any():
            low, high = np.percentile(depth[valid], (5, 95))
            shade[valid] = np.clip((depth[valid] - low) * 255 / max(high - low, 1e-6), 0, 255)
        right = cv2.applyColorMap(shade, cv2.COLORMAP_TURBO)
        right[~valid] = 0
        points = agreed if len(agreed) else fitted
        if len(points) == config.COUNT and np.isfinite(points).all():
            polygon = np.rint(points).astype(np.int32)
            for pane in (left, right):
                cv2.polylines(pane, [polygon], True, YELLOW, 2, cv2.LINE_AA)
        for index, point in enumerate(measured, 1):
            if np.isfinite(point).all():
                center = tuple(np.rint(point).astype(int))
                cv2.circle(left, center, 3, GREEN, -1)
                cv2.putText(left, str(index), (center[0] + 5, center[1] - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, .5, GREEN, 1, cv2.LINE_AA)
        view = cv2.resize(np.hstack((left, right)), (1280, round(left.shape[0] * 640 / left.shape[1])))
        text += f"   RGB | Depth   frame {metadata['index']} {metadata['quality']}"
        if metadata.get("used_frames"):
            text += f"   consensus {metadata['used_frames']}"
    footer = np.zeros((62, view.shape[1], 3), dtype=np.uint8)
    for row, label in enumerate((text, status.get("message", ""))):
        cv2.putText(footer, label, (12, 23 + 24 * row), cv2.FONT_HERSHEY_SIMPLEX,
                    .55, (232, 235, 240), 1, cv2.LINE_AA)
    return np.vstack((view, footer))


def main():
    import rclpy
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node("cn7_fasten_monitor")
    qos = config.monitor_qos()
    status, frame, dirty = {}, None, True

    def on_state(msg):
        nonlocal status, dirty
        status = json.loads(msg.data)
        dirty = True

    def on_frame(msg):
        nonlocal frame, dirty
        if msg.format == config.MONITOR_FRAME_FORMAT:
            frame = read_frame(msg.data)
            dirty = True

    node.create_subscription(String, config.MONITOR_STATE_TOPIC, on_state, qos)
    node.create_subscription(CompressedImage, config.MONITOR_FRAME_TOPIC, on_frame, qos)
    try:
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.03)
            if dirty:
                current = frame if frame and frame[0]["session"] == status.get("session") else None
                cv2.imshow(WINDOW, display(current, status))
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
