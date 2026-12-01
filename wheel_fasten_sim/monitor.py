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

WINDOW = "CN7 비전 체결"
WIDTH, HEIGHT = 960, 880
BACKGROUND = (17, 23, 30)
PANEL = (29, 41, 53)
TEXT = (241, 246, 251)
MUTED = (169, 185, 201)
GREEN = (109, 224, 169)
YELLOW = (255, 212, 85)
RED = (255, 132, 135)
BLUE = (136, 193, 250)
GRAY = (170, 179, 189)
DASH = "—"
KOREAN_FONT = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
PHASES = ("관측 이동", "검출", "검증", "체결", "완료")
WORK = {
    "HOME": ("관측 대기", 0),
    "OBSERVATION_MOVE": ("관측 위치로 이동 중", 0),
    "OBSERVATION": ("RGB·Depth에서 스터드 검출 중", 1),
    "VALIDATE": ("3프레임 일치 검증", 2),
    "RECENTER": ("중앙 보정 · 재관측 준비", 0),
    "APPROACH": ("검증 통과 · 체결 위치로 접근 중", 3),
    "ALIGN": ("소켓과 스터드 정렬 중", 3),
    "ENGAGE": ("소켓 체결 위치 진입 중", 3),
    "RUN_DOWN": ("너트 체결 중", 3),
    "SEAT": ("너트 안착 확인 중", 3),
    "RETRACT": ("소켓 분리 및 후퇴 중", 3),
    "VERIFY": ("최종 체결 확인 중", 3),
    "DONE": ("체결 완료", 4),
    "FAILED": ("작업 실패", None),
    "STOPPED": ("작업 중지", None),
}
TOLERANCE = config.Settings()
VALIDATION_ROWS = (
    ("위치 편차", "max_spread_mm", 1000 * TOLERANCE.entry_error, "mm"),
    ("축 편차", "max_axis_difference_deg", TOLERANCE.axis_error_deg, "°"),
    ("위상 편차", "max_phase_difference_deg", TOLERANCE.pattern_error_deg, "°"),
)


def read_frame(data):
    with np.load(BytesIO(bytes(data)), allow_pickle=False) as packet:
        return (json.loads(packet["metadata"].item()), packet["rgb"], packet["depth"],
                packet["measured"], packet["fitted"], packet["agreed"])


@lru_cache(maxsize=None)
def font(size):
    if KOREAN_FONT.exists():
        return ImageFont.truetype(str(KOREAN_FONT), size)
    return ImageFont.load_default(size=size)


def label(draw, point, text, color=TEXT, size=18, anchor="lt", max_width=None):
    face = font(size)
    if max_width is not None and draw.textlength(text, font=face) > max_width:
        while text and draw.textlength(text + "…", font=face) > max_width:
            text = text[:-1]
        text += "…"
    draw.text(point, text, fill=color, font=face, anchor=anchor)


def usable_points(points):
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    return points[np.isfinite(points).all(axis=1) & (np.abs(points) < 100_000).all(axis=1)]


def image_panes(frame, correction):
    metadata, rgb, depth, measured, fitted, agreed = frame
    rgb = rgb.copy()
    depth_mask = np.isfinite(depth) & (depth > 0)
    shade = np.zeros(depth.shape, dtype=np.uint8)
    if depth_mask.any():
        low, high = np.percentile(depth[depth_mask], (5, 95))
        shade[depth_mask] = np.clip((depth[depth_mask] - low) * 255 / max(high - low, 1e-6), 0, 255)
    depth_rgb = cv2.cvtColor(cv2.applyColorMap(shade, cv2.COLORMAP_TURBO), cv2.COLOR_BGR2RGB)
    depth_rgb[~depth_mask] = BACKGROUND

    fitted = usable_points(fitted)
    if len(fitted) == config.COUNT:
        for a, b in zip(fitted, np.roll(fitted, -1, axis=0)):
            segments = max(1, int(np.linalg.norm(b-a) / 7))
            for step in range(0, segments, 2):
                points = a + np.array([step, step+1])[:, None] * (b-a) / segments
                cv2.line(rgb, *map(tuple, points.round().astype(int)), GRAY, 2, cv2.LINE_AA)
    agreed = usable_points(agreed)
    if len(agreed) == config.COUNT:
        cv2.polylines(rgb, [agreed.round().astype(np.int32)], True, YELLOW, 3, cv2.LINE_AA)
    for point in usable_points(measured):
        cv2.circle(rgb, tuple(point.round().astype(int)), 5, GREEN, -1, cv2.LINE_AA)
    if correction:
        center = (rgb.shape[1] // 2, rgb.shape[0] // 2)
        cv2.drawMarker(rgb, center, TEXT, cv2.MARKER_CROSS, 20, 2)
        error = usable_points([correction["center_error_px"]])
        if len(error) and any(correction["shift_xz_mm"]):
            end = tuple(np.clip(np.rint(center + error[0]), (0, 0),
                                (rgb.shape[1]-1, rgb.shape[0]-1)).astype(int))
            cv2.arrowedLine(rgb, center, end, BLUE, 2, cv2.LINE_AA, tipLength=.25)
    return rgb, depth_rgb


def video_panel(canvas, draw, rect, name, image, still):
    x, y, width, height = rect
    draw.rounded_rectangle((x, y, x+width, y+height), radius=9, fill=PANEL)
    if image is None:
        label(draw, (x+width//2, y+height//2), "관측 대기 중", MUTED, anchor="mm")
    else:
        scale = min(width/image.shape[1], (height-36)/image.shape[0])
        w, h = round(scale*image.shape[1]), round(scale*image.shape[0])
        resized = cv2.resize(image, (w, h), interpolation=cv2.INTER_AREA)
        canvas.paste(Image.fromarray(resized), (x+(width-w)//2, y+36+(height-36-h)//2))
    label(draw, (x+13, y+9), name, TEXT, 16)
    if still and image is not None:
        label(draw, (x+width-13, y+9), "마지막 관측 · 정지 영상", MUTED, 15, anchor="rt")


def failure_reason(status, observation, accepted):
    message = status.get("message", "")
    if status.get("state") == "STOPPED":
        return "사용자가 관측 또는 체결을 중지했습니다"
    if "hub center is unreliable" in message:
        return "허브 중심 추정 신뢰도 부족"
    if "after" in message and "agreement failed" in message:
        return "재관측 한도 도달 · " + observation.get("reason", "3프레임 합의 실패")
    if status.get("state") == "RECENTER":
        return observation.get("reason", "3프레임 합의 실패")
    if status.get("state") == "FAILED":
        if "Unexpected contact" in message:
            return "비정상 접촉"
        if "OBSERVATION" in message or "Observation" in message:
            return "관측 이동 또는 자세 확인 실패"
        if "approach" in message.lower():
            return "체결 접근 경로를 확보하지 못함"
        return "체결 중 오류 · 상세 내용은 실행 로그 참고" if accepted else "관측 또는 검증 실패"
    if observation.get("reason") and not accepted and status.get("observation"):
        detail = status.get("last_detection") or {}
        if detail.get("reason") == "Missing or invalid RGB-D buffer":
            return "RGB·Depth 프레임 누락 또는 무효"
        return observation["reason"]
    return DASH


def display(frame, status):
    canvas = Image.new("RGB", (WIDTH, HEIGHT), BACKGROUND)
    draw = ImageDraw.Draw(canvas)
    state = status.get("state", "HOME")
    work, phase = WORK.get(state, ("체결 상태 확인 중", 3))
    recent = frame[0] if frame is not None else {}
    attempt = status.get("attempt")
    current = recent if attempt == recent.get("attempt") else {}
    observation = status.get("observation") or current
    accepted = bool(observation.get("used_frames"))
    rejected = state in ("FAILED", "RECENTER") or (state == "VALIDATE" and not accepted)
    result, tone = ("검증 통과 · 체결 가능", GREEN) if accepted else ("검증 대기", BLUE)
    if rejected and not accepted:
        result, tone = "검증 실패", RED
    if state in ("DONE", "FAILED", "STOPPED", "RECENTER"):
        result = work
        tone = {"DONE": GREEN, "FAILED": RED, "STOPPED": MUTED, "RECENTER": YELLOW}[state]

    label(draw, (22, 19), "CN7 비전 체결", TEXT, 29)
    label(draw, (480, 27), work, tone, 17, anchor="mt", max_width=410)
    corner = status.get("corner")
    wheel = {"FL": "좌전륜 FL", "FR": "우전륜 FR", "RL": "좌후륜 RL", "RR": "우후륜 RR"}
    label(draw, (938, 26), wheel.get(corner, corner or DASH), TEXT, 19, anchor="rt")
    draw.rounded_rectangle((22, 64, 938, 99), radius=8, fill=PANEL)
    for i, name in enumerate(PHASES):
        color = GREEN if phase is not None and i < phase else MUTED
        if i == phase:
            color = YELLOW if state == "RECENTER" else GREEN if state == "DONE" else BLUE
        label(draw, (114 + 183*i, 82), name, color, 16, anchor="mm")
        if i < len(PHASES)-1:
            label(draw, (205+183*i, 82), "›", MUTED, 18, anchor="mm")

    correction = status.get("correction")
    rgb, depth = image_panes(frame, correction if state == "RECENTER" else None) if frame else (None, None)
    still = state not in ("OBSERVATION", "VALIDATE")
    video_panel(canvas, draw, (22, 113, 548, 295), "RGB", rgb, still)
    video_panel(canvas, draw, (586, 113, 352, 215), "Depth", depth, still)
    label(draw, (42, 417), "● 검출점", GREEN, 15)
    label(draw, (150, 417), "┄ 프레임 정합", GRAY, 15)
    label(draw, (285, 417), "━ 확정 목표", YELLOW, 15)
    label(draw, (586, 339), f"축 방향 관측 거리  {config.DEFAULT_OBSERVATION_DISTANCE*1000:.0f} mm (설정)", MUTED, 15)
    label(draw, (586, 367), "관측 시도", MUTED, 16)
    label(draw, (690, 364), f"{attempt if attempt is not None else DASH} / {1 + config.MAX_OBSERVATION_RETRIES}", TEXT, 23)

    detection = status.get("last_detection") or current
    detected = detection.get("detected", 0 if detection.get("quality") == "INVALID" else DASH)
    agreeing = len(observation["used_frames"]) if accepted else 0 if rejected else DASH
    for x, title, count, total in ((22, "스터드 검출", detected, config.COUNT),
                                  (488, "프레임 합의", agreeing, config.MIN_AGREEING_FRAMES)):
        draw.rounded_rectangle((x, 450, x+450, 531), radius=9, fill=PANEL)
        label(draw, (x+14, 460), title, MUTED, 16)
        color = GREEN if count == total else (RED if rejected else BLUE) if count != DASH else MUTED
        label(draw, (x+14, 482), f"{count} / {total}", color, 31)
    if "full_frames" in observation:
        label(draw, (924, 500), f"전체 검출 {observation['full_frames']}프레임", MUTED, 15, anchor="rt")

    draw.rounded_rectangle((22, 548, 938, 687), radius=9, fill=PANEL)
    label(draw, (37, 560), "체결 목표 검증", TEXT, 19)
    label(draw, (923, 563), "프레임 간 편차 / 허용값", MUTED, 15, anchor="rt")
    limits = observation.get("limits")
    for i, (name, key, default, unit) in enumerate(VALIDATION_ROWS):
        y = 594 + i*28
        limit = limits[i] if limits is not None else default
        value = observation.get(key)
        ok = value is not None and value <= limit
        label(draw, (38, y), name, TEXT, 17)
        value_text = DASH if value is None else f"{value:.2f}"
        label(draw, (835, y), f"{value_text} / {limit:.2f} {unit}", TEXT, 17, anchor="rt")
        label(draw, (923, y), "대기" if value is None else "통과" if ok else "초과",
              MUTED if value is None else GREEN if ok else RED, 17, anchor="rt")

    label(draw, (480, 705), result, tone, 26, anchor="mt")
    label(draw, (37, 744), f"현재 작업   {work}", TEXT, 16, max_width=435)
    label(draw, (488, 744), f"실패 원인   {failure_reason(status, observation, accepted)}",
          RED if rejected else MUTED, 16, max_width=435)
    shift = correction.get("shift_xz_mm") if correction else None
    shift_text = f"X {shift[0]:+.1f} · Z {shift[1]:+.1f} mm" if shift is not None else DASH
    label(draw, (37, 776), f"중앙 보정량   {shift_text}", MUTED, 16)
    seat = status.get("seat_error") or {}
    position = seat.get("max_position_mm")
    seat_text = f"{position:.3f} mm" if position is not None else DASH
    label(draw, (488, 776), f"최종 안착 오차 (시뮬 측정)   {seat_text}", MUTED, 16)
    draw.line((22, 813, 938, 813), fill=PANEL)
    label(draw, (37, 829), "검증은 RGB·Depth 프레임 간 일치 기준입니다. 안착 오차는 체결 후 별도로 측정합니다.",
          MUTED, 15)
    return cv2.cvtColor(np.asarray(canvas), cv2.COLOR_RGB2BGR)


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
        cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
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
