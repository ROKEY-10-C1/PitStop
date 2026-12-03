"""AMR 위치 추정 보조 기하 — rclpy 없이 import 가능한 순수 코드 (2026-12-01).

merge_scans: 라이다 두 개(앞왼쪽·뒤오른쪽 모서리)의 LaserScan을 base_link 기준 360° 스캔 하나로 합친다.
  AMCL은 스캔 토픽을 하나만 받는다. 차를 들면 차체·받침대가 한쪽 라이다를 가려 한 개로는 위치가 흘렀다.
"""
import math


def merge_scans(scans, mounts, n=720, range_max=30., ignore=None):
    """scans: [(angle_min, angle_max, angle_increment, ranges)], mounts: [(x, y, yaw)] base_link 기준.
    반환: base_link 원점에서 각도 -pi..pi를 n칸으로 나눈 거리 목록(측정 없음은 inf). 같은 칸은 가까운 값.
    ignore: base_link 기준 (x0, x1, y0, y1) 안의 점은 뺀다(실은 차·행거: AMR과 같이 움직여 지도와 맞출 수 없다)."""
    out = [math.inf] * n
    step = 2 * math.pi / n
    for (a0, _a1, inc, ranges), (mx, my, myaw) in zip(scans, mounts):
        for i, r in enumerate(ranges):
            if not (0. < r < range_max) or not math.isfinite(r):
                continue
            a = myaw + a0 + i * inc
            px, py = mx + r * math.cos(a), my + r * math.sin(a)
            if ignore and ignore[0] <= px <= ignore[1] and ignore[2] <= py <= ignore[3]:
                continue
            k = int(round((math.atan2(py, px) + math.pi) / step)) % n
            d = math.hypot(px, py)
            if d < out[k]:
                out[k] = d
    return out

