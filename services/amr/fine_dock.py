"""정밀 도킹: 도크 앞에서 한 번 멈춘 뒤, 아주 느리게 mm 단위로 맞추고, 멈춘 상태에서 평균을 내 확인한다.

mission.py(실제 주행)와 gz_carry.py(Gazebo 시험)가 같이 쓴다. ROS에 묶이지 않게 콜백만 받는다.

순서
1. 접근: 도크 PRE_DIST 앞(진입 방향 반대쪽)까지 보통 속도로 → 항상 같은 방향에서 들어와 유격·미끄러짐 방향을 같게
2. 정밀: yaw를 먼저 맞추고 → x, y를 PI 제어 (최대 FINE_SPEED, 마찰 넘는 최소 속도 MIN_SPEED)
   안쪽 기준(INNER_TOL, INNER_YAW) 안에 HOLD 초 동안 머물면 정지
3. 확인: SETTLE 초 멈춘 뒤 AVERAGE 초 동안 위치 평균 (잡음 줄임) → 기준(tol, yaw_tol) 안이면 끝
   벗어나면 2부터 다시 (최대 tries번)

기준값
- tol 2 mm, yaw_tol 0.1°: 로봇팔 허브 맞춤 여유를 위해 데이터시트(±5 mm, KUKA KMP 1500)보다 좁게 잡은 목표 (추정)
- 하드 한계 5 mm는 mission.py가 따로 판정
- 위치 정밀도는 위치 소스에 달림: AMCL은 수 cm → 이 제어가 의미 있으려면 도크 마커/반사판 기준 위치가 필요
"""
import math

PRE_DIST = 0.15          # m, 도크 앞 멈춤 거리
FINE_SPEED = 0.02        # m/s
MIN_SPEED = 0.002        # m/s, 이보다 느리면 바퀴가 안 움직이는 걸로 봄 (추정)
FINE_YAW_RATE = 0.03     # rad/s
MIN_YAW_RATE = 0.002     # rad/s
KP, KI = 0.8, 0.4        # 1/s, 1/s²
KP_YAW, KI_YAW = 1.0, 0.5
INNER_TOL = 0.0008       # m, 이 안에 HOLD 초 머물면 정지 (확인 기준보다 안쪽). tol이 작으면 tol의 40 %
INNER_YAW = math.radians(0.04)
HOLD = 0.3
SETTLE, AVERAGE = 0.2, 0.5   # SETTLE: 정지 뒤 흔들림 대기. 정지 기준 안에 HOLD 0.3 s 이미 서 있었고, 2 cm/s 감속은 0.1 s 안이라 0.5 → 0.2 s(2026-12-04)
TIMEOUT = 30.0           # s, 정밀 단계 한 번


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def pre_dock(start, target, dist=PRE_DIST):
    """start → target 진입 방향으로 target 앞 dist 지점 (yaw는 target)."""
    dx, dy = target[0] - start[0], target[1] - start[1]
    n = math.hypot(dx, dy)
    if n < dist * 2:
        return None
    return target[0] - dx / n * dist, target[1] - dy / n * dist, target[2]


def _limit(v, vmax, vmin, dead):
    if abs(v) < dead:
        return 0.0
    return math.copysign(min(vmax, max(vmin, abs(v))), v)


class FineDock:
    """pose() → (x, y, yaw) map 기준, send(vx, vy, wz) 로봇 기준 속도, now() → s, sleep(s), log(str)."""

    def __init__(self, pose, send, now, sleep, log, tol=0.002, yaw_tol=math.radians(0.1), tries=5):
        self.pose, self.send, self.now, self.sleep, self.log = pose, send, now, sleep, log
        self.tol, self.yaw_tol, self.tries = tol, yaw_tol, tries
        # 멈춤 기준은 확인 기준보다 안쪽: 0.5 mm 목표(2026-12-01)면 0.2 mm·yaw 기준의 40 %
        self.inner = min(INNER_TOL, 0.4 * tol)
        self.inner_yaw = min(INNER_YAW, 0.4 * yaw_tol)

    def error(self, target, p=None):
        """로봇 기준 (앞, 옆, yaw) 오차."""
        x, y, yaw = p or self.pose()
        dx, dy = target[0] - x, target[1] - y
        c, s = math.cos(yaw), math.sin(yaw)
        return c * dx + s * dy, -s * dx + c * dy, wrap(target[2] - yaw)

    def fine(self, target):
        ix = iy = iw = 0.0
        held = None
        t0 = last = self.now()
        while self.now() - t0 < TIMEOUT:
            self.sleep(0.02)
            t = self.now()
            dt, last = max(t - last, 1e-3), t
            ex, ey, ew = self.error(target)
            inside = math.hypot(ex, ey) < self.inner and abs(ew) < self.inner_yaw
            if inside:
                held = held or t
                if t - held >= HOLD:
                    break
                self.send(0.0, 0.0, 0.0)
                continue
            held = None
            iw = max(-0.02, min(0.02, iw + ew * dt))
            wz = _limit(KP_YAW * ew + KI_YAW * iw, FINE_YAW_RATE, MIN_YAW_RATE, self.inner_yaw / 2)
            if abs(ew) > math.radians(0.3):                  # 많이 틀어졌으면 회전만 (돌면서 옆으로 새지 않게)
                self.send(0.0, 0.0, wz)
                continue
            ix = max(-0.01, min(0.01, ix + ex * dt))
            iy = max(-0.01, min(0.01, iy + ey * dt))
            vx = _limit(KP * ex + KI * ix, FINE_SPEED, MIN_SPEED, self.inner / 2)
            vy = _limit(KP * ey + KI * iy, FINE_SPEED, MIN_SPEED, self.inner / 2)
            self.send(vx, vy, wz)
        self.send(0.0, 0.0, 0.0)

    def measure(self, target):
        """멈춘 뒤 AVERAGE 초 평균 → (앞, 옆, yaw) 오차."""
        self.sleep(SETTLE)
        xs, ys, cs, ss = [], [], [], []
        t0 = self.now()
        while self.now() - t0 < AVERAGE:
            x, y, yaw = self.pose()
            xs.append(x), ys.append(y), cs.append(math.cos(yaw)), ss.append(math.sin(yaw))
            self.sleep(0.02)
        p = (sum(xs) / len(xs), sum(ys) / len(ys), math.atan2(sum(ss), sum(cs)))
        return self.error(target, p), p

    def run(self, target):
        """정밀 단계 + 확인. 반환 (성공, (앞, 옆, yaw) 오차, 평균 위치)."""
        for k in range(1, self.tries + 1):
            self.fine(target)
            (ex, ey, ew), p = self.measure(target)
            d = math.hypot(ex, ey)
            self.log(f'   정밀 도킹 {k}: 앞 {1000 * ex:+.2f} mm, 옆 {1000 * ey:+.2f} mm, yaw {math.degrees(ew):+.3f}°')
            if d <= self.tol and abs(ew) <= self.yaw_tol:
                return True, (ex, ey, ew), p
        return False, (ex, ey, ew), p
