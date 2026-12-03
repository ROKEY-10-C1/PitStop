"""AMR 안전 라이다 판정 — Isaac 없이 import 가능한 순수 코드.

라이다 점(AMR 기준 x 앞, y 왼쪽)을 받아 진행 방향 경고·보호 구역을 보고 속도 배율(1 / 0.3 / 0)을 정한다.
설계: docs/superpowers/specs/2026-11-30-amr-safety-lidar-design.md (5.3~5.5)

    clear  두 구역이 비었다              → 배율 1
    slow   경고 구역에 점                → 배율 SLOW_SCALE
    stop   보호 구역에 점                → 배율 0 (AMR_ACCELERATION으로 감속해 선다)
    stop·slow에서 두 구역이 CLEAR_S 연속 비면 clear로 돌아가 다시 가속한다.

구역 세트(경로 단계마다, plan.py field):
    full   진행 방향 직사각형. 보호 길이 = v·T_REACT + v²/(2a) + STOP_EXTRA, 경고 = 보호 + WARN_EXTRA
    near   칸 진입·도킹 같은 근접 작업. 보호 구역만(경고 없음). 설계는 외형 앞 0.15 m였으나 그러면 1 m/s에서
           제동 거리(2 m)를 못 덮는다 → 보호 길이는 full과 같게 둔다. 장면 구조물(받침대·벽)은 충돌체가 없어
           라이다에 안 보이므로 근접 작업에서 구조물을 뺄 필요도 없다(2026-11-30 isaac/scene/에 PhysicsCollisionAPI 0개)
           진행 방향은 몸체 주축으로 맞추고(NEAR_AXIS), 정밀 도킹 속도(NEAR_CREEP 이하)는 제자리 RING으로 본다
    cell   레일 셀 안 출차(B → 출구). full과 같되 옆 여유만 SIDE_MARGIN_CELL(정해진 경로 폭: 레일 로봇·출구 기둥
           사이). 차 옆 0.14 m를 지나는 레일 로봇이 옆 여유 0.2 m 안이라 매번 4 s 멈췄고(2026-12-01), 0.10 m에서는
           어긋난 차와 출구 기둥(y ±1.13 m)이 겹쳐 멈췄다(2026-12-02). 0.07 m에서도 차가 7 cm 넘게 어긋나면 기둥
           0.2 m 앞에서 멈춰 출차 시간 제한을 넘겼다(2026-12-02 11:50 실행). 실제 차 어긋남은 0.2 mm였고, 원인은
           Nav2 속도의 작은 옆 성분이었다: 판정 속도 (0.675, 0.010)처럼 진행 방향이 0.9°만 기울어도 2.6 m 앞 보호 구역이
           옆으로 밀려 차 옆 0.14 m의 출구 기둥이 들어왔다 → cell도 near처럼 진행 방향을 몸체 주축으로 맞춘다(NEAR_AXIS).
           출구 기둥은 받침대 기둥처럼 라이다 판정에서 빼고, 차 외형이 기둥에 닿기 직전(footprint_hits)일 때만 보호 정지한다
    idle   AMR이 서 있는 작업 대기(B 물리 설비 교대 중). 판정 쉼
제자리 동작(회전·리프트만)은 외형 둘레 RING 고리를 보호 구역으로 본다.
숫자는 추정값이다(KMP 1500 안전 스캐너 SICK S300 구역 사양 미확인, 2026-11-30).
"""
import math

SLOW_SCALE = .30                 # 경고 구역 최고 속도 배율 (설계 5.5)
T_REACT = .10                    # 스캐너 응답 시간 s (추정, S300 응답 80 ms 근처)
STOP_EXTRA = .30                 # 보호 구역 여유 m (추정)
WARN_EXTRA = 1.0                 # 경고 = 보호 + 이 길이 m (추정)
SIDE_MARGIN = .20                # 구역 폭 = 외형 폭 + 양쪽 이 값
# 레일 셀 안(field "cell", B → 출구): AMR는 정해진 경로(레인 정차 오차 ±0.02 m)로만 지나므로 옆 여유는 그 경로가
# 지나는 폭에 맞춘다. 출구 라이트 커튼 기둥 안쪽 y ±1.13 m − 차 반폭 0.99 m − 핀 틈 0.005 m − 경로 오차 0.02 m
# = 0.115 m 안이어야 기둥을 보호 구역에 넣지 않는다(2026-12-02: 0.10 m + 차 39 mm 어긋남으로 기둥에 걸려 출차 멈춤).
# 레일 로봇은 차 옆 0.14 m 밖을 지나므로 이 값이면 둘 다 구역 밖이고, 경로를 벗어나 기둥에 다가가면 보호 정지한다.
SIDE_MARGIN_CELL = .07
RING = .20                       # 제자리 동작 보호 고리 m
SELF_EPS = .03                   # 외형 안쪽(자기 몸·실은 차) 점 거르기 여유 m
CLEAR_S = 1.0                    # 두 구역이 이만큼 연속 비면 다시 출발 s
SCAN_PERIOD = .08                # 스캔 주기 s (12.5 Hz, Gazebo·S300과 같음)
MIN_SPEED = 1e-3                 # 이보다 느리면 제자리 동작으로 본다 (m/s)
# near(칸 진입·차 밑 도킹)는 레인 축을 따라 움직인다. 2026-12-02 출고 칸 진입에서 진행 방향이 7°만 기울어도(옆 속도
# 0.036/0.3) 2 m 앞 보호 구역이 옆으로 0.24 m 밀려 차 앞뒤 0.27 m의 칸 펜스에 걸렸고, 정밀 도킹(2 mm/s)에서는 속도 방향이
# 제멋대로라 같은 펜스로 65 s 멈췄다. 그래서 near에서는 진행 방향을 몸체 주축으로 맞추고, 정밀 도킹 속도 이하는 제자리 고리로 본다.
NEAR_CREEP = .03                 # near에서 이 속도 이하(정밀 도킹 최고 0.02 m/s)는 RING으로 판정 m/s
NEAR_AXIS = .25                  # near에서 옆 성분이 주성분의 이 비율 이하면 주축 방향으로 본다
# full·near·cell 모두: 이 속도 이하로 기어갈 때(통로 끝 정차 보정)는 옆 비율과 상관없이 큰 성분의 몸체 축으로 본다.
# 2026-12-02 동쪽 복귀 통로 끝(목표 앞 35 mm)에서 (0.034, 0.015) m/s 옆 보정에 full 구역이 24° 기울어 차 앞 대각선의
# 끝벽을 잡아 멈췄고, 같은 명령이 이어져 미션 시간 제한으로 fault. 0.1 m/s 보호 길이(0.33 m) 동안 옆으로 움직이는 양은
# SIDE_MARGIN(0.2 m) 안이다.
CREEP_AXIS = .10
FIELDS = ("full", "near", "cell", "idle")
SCALE = {"clear": 1., "slow": SLOW_SCALE, "stop": 0.}


def rect_union(a, b):
    """두 축 정렬 직사각형 (x0, x1, y0, y1)을 감싸는 직사각형."""
    if a is None:
        return b
    if b is None:
        return a
    return (min(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), max(a[3], b[3]))


def transform_rect(rect, dx, dy, dyaw):
    """rect(물체 좌표)를 (dx, dy, dyaw)만큼 옮겨 AMR 좌표의 축 정렬 직사각형으로 감싼다(실은 차 외형)."""
    x0, x1, y0, y1 = rect
    c, s = math.cos(dyaw), math.sin(dyaw)
    xs, ys = [], []
    for x, y in ((x0, y0), (x0, y1), (x1, y0), (x1, y1)):
        xs.append(dx + c * x - s * y)
        ys.append(dy + s * x + c * y)
    return (min(xs), max(xs), min(ys), max(ys))


def inside(rect, x, y, pad=0.):
    return rect[0] - pad <= x <= rect[1] + pad and rect[2] - pad <= y <= rect[3] + pad


def stop_length(speed, accel):
    """보호 구역 길이(외형 앞부터): 반응 시간 동안 + 제동 거리 + 여유."""
    return speed * T_REACT + speed * speed / (2. * max(accel, 1e-6)) + STOP_EXTRA


def brake_speed(vel, remaining, accel):
    """목표까지 remaining m 남았을 때 구역 길이에 쓸 속도. 목표에서 선다는 걸 알면 그 앞에서 accel로 줄어드는 속도보다
    빠를 필요가 없다(필드 전환). 2026-12-01: 동쪽 복귀 통로 끝(x 13.1)을 1 m/s 구역(2.4 m)으로 보면 차 앞 3 m 너머
    공장 끝벽(x 16.4)이 들어와 영영 멈췄다."""
    vx, vy = vel
    speed = math.hypot(vx, vy)
    cap = math.sqrt(2. * max(accel, 1e-6) * max(remaining, 0.))
    if speed <= cap or speed < 1e-9:
        return vel
    k = max(cap, MIN_SPEED) / speed
    return (vx * k, vy * k)


def fail_safe(raw, healthy):
    """센서 이상(인터페이스 없음, 읽기 실패, 점 없음)이면 보호 정지. 안전 스캐너가 고장 때 출력(OSSD)을 끄는 것과 같다:
    못 본 것을 '사람 없음'으로 보면 안 된다(2026-11-30)."""
    return raw if healthy else "stop"


def judge(points, rect, vel, accel, field):
    """한 스캔의 판정. points: AMR 기준 (x, y) 목록, rect: 외형(실은 차 포함), vel: 가려는 속도 (vx, vy) AMR 기준.

    돌려주는 값 (raw, nearest): raw는 "clear"|"slow"|"stop", nearest는 외형 밖 가장 가까운 점까지 거리(m, 없으면 None).
    """
    if field == "idle":
        return "clear", None
    vx, vy = vel
    speed = math.hypot(vx, vy)
    moving = speed >= (NEAR_CREEP if field == "near" else MIN_SPEED)
    if moving and speed <= CREEP_AXIS:
        if abs(vx) >= abs(vy):
            vx, vy = math.copysign(speed, vx), 0.
        else:
            vx, vy = 0., math.copysign(speed, vy)
    elif moving and field in ("near", "cell"):
        if abs(vy) <= NEAR_AXIS * abs(vx):
            vx, vy = math.copysign(speed, vx), 0.
        elif abs(vx) <= NEAR_AXIS * abs(vy):
            vx, vy = 0., math.copysign(speed, vy)
    ux = uy = nx = ny = front = t0 = t1 = stop_len = warn_len = 0.
    if moving:
        ux, uy = vx / speed, vy / speed              # 진행 방향
        nx, ny = -uy, ux                             # 옆 방향
        corners = [(rect[i], rect[j]) for i in (0, 1) for j in (2, 3)]
        front = max(cx * ux + cy * uy for cx, cy in corners)
        side = [cx * nx + cy * ny for cx, cy in corners]
        margin = SIDE_MARGIN_CELL if field == "cell" else SIDE_MARGIN
        t0, t1 = min(side) - margin, max(side) + margin
        stop_len = stop_length(speed, accel)
        warn_len = stop_len + WARN_EXTRA if field in ("full", "cell") else 0.
    raw, nearest = "clear", None
    for x, y in points:
        if inside(rect, x, y, SELF_EPS):
            continue                                 # 자기 몸·실은 차·행거
        d = _rect_distance(rect, x, y)
        nearest = d if nearest is None or d < nearest else nearest
        if not moving:
            if d <= RING:
                raw = "stop"
            continue
        s = x * ux + y * uy - front                  # 외형 앞에서 진행 방향 거리
        t = x * nx + y * ny
        if s < 0. or not t0 <= t <= t1:
            continue
        if s <= stop_len:
            raw = "stop"
        elif s <= warn_len and raw == "clear":
            raw = "slow"
    return raw, nearest


def drop_inside_world(points, pose, rects, pad=SELF_EPS):
    """AMR 기준 점 중 World 축 정렬 직사각형(rects: (x0, x1, y0, y1)) 안의 점을 뺀다. pose: AMR World (x, y, yaw).
    B에 미리 서 있는 숨은 물리 AMR·차(들어오는 차의 물리 쌍둥이, 화면에 없음)를 장애물로 보지 않게 한다(2026-12-01:
    충돌체만 보는 라이다가 그 뒤끝을 보고 B 3.4 m 앞에서 멈췄다 섰다를 되풀이했다). 그 칸은 쌍둥이가 차지해 사람이 설 수 없다."""
    if not rects:
        return list(points)
    x0, y0, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    out = []
    for x, y in points:
        wx, wy = x0 + c * x - s * y, y0 + s * x + c * y
        if not any(inside(r, wx, wy, pad) for r in rects):
            out.append((x, y))
    return out


POST_CONTACT_PAD = .02           # 차 외형이 출구 기둥에 이만큼 가까워지면(실제 닿기 직전) 보호 정지 m

# 맵 고정 구조물(벽·기둥·펜스·레일·설비 다리)은 라이다가 봐도 멈추지 않는다(2026-12-02 사용자: "맵에 있는 것들은 인식해도
# 안 멈추게"). 지도에 있는 물체라 AMR 경로는 이미 그것을 피하게 짜여 있고, 멈춰야 할 것은 지도에 없는 사람·차·물체다.
# 대신 차 외형이 구조물에 실제로 닿기 직전(POST_CONTACT_PAD)이면 보호 정지한다(map_contact_rects).
LIDAR_Z = (.10, .35)             # 라이다 스캔면(높이 0.2 m) 근처를 지나는 물체만 m
MAP_THIN = 1.0                   # 감싼 직사각형의 짧은 변이 이 이하(벽·기둥·펜스)거나
MAP_AREA = 4.0                   # 넓이가 이 이하인 것만 뺀다 m². 바닥·경사로처럼 큰 판의 감싼 직사각형에 사람이 묻히지 않게
MAP_TALL = 1.0                   # 이보다 높은 구조물(벽·기둥)만 접촉 정지 대상(받침대처럼 차가 위로 지나는 것은 제외) m
MAP_RADIUS = 8.0                 # 판정 때 AMR에서 이 거리 안의 구조물만 본다 m


def map_rect(lo, hi):
    """맵 물체 하나의 World 감싼 상자(lo, hi: (x, y, z))로 라이다 판정에서 뺄 직사각형 (x0, x1, y0, y1, 키 큼)을 돌려준다.
    스캔면을 지나지 않거나 넓은 판이면 None."""
    if hi[2] < LIDAR_Z[0] or lo[2] > LIDAR_Z[1]:
        return None
    w, h = hi[0] - lo[0], hi[1] - lo[1]
    if min(w, h) > MAP_THIN and w * h > MAP_AREA:
        return None
    return (lo[0], hi[0], lo[1], hi[1], hi[2] - lo[2] > MAP_TALL)


def near_rects(rects, pose, radius=MAP_RADIUS):
    """pose(World x, y) 가까이의 직사각형만(판정 비용을 줄인다)."""
    x, y = pose[0], pose[1]
    return [r for r in rects if r[0] - radius < x < r[1] + radius and r[2] - radius < y < r[3] + radius]


def footprint_hits(rect, pose, rects, pad=POST_CONTACT_PAD):
    """AMR 기준 외형 rect(x0, x1, y0, y1)를 pose(World x, y, yaw)에 놓았을 때 World 직사각형(rects)과 pad 안으로 겹치나.
    라이다 판정에서 뺀 고정 설비(출구 라이트 커튼 기둥)에 차가 실제로 닿을 만큼 어긋났는지만 본다. 외형 네 모서리의
    World 감싼 직사각형으로 판단해 회전이 있으면 조금 넉넉하게(안전 쪽) 본다."""
    if not rects:
        return False
    x0, y0, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    xs, ys = [], []
    for bx in (rect[0], rect[1]):
        for by in (rect[2], rect[3]):
            xs.append(x0 + c * bx - s * by)
            ys.append(y0 + s * bx + c * by)
    fx0, fx1, fy0, fy1 = min(xs), max(xs), min(ys), max(ys)
    return any(fx0 < r[1] + pad and r[0] - pad < fx1 and fy0 < r[3] + pad and r[2] - pad < fy1 for r in rects)


def _rect_distance(rect, x, y):
    dx = max(rect[0] - x, 0., x - rect[1])
    dy = max(rect[2] - y, 0., y - rect[3])
    return math.hypot(dx, dy)


class SafetyMonitor:
    """판정 결과를 상태(clear/slow/stop)와 속도 배율로 바꾼다. 배율은 accel로 바뀐다(급정지·급출발 없음)."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.state = "clear"
        self.scale = 1.
        self.empty_t = 0.
        self.scan_t = SCAN_PERIOD                    # 첫 스텝에 바로 스캔
        self.nearest = None
        self.stopped_s = 0.                          # 안전 정지·외부 정지로 선 시간 누적

    def due(self, dt):
        """이번 스텝에 스캔할 차례인가(12.5 Hz)."""
        self.scan_t += dt
        if self.scan_t >= SCAN_PERIOD - 1e-9:
            self.scan_t = 0.
            return True
        return False

    def observe(self, raw, nearest, dt_scan=SCAN_PERIOD):
        """스캔 한 번의 판정을 상태에 반영한다. 상태가 바뀌면 True."""
        self.nearest = nearest
        before = self.state
        if raw == "stop":
            self.state, self.empty_t = "stop", 0.
        elif raw == "slow":
            self.empty_t = 0.
            if self.state == "clear":
                self.state = "slow"
        else:
            if self.state != "clear":
                self.empty_t += dt_scan
                if self.empty_t >= CLEAR_S - 1e-9:
                    self.state, self.empty_t = "clear", 0.
        return self.state != before

    def idle(self):
        """판정을 쉬는 단계(idle): 서 있으므로 상태를 비운다. 다음 단계가 처음 스캔에서 다시 본다."""
        changed = self.state != "clear"
        self.state, self.empty_t, self.nearest = "clear", 0., None
        return changed

    def ramp(self, dt, speed, accel, hold=False):
        """배율을 목표(상태·외부 정지)로 옮긴다. speed는 지금 방향의 최고 속도 — 감속도가 accel이 되게 한다."""
        target = 0. if hold else SCALE[self.state]
        rate = accel / max(speed, .05) * dt
        if self.scale > target:
            self.scale = max(target, self.scale - rate)
        else:
            self.scale = min(target, self.scale + rate)
        if self.scale <= 0. and target <= 0.:
            self.stopped_s += dt
        return self.scale
