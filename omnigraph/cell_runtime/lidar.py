"""AMR 안전 라이다 2개(PhysX Lidar) 읽기 — 점을 AMR 기준 (x, y)로 모은다.

라이다 prim은 빌더가 /World/RosAmr 아래에 만든다(build_cell_graph.author_safety). 사양은 Gazebo AMR
(amr_part/tools/gz_robot.py, SICK S300 × 2)과 같다: 270°, 0.5°(541점), 0.1~30 m, 잡음 σ 0.01 m.
PhysX Lidar는 충돌체만 본다(보이기용 물체는 안 보임). rotationRate 0이라 물리 스텝마다 한 바퀴 전체를 준다.
"""
import math
import random

import carb

NOISE_SIGMA = .01                     # Gazebo gpu_lidar 잡음과 같게


class Lidars:
    def __init__(self, sensors):
        """sensors: [{"path", "x", "y", "yaw", "fov", "min", "max"}] (AMR 기준 장착 자세, 각도 rad)."""
        self.sensors = list(sensors)
        self.rng = random.Random(1)
        self.iface = None
        self.warned = set()
        self.healthy = False                  # 마지막 read()에서 모든 라이다를 읽었는가(아니면 safety.fail_safe가 정지)
        try:
            import omni.kit.app
            omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate("isaacsim.sensors.physx", True)
            from isaacsim.sensors.physx import _range_sensor
            self.iface = _range_sensor.acquire_lidar_sensor_interface()
        except Exception as error:                    # 확장이 꺼져 있으면 healthy가 계속 False → 보호 정지
            carb.log_error("[CellGraph] PhysX 라이다 인터페이스 없음: %s — 판정 구간에서 AMR은 보호 정지한다" % error)

    @property
    def ok(self):
        return self.iface is not None

    def _warn(self, key, text):
        if key not in self.warned:
            self.warned.add(key)
            carb.log_warn("[CellGraph] " + text)

    def read(self):
        """두 라이다 점 목록 [(x, y)] (AMR 기준). 못 읽은 라이다는 빼고 경고(한 번), healthy를 False로."""
        points = []
        self.healthy = self.iface is not None
        if self.iface is None:
            return points
        for s in self.sensors:
            try:
                depth = self.iface.get_linear_depth_data(s["path"])
                azimuth = self.iface.get_azimuth_data(s["path"])
            except Exception as error:
                self._warn(s["path"], "라이다 %s 읽기 실패: %s" % (s["path"], error))
                self.healthy = False
                continue
            ranges = _columns(depth)
            if not ranges:
                self._warn(s["path"] + ":empty", "라이다 %s 점 없음(아직 물리 스텝 전?)" % s["path"])
                self.healthy = False
                continue
            angles = _angles(azimuth, len(ranges), s["fov"])
            cs, sn = math.cos(s["yaw"]), math.sin(s["yaw"])
            for r, a in zip(ranges, angles):
                if not s["min"] <= r < s["max"] * .999:
                    continue                          # 안 맞음(최대 거리) 또는 최소 거리 안
                r += self.rng.gauss(0., NOISE_SIGMA)
                lx, ly = r * math.cos(a), r * math.sin(a)
                points.append((s["x"] + cs * lx - sn * ly, s["y"] + sn * lx + cs * ly))
        return points


def _columns(depth):
    """깊이 배열(열 × 행 또는 1차원)을 열마다 가장 가까운 거리 하나로."""
    try:
        rows = [list(c) if hasattr(c, "__len__") else [c] for c in depth]
    except TypeError:
        return []
    return [float(min(c)) for c in rows if len(c)]


def _angles(azimuth, n, fov):
    """열 방위각(rad). 인터페이스 값을 쓰되 개수가 다르거나 도 단위면 맞추고, 없으면 시야각을 고르게 나눈다."""
    try:
        values = [float(a) for a in azimuth]
    except TypeError:
        values = []
    if len(values) == n:
        if max(abs(v) for v in values) > 2 * math.pi + .1:
            values = [math.radians(v) for v in values]
        return values
    if n == 1:
        return [0.]
    return [-fov / 2 + fov * i / (n - 1) for i in range(n)]
