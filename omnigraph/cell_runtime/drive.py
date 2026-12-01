"""AMR 차량 제어기: /cmd_vel(차체 기준 vx, vy, wz)을 사양 한계로 따른다 — Isaac 없이 import 가능한 순수 코드.

ROS 구동 모드(route["drive"] == "ros", 2026-12-01)에서 Amr.step_ros가 쓴다. 명령 속도는 축별 한계
(앞뒤 speed["x"], 옆 speed["y"], yaw speed["yaw"])로 자르고, 차체 속도는 speed["accel"]로만 바뀐다.
명령이 timeout 초 동안 새로 오지 않으면 목표를 0으로 두고 감속해 선다(mission이 죽어도 멈춤).
scale은 안전 라이다·인터록 배율(0~1)이다. 0이면 바로 선다(감속 램프는 SafetyMonitor가 이미 준다).
"""
import math


class CmdDrive:
    def __init__(self, speed, timeout=.5):
        self.speed = speed
        self.timeout = timeout
        self.reset()

    def reset(self):
        self.cmd = (0., 0., 0.)
        self.age = math.inf
        self.body = [0., 0.]                   # 지금 차체 기준 속도 (앞, 옆)

    def command(self, vx, vy, wz):
        s = self.speed
        self.cmd = (max(-s["x"], min(s["x"], vx)), max(-s["y"], min(s["y"], vy)),
                    max(-s["yaw"], min(s["yaw"], wz)))
        self.age = 0.

    def step(self, pose, dt, scale):
        """pose [x, y, yaw]를 제자리에서 옮기고 월드 속도 (vx, vy, wz)를 돌려준다."""
        self.age += dt
        if scale <= 0.:
            self.body = [0., 0.]
            return 0., 0., 0.
        want = self.cmd if self.age <= self.timeout else (0., 0., 0.)
        dx, dy = want[0] * scale - self.body[0], want[1] * scale - self.body[1]
        dv = math.hypot(dx, dy)
        lim = self.speed.get("accel", .25) * dt
        if dv > lim:
            dx, dy = dx * lim / dv, dy * lim / dv
        self.body[0] += dx
        self.body[1] += dy
        if abs(self.body[0]) < 1e-9 and abs(self.body[1]) < 1e-9:
            self.body = [0., 0.]
        wz = want[2] * scale
        c, s = math.cos(pose[2]), math.sin(pose[2])
        vx, vy = c * self.body[0] - s * self.body[1], s * self.body[0] + c * self.body[1]
        pose[0] += vx * dt
        pose[1] += vy * dt
        pose[2] = math.atan2(math.sin(pose[2] + wz * dt), math.cos(pose[2] + wz * dt))
        return (vx, vy, wz) if (vx or vy or wz) else (0., 0., 0.)
