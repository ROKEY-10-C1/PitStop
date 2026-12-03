#!/usr/bin/env python3
"""라이다 두 개(/scan_front_left, /scan_rear_right) → base_link 기준 360° /scan_merged (AMCL 입력, 2026-12-01).

차를 들면 차체·받침대가 한쪽 라이다를 가려, 앞왼쪽 하나만 쓰던 AMCL이 23 cm·1.2° 흘렀다(cycle3).
라이다 장착 위치는 isaac/build_cell_graph.py LIDARS와 같다(launch/localization.launch.py도 같은 값).
"""
import math
import os
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from geom import merge_scans  # noqa: E402

LIDARS = {'scan_front_left': (.92, .32, math.radians(45.)), 'scan_rear_right': (-.92, -.32, math.radians(-135.))}
N = 720                                    # 0.5° 칸
# 실은 CN7(4.71 × 1.825 m) + 여유 5 cm: 차 하부·행거 점은 AMR과 같이 움직여 AMCL을 끌고 갔다(2026-12-01 cycle10 35 cm).
# 빈 AMR일 때도 같은 사각형을 뺀다(위치 추정에만 해당, 안전 판정은 Isaac이 따로 한다).
IGNORE = (-2.405, 2.405, -.9625, .9625)


class ScanMerge(Node):
    def __init__(self):
        super().__init__('scan_merge')
        self.last = {}
        self.pub = self.create_publisher(LaserScan, 'scan_merged', qos_profile_sensor_data)
        for topic in LIDARS:
            self.create_subscription(LaserScan, topic, lambda m, t=topic: self.on_scan(t, m), qos_profile_sensor_data)

    def on_scan(self, topic, msg):
        self.last[topic] = msg
        if topic != 'scan_front_left' or len(self.last) < len(LIDARS):
            return
        names = list(LIDARS)
        scans = [(self.last[t].angle_min, self.last[t].angle_max, self.last[t].angle_increment,
                  list(self.last[t].ranges)) for t in names]
        range_max = max(self.last[t].range_max for t in names)
        out = LaserScan()
        out.header.stamp, out.header.frame_id = msg.header.stamp, 'base_link'
        out.angle_min, out.angle_increment = -math.pi, 2 * math.pi / N
        out.angle_max = out.angle_min + (N - 1) * out.angle_increment
        out.scan_time, out.range_min, out.range_max = msg.scan_time, 0.05, range_max
        out.ranges = merge_scans(scans, [LIDARS[t] for t in names], N, range_max, IGNORE)
        self.pub.publish(out)


def main():
    os.environ.setdefault("ROS_DOMAIN_ID", os.environ.get("CN7_ROS_DOMAIN", "103"))   # 기본 운영 도메인 103
    rclpy.init()
    node = ScanMerge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
