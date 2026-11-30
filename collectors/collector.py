"""셀 수집기: 도메인 102 레일 셀 토픽 → derive → 중앙 PostgreSQL에 바로 쓴다.

    source /opt/ros/jazzy/setup.bash; set -a; . ./.env; set +a     # CELL_DB_URL
    ROS_DOMAIN_ID=102 python3 -m collectors.collector [--host 10.10.0.2]

DB와 같은 PC(10.10.0.4)에서 돈다. DB 연결이 끊기면 종료한다(pm2가 다시 켠다: collectors/ecosystem.config.js, 그 사이 실행은 기록 없음).
"""
import argparse
import os
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from collectors import db  # noqa: E402
from collectors.derive import Deriver  # noqa: E402


class Collector(Node):
    def __init__(self, conn, host):
        super().__init__("cell_collector")
        self.conn, self.deriver = conn, Deriver(host=host)
        self.received = self.written = 0
        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        for topic in self.deriver.topics():
            self.create_subscription(String, topic, lambda msg, t=topic: self.on_message(t, msg.data), qos)
        self.create_subscription(Clock, "/clock", self.on_clock, qos_profile_sensor_data)
        self.create_timer(10., lambda: self.get_logger().info(
            "받음 %d, 쓴 줄 %d, 실행 %s" % (self.received, self.written,
                                         self.deriver.run.id[:8] if self.deriver.run else "-")))
        self.get_logger().info("구독 %d개 + /clock" % len(self.deriver.topics()))

    def save(self, rows):
        if not rows:
            return
        import psycopg
        try:
            db.insert(self.conn, rows)
            self.written += len(rows)
        except psycopg.OperationalError as error:       # DB 연결 끊김: 종료하고 다시 켜지게
            self.get_logger().fatal("DB 연결 끊김, 종료: %s" % error)
            raise SystemExit(1)
        except Exception as error:                      # 그 줄의 문제: 기록하고 계속
            self.get_logger().error("쓰기 실패 %s: %s" % ([r.table for r in rows], error))

    def on_message(self, topic, text):
        self.received += 1
        self.save(self.deriver.on_message(topic, text, time.time()))

    def on_clock(self, msg):
        self.save(self.deriver.on_clock(msg.clock.sec + msg.clock.nanosec * 1e-9, time.time()))


def main():
    ap = argparse.ArgumentParser(description="셀 수집기 (도메인은 ROS_DOMAIN_ID)")
    ap.add_argument("--host", default="10.10.0.2", help="runs.host에 넣을 셀 PC")
    args = ap.parse_args()
    url = os.environ.get("CELL_DB_URL")
    if not url:
        sys.exit("CELL_DB_URL 없음 (.env)")
    conn = db.connect(url)
    rclpy.init()
    node = Collector(conn, args.host)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save(node.deriver.close(time.time()))
        node.destroy_node()
        conn.close()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
