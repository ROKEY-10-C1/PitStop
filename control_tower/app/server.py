"""관제 수신 서버: ROS 토픽을 받아(수신 전용) 웹 화면에 상태 JSON을 준다.

    ros_set   # source /opt/ros/jazzy/setup.bash
    python3 control_tower/app/server.py [--port 8770]
    → http://127.0.0.1:8770/

명령은 보내지 않는다. 도메인·RMW는 실행한 Bash 환경을 따른다(ROS_DOMAIN_ID).
"""
import argparse
import json
import os
import sys
import threading
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..", "..")))
sys.path.insert(0, HERE)

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from cn7_common.amr_topics import amr_topics  # noqa: E402
from model import CellModel  # noqa: E402

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


def subscribed_topics(model):
    """(topic, latched) 목록: 계약 모듈에서 만든 이름만 쓴다."""
    out = [(t, False) for t in model.topic_slot]
    out += [(t, False) for t in amr_topics("feedback")]
    out += [(t, True) for t in amr_topics("safety")]
    out += [("/cell/order_state", True), ("/cell/hold_state", True)]
    return out


class Listener(Node):
    def __init__(self, model, lock):
        super().__init__("cn7_control_tower")
        self.model, self.lock = model, lock
        for topic, latched in subscribed_topics(model):
            self.create_subscription(String, topic, partial(self.on_text, topic), LATCHED if latched else 10)
        self.create_subscription(Clock, "/clock", self.on_clock, 10)

    def on_text(self, topic, msg):
        with self.lock:
            self.model.ingest(topic, msg.data)

    def on_clock(self, msg):
        with self.lock:
            self.model.on_clock(msg.clock.sec + msg.clock.nanosec * 1e-9)


def load_api():
    """api/<이름>.py의 ROUTES {"/api/...": fn(query: dict) -> dict}를 모은다. 페이지별 DB 조회는 여기에 둔다."""
    import importlib
    routes = {}
    for f in sorted(os.listdir(os.path.join(HERE, "api"))):
        if f.endswith(".py") and not f.startswith("_"):
            mod = importlib.import_module("api." + f[:-3])
            routes.update(getattr(mod, "ROUTES", {}))
    return routes


def make_handler(model, lock, routes):
    from urllib.parse import parse_qs, urlparse

    class Handler(SimpleHTTPRequestHandler):
        def __init__(self, *a, **kw):
            super().__init__(*a, directory=os.path.join(HERE, "static"), **kw)

        def send_json(self, data, code=200):
            body = json.dumps(data, ensure_ascii=False, default=str).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            url = urlparse(self.path)
            if url.path == "/api/state":
                with lock:
                    return self.send_json(model.snapshot())
            if url.path == "/api/alarms":
                with lock:
                    return self.send_json(model.alarm_view())
            if url.path in routes:
                query = {k: v[-1] for k, v in parse_qs(url.query).items()}
                try:
                    return self.send_json(routes[url.path](query))
                except Exception as exc:   # DB 끊김 등: 화면이 이유를 보이게 한다
                    return self.send_json({"error": "%s: %s" % (type(exc).__name__, exc)}, 503)
            super().do_GET()

        def do_POST(self):
            # 관제 화면 안의 기록(알람 확인)만 받는다. 셀에는 아무것도 보내지 않는다.
            parts = urlparse(self.path).path.strip("/").split("/")
            if len(parts) == 4 and parts[:2] == ["api", "alarms"] and parts[3] == "ack" and parts[2].isdigit():
                with lock:
                    return self.send_json({"ok": model.ack(int(parts[2]))})
            self.send_json({"error": "not found"}, 404)

        def log_message(self, *a):
            pass
    return Handler


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8770)
    ap.add_argument("--bind", default="127.0.0.1")
    args = ap.parse_args()
    model, lock = CellModel(), threading.Lock()
    rclpy.init()
    node = Listener(model, lock)
    httpd = ThreadingHTTPServer((args.bind, args.port), make_handler(model, lock, load_api()))
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    node.get_logger().info("관제 화면 http://%s:%d/ (도메인 %s, 수신 전용)" % (args.bind, args.port, os.environ.get("ROS_DOMAIN_ID", "0")))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        httpd.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
