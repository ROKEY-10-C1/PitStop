"""관제 수신 서버: ROS 토픽을 받아(수신 전용) 웹 화면에 상태 JSON을 준다.

    ros_set   # source /opt/ros/jazzy/setup.bash
    python3 -m services.control_tower.app.server [--port 8770]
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
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..", "..", "..")))
sys.path.insert(0, HERE)

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from common.amr_topics import amr_topics  # noqa: E402
from common.contract import robot_slots  # noqa: E402
from services.vision.vision_service.contract import RESULT_TOPIC as VISION_RESULT  # noqa: E402
from live import Live  # noqa: E402
from model import CellModel  # noqa: E402
from services.vision.tire_judge.contract import EVENT_TOPIC as TIRE_EVENT, VERDICT_TOPIC as TIRE_VERDICT  # noqa: E402

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


def subscribed_topics(model):
    """(topic, latched) 목록: 계약 모듈에서 만든 이름만 쓴다."""
    out = [(t, False) for t in model.topic_slot]
    out += [(t, False) for t in amr_topics("feedback")]
    out += [(t, True) for t in amr_topics("status")]      # mission.py의 실제 구간(leg)·단계(phase), 래치
    out += [(t, True) for t in amr_topics("safety")]
    out += [("/cell/order_state", True), ("/cell/hold_state", True)]
    out += [(VISION_RESULT, False), (TIRE_VERDICT, False), (TIRE_EVENT, False)]
    return out


def expected_topics(model):
    """진단 표에 늘 보일 토픽과 기대 주기. 오지 않는 토픽도 '미수신'으로 보이게 한다."""
    exp = {t: None for t, _ in subscribed_topics(model)}
    exp.update({t: (10 if t.endswith("/feedback") else None) for t in model.topic_slot})
    exp.update({t: 50 for t in joint_topics().values()})
    exp["/clock"] = 0                     # 0 = 주기적으로 와야 하지만 기대 Hz는 정하지 않음
    exp.update({t: 0 for t in amr_topics("feedback")})
    return exp


def joint_topics():
    """팔 4대(장착·체결 좌우)의 joint_states. 레일은 관절이 없다."""
    return {name: "/" + state.rsplit("/", 1)[0] + "/joint_states"
            for name, (cmd, state) in robot_slots().items() if not name.startswith("rail")}


def handle_text(model, live, topic, text):
    """문자열 토픽 하나를 화면 상태에 넣는다(ROS 수신과 --demo가 같이 쓴다). 잠금은 부르는 쪽이 잡는다."""
    live.seen(topic)
    if topic == VISION_RESULT:
        return live.on_vision(text)
    if topic in (TIRE_VERDICT, TIRE_EVENT):
        return
    model.ingest(topic, text)
    slot = model.topic_slot.get(topic)
    if slot and slot[1] == "feedback" and slot[0].startswith("fasten"):
        try:
            data = json.loads(text)
        except ValueError:
            return
        live.on_fasten_feedback(slot[0], data, model.order_id, model.sim_t)


class Listener(Node):
    def __init__(self, model, lock, live):
        super().__init__("cn7_control_tower")
        self.model, self.lock, self.live = model, lock, live
        for topic, latched in subscribed_topics(model):
            self.create_subscription(String, topic, partial(self.on_text, topic), LATCHED if latched else 10)
        for arm, topic in joint_topics().items():
            self.create_subscription(JointState, topic, partial(self.on_joint, arm, topic), 10)
        self.create_subscription(Clock, "/clock", self.on_clock, 10)

    def on_text(self, topic, msg):
        with self.lock:
            handle_text(self.model, self.live, topic, msg.data)

    def on_joint(self, arm, topic, msg):
        with self.lock:
            self.live.seen(topic)
            self.live.on_joint(arm, msg.name, msg.position, msg.velocity, msg.effort,
                               msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)

    def on_clock(self, msg):
        with self.lock:
            self.live.seen("/clock")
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


def make_handler(model, lock, routes, live=None):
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
            if url.path.startswith("/api/live/") and live is not None:
                name = url.path.rsplit("/", 1)[1]
                with lock:
                    view = {"topics": lambda: {"topics": live.topic_view(expected_topics(model)), "since": live.started},
                            "joints": live.joint_view, "precision": live.precision_view, "vision": live.vision_view}.get(name)
                    return self.send_json(view() if view else {"error": "없는 이름"}, 200 if view else 404)
            if url.path in routes:
                query = {k: v[-1] for k, v in parse_qs(url.query).items()}
                try:
                    out = routes[url.path](query)
                    if isinstance(out, dict) and "_csv" in out:          # 내보내기: 파일로 내려준다
                        body = out["_csv"].encode("utf-8")
                        self.send_response(200)
                        self.send_header("Content-Type", "text/csv; charset=utf-8")
                        self.send_header("Content-Disposition", 'attachment; filename="%s"' % out["_name"])
                        self.send_header("Content-Length", str(len(body)))
                        self.end_headers()
                        self.wfile.write(body)
                        return
                    return self.send_json(out)
                except Exception as exc:   # DB 끊김 등: 화면이 이유를 보이게 한다
                    return self.send_json({"error": "%s: %s" % (type(exc).__name__, exc)}, 503)
            super().do_GET()

        def do_POST(self):
            # 관제 화면 안의 기록(알람 확인)만 받는다. 셀에는 아무것도 보내지 않는다.
            parts = urlparse(self.path).path.strip("/").split("/")
            if parts == ["api", "live", "joints", "reset"] and live is not None:
                with lock:
                    live.reset_joint_peaks()
                return self.send_json({"ok": True})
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
    ap.add_argument("--demo", nargs="?", const="normal", choices=["normal", "stall", "fail"],
                    help="ROS 없이 서버 안에서 가짜 셀·관절·비전 값을 만들어 화면만 본다(셀과 섞이지 않는다)")
    ap.add_argument("--demo-speed", type=float, default=4.0)
    ap.add_argument("--no-ros", action="store_true", help="토픽을 받지 않고 DB 페이지만 띄운다(셀이 도는 중 화면 확인용)")
    args = ap.parse_args()
    model, lock, live = CellModel(), threading.Lock(), Live()
    if args.demo:
        from demo import start_demo
        start_demo(model, live, lock, handle_text, joint_topics(), VISION_RESULT, speed=args.demo_speed,
                   stall=args.demo == "stall", fail=args.demo == "fail")
        args.no_ros = True
    if args.no_ros:
        httpd = ThreadingHTTPServer((args.bind, args.port), make_handler(model, lock, load_api(), live))
        print("관제 화면 http://%s:%d/ (ROS 끔%s)" % (args.bind, args.port, ", 더미 데이터" if args.demo else ": 실시간 칸은 비어 있다"), flush=True)
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            pass
        return
    os.environ.setdefault("ROS_DOMAIN_ID", os.environ.get("CN7_ROS_DOMAIN", "103"))   # 기본 운영 도메인 103
    rclpy.init()
    node = Listener(model, lock, live)
    httpd = ThreadingHTTPServer((args.bind, args.port), make_handler(model, lock, load_api(), live))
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
