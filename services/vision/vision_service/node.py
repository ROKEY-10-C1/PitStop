"""손목 카메라 비전 노드(2026-12-02, 인식 PC 10.10.0.4에서 실행). 체결 D455·장착 D405 RGB-D 요청을 받아 계산해 돌려준다.

    bash services/vision/vision_service/run_vision.sh

/cn7_vision/request(CompressedImage, npz) → compute.FUNCTIONS → /cn7_vision/result(String JSON).
요청은 받은 순서대로 하나씩 계산한다(체결 촬영은 한 로봇씩, 장착은 한 장씩).
"""
from __future__ import annotations

import os
import sys
import time

_REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
if _REPO not in sys.path:
    sys.path.insert(0, _REPO)

import rclpy  # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from sensor_msgs.msg import CompressedImage  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from services.vision.vision_service import compute  # noqa: E402
from services.vision.vision_service.contract import (FORMAT, NODE_NAME, REQUEST_TOPIC, RESULT_TOPIC,  # noqa: E402
                                                dumps, unpack)


def main():
    os.environ.setdefault("ROS_DOMAIN_ID", os.environ.get("CN7_ROS_DOMAIN", "103"))   # 기본 운영 도메인 103
    rclpy.init()
    node = rclpy.create_node(NODE_NAME)
    log = node.get_logger()
    compute.warmup()
    pub = node.create_publisher(String, RESULT_TOPIC, QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
    count = {"n": 0}

    def on_request(msg):
        t_recv = time.time()
        rid, fn = "?", "?"
        if msg.format != FORMAT:
            log.warn("모르는 형식 %r (frame_id %s)" % (msg.format, msg.header.frame_id))
            return
        try:
            fn, rid, arrays, meta = unpack(msg.data)
            if fn not in compute.FUNCTIONS:
                raise KeyError("unknown fn %s" % fn)
            result, ms = compute.run(fn, arrays, meta)
            reply = {"id": rid, "fn": fn, "ok": True, "result": result, "compute_ms": round(ms, 1),
                     "robot": meta.get("robot", ""), "node": NODE_NAME}
        except Exception as error:               # 실패도 응답한다(Isaac이 기다리지 않게)
            import traceback
            traceback.print_exc()
            reply = {"id": rid, "fn": fn, "ok": False, "error": "%s: %s" % (type(error).__name__, error),
                     "node": NODE_NAME}
        pub.publish(String(data=dumps(reply)))
        count["n"] += 1
        summary = reply.get("result") or {}
        brief = (summary.get("record", {}).get("quality") if fn == "fasten_frame"
                 else summary.get("spin_deg") if fn == "mount_wheel" else summary.get("meas"))
        log.info("#%d %s %s %s → %s (%.0f kB, 계산 %s ms, 총 %.0f ms)"
                 % (count["n"], reply.get("robot", ""), fn, rid[:8], brief if reply["ok"] else reply["error"],
                    len(msg.data) / 1024, reply.get("compute_ms"), (time.time() - t_recv) * 1000))

    node.create_subscription(CompressedImage, REQUEST_TOPIC, on_request,
                             QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
    log.info("cn7_vision ready: %s -> %s (ROS_DOMAIN_ID=%s)" % (REQUEST_TOPIC, RESULT_TOPIC,
                                                                 os.environ.get("ROS_DOMAIN_ID", "103")))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # pm2 stop(SIGINT)·재부팅·kill(SIGTERM)
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
