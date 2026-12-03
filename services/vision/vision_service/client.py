"""Isaac 셀 쪽 비전 요청(2026-12-02). 찍은 RGB-D를 비전 노드로 보내고 응답을 물리 스텝마다 확인한다.

    p = call("mount_wheel", {"rgb": ..., ...})   # 보내기(REMOTE=False면 그 자리에서 계산해 끝난 상태)
    p.done()                                       # 스텝마다 확인(시간 초과면 오류로 끝남)
    result = p.value()                             # 결과 dict, 실패면 RuntimeError
    result = yield from wait(p, hold)              # generator 제어(장착)에서: 기다리는 동안 hold()로 제자리

ROS2는 Isaac 내장 rclpy(isaacsim.ros2.bridge, isaac/run.sh --isaac)를 쓴다. 응답 수신은 백그라운드 스레드다.
"""
from __future__ import annotations
import os

import json
import threading
import time
import uuid

import numpy as np

from . import compute
from .contract import FORMAT, REMOTE, REQUEST_TOPIC, RESULT_TOPIC, TIMEOUT_S, pack

_LOCK = threading.Lock()
_ROS = {}
_REPLIES = {}


def _start():
    with _LOCK:
        if _ROS:
            return _ROS
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CompressedImage
        from std_msgs.msg import String

        if not rclpy.ok():
            os.environ.setdefault("ROS_DOMAIN_ID", os.environ.get("CN7_ROS_DOMAIN", "103"))   # 기본 운영 도메인 103
            rclpy.init()
        node = rclpy.create_node("cn7_vision_client")
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        pub = node.create_publisher(CompressedImage, REQUEST_TOPIC, qos)

        def on_result(msg):
            try:
                reply = json.loads(msg.data)
            except ValueError:
                return
            with _LOCK:
                _REPLIES[reply.get("id")] = reply

        node.create_subscription(String, RESULT_TOPIC, on_result, QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        threading.Thread(target=executor.spin, daemon=True).start()
        _ROS.update(node=node, pub=pub, msg=CompressedImage)
        return _ROS


class Pending:
    def __init__(self, fn, rid=None, result=None, error=None, subscribers=None):
        self.fn, self.rid, self._result, self._error = fn, rid, result, error
        self.sent = time.monotonic()
        self.subscribers = subscribers
        self.compute_ms = None
        self.bytes = None
        self.send_error = None
        self._done = rid is None

    def done(self):
        if self._done:
            return True
        if self.send_error is not None:
            self._done, self._error = True, self.send_error
            return True
        with _LOCK:
            reply = _REPLIES.pop(self.rid, None)
        if reply is not None:
            self._done = True
            self.compute_ms = reply.get("compute_ms")
            if reply.get("ok"):
                self._result = reply.get("result")
            else:
                self._error = "vision node error (%s): %s" % (self.fn, reply.get("error"))
        elif time.monotonic() - self.sent > TIMEOUT_S:
            self._done = True
            self._error = ("vision node no reply in %.0f s (%s, %s subscriber(s) on %s) — run_vision.sh가 떠 있는지 확인"
                           % (TIMEOUT_S, self.fn, self.subscribers, REQUEST_TOPIC))
        return self._done

    def value(self):
        if not self.done():
            raise RuntimeError("vision result not ready (%s)" % self.fn)
        if self._error is not None:
            raise RuntimeError(self._error)
        return self._result


def call(fn, arrays, meta=None, robot=""):
    """비전 계산 요청. REMOTE=False면 같은 함수를 여기서 바로 부른다(검증 모드)."""
    meta = dict(meta or {}, robot=robot)
    if not REMOTE:
        try:
            result, _ = compute.run(fn, arrays, meta)
            # 원격과 같은 모양(JSON 값)으로 맞춘다
            from .contract import dumps
            return Pending(fn, result=json.loads(dumps(result)))
        except Exception as error:      # 원격과 같이 실패로 돌려준다
            return Pending(fn, error="vision error (%s): %s" % (fn, error))
    ros = _start()
    rid = uuid.uuid4().hex
    p = Pending(fn, rid=rid, subscribers=ros["pub"].get_subscription_count())
    # 압축·발행은 백그라운드 스레드에서(물리 스텝을 멈추지 않게). 주석기 버퍼가 바뀔 수 있어 복사해 넘긴다
    arrays = {k: np.array(v, copy=True) for k, v in arrays.items()}

    def send():
        try:
            msg = ros["msg"]()
            msg.header.frame_id = robot
            msg.format = FORMAT
            msg.data = pack(fn, rid, arrays, meta)
            p.bytes = len(msg.data)
            ros["pub"].publish(msg)
        except Exception as error:
            p.send_error = "vision request not sent (%s): %s" % (fn, error)
    threading.Thread(target=send, daemon=True).start()
    return p


def wait(p, hold=None):
    """generator: 응답이 올 때까지 물리 스텝을 넘긴다(hold()로 로봇 제자리). 결과 dict 반환, 실패면 RuntimeError."""
    while not p.done():
        if hold is not None:
            hold()
        yield
    return p.value()
