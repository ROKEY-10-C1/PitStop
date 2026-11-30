"""Real ROS 2 adapter. Imports ROS only inside the worker thread."""
from __future__ import annotations
from collections import deque
from dataclasses import dataclass
import json
import os
import queue
import threading
import time
import uuid

from PySide6.QtCore import QThread, Signal

def plain(value, budget=65536):
    """ROS messages are expected to be small status messages, not image buffers."""
    from rosidl_runtime_py.convert import message_to_ordereddict
    data = message_to_ordereddict(value)
    # Conversion output includes arrays for some ROS field types.
    def normal(x):
        if isinstance(x, dict):
            return {str(k): normal(v) for k,v in x.items()}
        if isinstance(x, (list, tuple)):
            return [normal(v) for v in x]
        if hasattr(x, "tolist"):
            return normal(x.tolist())
        if hasattr(x, "item"):
            return x.item()
        return x
    data = normal(data)
    encoded = json.dumps(data, ensure_ascii=False, allow_nan=False)
    if len(encoded.encode("utf-8")) > budget:
        raise ValueError("상태 메시지 64KiB 제한 초과. 이미지/점군 대신 상태 토픽을 연결하세요.")
    return data

class RosWorker(QThread):
    health = Signal(str, str)
    graph = Signal(object)
    interface = Signal(str, object)

    def __init__(self, bindings):
        super().__init__()
        self.bindings = list(bindings)
        self.commands = queue.Queue()
        self.lock = threading.Lock()
        self.inbox = deque(maxlen=2000)
        self.dropped = 0
        self.topic_stats = {}
        self.total_received = 0
        self.stop_requested = threading.Event()
        self.subscription_status = {}

    def stop(self):
        self.stop_requested.set()

    def inspect_type(self, message_type):
        self.commands.put(("type", message_type))

    def probe(self, topic, message_type):
        self.commands.put(("probe", (topic, message_type)))

    def drain(self):
        with self.lock:
            items = list(self.inbox)
            self.inbox.clear()
            stats = {k: dict(v) for k,v in self.topic_stats.items()}
            return items, stats, self.dropped, self.total_received, dict(self.subscription_status)

    def put(self, item):
        with self.lock:
            if len(self.inbox) == self.inbox.maxlen:
                self.dropped += 1
            self.inbox.append(item)

    def run(self):
        context = node = executor = None
        try:
            import rclpy
            from rclpy.context import Context
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
            from rosidl_runtime_py.utilities import get_message

            context = Context()
            rclpy.init(args=[], context=context)
            node = rclpy.create_node("cn7_monitor_" + uuid.uuid4().hex[:8], context=context)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)
            subscriptions = {}
            probes = []

            def callback(topic, typ):
                def receive(message):
                    now = time.monotonic()
                    key = (topic, typ)
                    with self.lock:
                        self.total_received += 1
                        stat = self.topic_stats.setdefault(key, {"count":0, "last":now, "first":now,
                                                                "previous":None, "hz":0., "error":""})
                        prev = stat["last"]
                        stat["count"] += 1
                        stat["last"] = now
                        if now > prev and stat["count"] > 1:
                            stat["hz"] = 1 / (now - prev)
                    try:
                        data = plain(message)
                        with self.lock:
                            stat["error"] = ""
                        self.put(("message", topic, typ, data, now))
                    except Exception as exc:
                        with self.lock:
                            changed = stat["error"] != str(exc)
                            stat["error"] = str(exc)
                        if changed:
                            self.put(("error", topic, typ, str(exc), now))
                return receive

            for b in self.bindings:
                if not b.configured or (b.topic, b.message_type) in subscriptions:
                    continue
                key = b.topic, b.message_type
                try:
                    cls = get_message(b.message_type)
                    qos = QoSProfile(
                        depth=b.depth,
                        reliability=ReliabilityPolicy.RELIABLE if b.reliability=="reliable" else ReliabilityPolicy.BEST_EFFORT,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL if b.durability=="transient_local" else DurabilityPolicy.VOLATILE)
                    subscriptions[key] = node.create_subscription(cls, b.topic, callback(*key), qos)
                    with self.lock:
                        self.subscription_status[key] = "구독 생성"
                except Exception as exc:
                    with self.lock:
                        self.subscription_status[key] = f"구독 오류: {exc}"
                    self.put(("error", *key, f"구독 생성 실패: {exc}", time.monotonic()))
            self.health.emit("CONNECTED", f"ROS2 연결 · Domain {os.getenv('ROS_DOMAIN_ID', '0')} · {len(subscriptions)}개 구독")
            next_graph = 0.
            while not self.stop_requested.is_set() and context.ok():
                executor.spin_once(timeout_sec=.05)
                while not self.commands.empty():
                    action, value = self.commands.get_nowait()
                    try:
                        if action == "type":
                            from .model import leaves
                            cls = get_message(value)
                            schema = dict(cls().get_fields_and_field_types())
                            values = plain(cls())
                            fields = [{"path":path, "default":v} for path,v in leaves(values)]
                            self.interface.emit(value, {"schema":schema, "fields":fields})
                        elif action == "probe":
                            topic, typ = value
                            if (topic, typ) in subscriptions:
                                continue
                            # Probe subscription expires after 15s, never becomes process state.
                            cls = get_message(typ)
                            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                             durability=DurabilityPolicy.VOLATILE)
                            sub = node.create_subscription(cls, topic, callback(topic, typ), qos)
                            probes.append((time.monotonic()+15, sub))
                    except Exception as exc:
                        self.interface.emit(str(value), {"error":str(exc)})
                now = time.monotonic()
                for expiry, sub in list(probes):
                    if now >= expiry:
                        node.destroy_subscription(sub)
                        probes.remove((expiry,sub))
                if now >= next_graph:
                    next_graph = now + 2
                    topics = []
                    for topic, types in node.get_topic_names_and_types():
                        try:
                            pubs = node.get_publishers_info_by_topic(topic)
                            offers = [{
                                "node":f"{p.node_namespace.rstrip('/')}/{p.node_name}",
                                "type":p.topic_type,
                                "reliability":str(p.qos_profile.reliability),
                                "durability":str(p.qos_profile.durability)} for p in pubs]
                        except Exception:
                            offers = []
                        topics.append({"name":topic, "types":types, "publishers":offers})
                    self.graph.emit({"topics":topics, "nodes":[f"{ns.rstrip('/')}/{name}"
                                      for name,ns in node.get_node_names_and_namespaces()]})
        except ModuleNotFoundError as exc:
            self.health.emit("ERROR", f"ROS2 환경 미로드: {exc}. ROS2 및 사용자 메시지 workspace를 source한 Python으로 실행하세요.")
        except Exception as exc:
            self.health.emit("ERROR", f"ROS2 오류: {type(exc).__name__}: {exc}")
        finally:
            if executor:
                executor.shutdown(timeout_sec=1)
            if node:
                node.destroy_node()
            if context and context.ok():
                context.shutdown()
            if self.stop_requested.is_set():
                self.health.emit("DISCONNECTED", "ROS2 연결 해제")
