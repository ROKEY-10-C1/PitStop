"""검증용 셀 시퀀서 (시스템 ROS 2 Jazzy) — 공정 순서를 ROS2 토픽만으로 OmniGraph 셀에 지시한다.

시뮬레이터 쪽 코드는 모른다. 토픽 계약만 쓴다(omnigraph/README.md). 1대 1사이클:
    A  장착 좌·우: FL, FR 장착 단계(가짜 로봇)                          → A 허가
    B  체결 좌·우: FL, FR tighten  ‖  장착 좌·우: RL, RR 장착 단계(후륜 가조립)
       전륜 체결 완료 → FL, FR reload (이동 중 재장전)                   → B 허가
    C  재장전 완료 → RL, RR tighten                                      → C 허가
    /amr/state placed → 끝 (종료 코드 0). 어느 단계든 fail이면 종료 코드 1.
허가(/wheel_cell/amr_release)는 /amr/work_station의 amr·order·cycle·station에 4개 플래그를 붙여 보낸다.
시뮬레이터도 내부 인터록(체결 완료·후륜 유지)을 따로 확인하므로, 허가가 일러도 조건이 될 때까지 기다린다.

    ./omnigraph/tools/cell_sequencer.sh [--timeout 120]
시간은 /clock(시뮬레이션 시간) 기준이다.
"""
import argparse
import json
import sys
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

MOUNT_STEPS = ("prepare", "wait_tire", "pick", "transfer", "align", "insert", "release", "home", "judge")
LATCHED = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
FLAGS = ("work_complete", "robots_clear", "load_retained", "route_clear")
ROBOTS = [f"{kind}_{side}" for kind in ("mount", "fasten") for side in ("left", "right")]


class Sequencer(Node):
    def __init__(self, timeout):
        super().__init__("cell_sequencer", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.timeout = timeout
        self.pubs, self.queues, self.waiting = {}, {}, {}
        for name in ROBOTS:
            kind, side = name.split("_")
            self.pubs[name] = self.create_publisher(String, f"/{kind}_robot/{side}/cmd", 10)
            self.create_subscription(String, f"/{kind}_robot/{side}/state",
                                     lambda msg, n=name: self.on_state(n, msg.data), 10)
            self.queues[name] = deque()
            self.waiting[name] = None          # (cmd, 보낸 시각)
        self.release_pub = self.create_publisher(String, "/wheel_cell/amr_release", LATCHED)
        self.create_subscription(String, "/amr/work_station", self.on_station, LATCHED)
        self.create_subscription(String, "/amr/state", self.on_amr, LATCHED)
        self.station = None                    # 최신 work_station JSON
        self.phase = "wait_A"
        self.done = set()                      # 끝난 cmd 문자열
        self.sent = set()                      # 보낸 cmd 문자열
        self.result = None
        self.log = []
        self.create_timer(.05, self.tick)
        self.say("시작: /amr/work_station 대기")

    # ---- 기록 ----
    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def say(self, text):
        line = "[%7.2f] %s" % (self.now(), text)
        self.log.append(line)
        print(line, flush=True)

    # ---- 수신 ----
    def on_station(self, msg):
        try:
            self.station = json.loads(msg.data)
        except ValueError:
            return
        self.say("work_station %s" % self.station.get("station"))

    def on_amr(self, msg):
        self.say("amr/state %s" % msg.data)
        if msg.data == "placed":
            self.finish(0, "placed")
        elif msg.data == "fault":
            self.finish(1, "amr fault")

    def on_state(self, name, text):
        waiting = self.waiting[name]
        parts = text.split(":")
        if waiting is None or ":".join(parts[:2]) != waiting[0]:
            self.say("무시 %s %s" % (name, text))
            return
        result = parts[2] if len(parts) > 2 else ""
        if result == "busy":
            self.say("busy %s %s → 다시 보냄" % (name, waiting[0]))
            self.waiting[name] = None
            self.queues[name].appendleft(waiting[0])
            return
        self.say("%s %s %s (%.1f s)" % (name, waiting[0], ":".join(parts[2:]), self.now() - waiting[1]))
        self.waiting[name] = None
        if result == "done":
            self.done.add(waiting[0])
        else:
            self.finish(1, "%s %s" % (name, text))

    # ---- 송신 ----
    def push(self, name, cmds):
        self.queues[name].extend(cmds)

    def pump(self):
        for name, queue in self.queues.items():
            if self.waiting[name] is None and queue:
                pub = self.pubs[name]
                if pub.get_subscription_count() == 0:
                    continue                   # 그래프 구독 노드와 아직 연결 전
                cmd = queue.popleft()
                pub.publish(String(data=cmd))
                self.waiting[name] = (cmd, self.now())
                self.sent.add(cmd)
                self.say("→ %s %s" % (name, cmd))
            elif self.waiting[name] is not None and self.now() - self.waiting[name][1] > self.timeout:
                self.finish(1, "timeout %s %s" % (name, self.waiting[name][0]))

    def idle(self, *names):
        return all(self.waiting[n] is None and not self.queues[n] for n in names)

    def release(self, station):
        data = {k: self.station.get(k) for k in ("amr", "order", "cycle")}
        data.update(station=station, **{flag: True for flag in FLAGS})
        self.release_pub.publish(String(data=json.dumps(data)))
        self.say("허가 %s" % station)

    # ---- 순서 ----
    def at(self, station):
        return self.station is not None and self.station.get("station") == station

    def tick(self):
        if self.result is not None:
            return
        self.pump()
        p = self.phase
        if p == "wait_A" and self.at("A"):
            self.push("mount_left", ["FL:" + s for s in MOUNT_STEPS])
            self.push("mount_right", ["FR:" + s for s in MOUNT_STEPS])
            self.phase = "A"
        elif p == "A" and self.idle("mount_left", "mount_right"):
            self.release("A")
            self.phase = "wait_B"
        elif p == "wait_B" and self.at("B"):
            self.push("fasten_left", ["FL:tighten"])
            self.push("fasten_right", ["FR:tighten"])
            self.push("mount_left", ["RL:" + s for s in MOUNT_STEPS])
            self.push("mount_right", ["RR:" + s for s in MOUNT_STEPS])
            self.phase = "B"
        elif p == "B" and {"FL:tighten", "FR:tighten"} <= self.done:
            self.push("fasten_left", ["FL:reload"])
            self.push("fasten_right", ["FR:reload"])
            self.phase = "B_reload"
        elif p == "B_reload" and self.idle("mount_left", "mount_right") and {"FL:reload", "FR:reload"} <= self.sent:
            self.release("B")                 # 재장전은 B→C 이동 중에 이어진다
            self.phase = "wait_C"
        elif p == "wait_C" and self.at("C") and {"FL:reload", "FR:reload"} <= self.done:
            self.push("fasten_left", ["RL:tighten"])
            self.push("fasten_right", ["RR:tighten"])
            self.phase = "C"
        elif p == "C" and {"RL:tighten", "RR:tighten"} <= self.done:
            self.release("C")
            self.phase = "out"

    def finish(self, code, why):
        if self.result is None:
            self.result = code
            self.say("끝: %s (code %d)" % (why, code))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--timeout", type=float, default=120., help="명령 하나의 응답 제한(시뮬레이션 s)")
    args = ap.parse_args()
    rclpy.init()
    node = Sequencer(args.timeout)
    try:
        while rclpy.ok() and node.result is None:
            rclpy.spin_once(node, timeout_sec=.1)
    except KeyboardInterrupt:
        node.result = 1
    code = node.result
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
