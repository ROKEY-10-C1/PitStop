"""검증용 셀 시퀀서 (시스템 ROS 2 Jazzy) — 공정 순서를 ROS2 토픽만으로 OmniGraph 셀에 지시한다.

시뮬레이터 쪽 코드는 모른다. 토픽 계약만 쓴다(omnigraph/README.md). 1대 1사이클.

레일 셀(기본, --rail): 차는 B에 한 번 도킹. 좌우 각각(동시에), 캐리지 하나에 장착·체결 로봇이 실려 있다:
    P0 FL 타이어 집기 → 캐리지 P+ → FL 장착 → 캐리지 P0 → RL 장착 ‖ FL 체결 → FL 재장전 → 캐리지 P- → RL 체결
    → 캐리지 P0 (출차와 동시에)                                             → 좌우 모두 P0 복귀를 시작하면 B 허가
고정 셀(--fixed): AMR이 A→B→C로 옮긴다
    A  장착 좌·우: FL, FR 장착 단계                                       → A 허가
    B  체결 좌·우: FL, FR tighten  ‖  장착 좌·우: RL, RR 장착 단계          → B 허가
    C  FL, FR reload (이동 뒤 재장전, AGENTS.md) → RL, RR tighten          → C 허가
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
RAILS = [f"rail_{side}" for side in ("left", "right")]


def rail_stages(side):
    f, r = ("FL", "RL") if side == "left" else ("FR", "RR")
    m, n, c = f"mount_{side}", f"fasten_{side}", f"rail_{side}"
    # judge(놓고 접은 뒤 2 s 관찰)는 다음 캐리지 이동과 겹친다 (plant.can_move_rail이 judge 중 이동을 허용)
    return [
        {m: [f"{f}:prepare", f"{f}:wait_tire", f"{f}:pick"]},
        {c: ["P+:move"]},
        {m: [f"{f}:{s}" for s in ("transfer", "align", "insert", "release", "home")]},
        {m: [f"{f}:judge"], c: ["P0:move"]},
        {m: [f"{r}:{s}" for s in MOUNT_STEPS if s != "judge"], n: [f"{f}:tighten", f"{f}:reload"]},
        {m: [f"{r}:judge"], c: ["P-:move"]},
        {n: [f"{r}:tighten"]},
        {c: ["P0:move"]},
    ]


class Sequencer(Node):
    def __init__(self, timeout, rail=True, loop=False):
        super().__init__("cell_sequencer", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.timeout = timeout
        self.rail = rail
        self.loop = loop                       # GUI용: 끝나거나 실패해도 종료하지 않고 다음 Play를 기다림
        self.last_t = 0.
        self.pubs, self.queues, self.waiting = {}, {}, {}
        for name in ROBOTS + (RAILS if rail else []):
            kind, side = name.split("_")
            base = f"/rail/{side}" if kind == "rail" else f"/{kind}_robot/{side}"
            self.pubs[name] = self.create_publisher(String, base + "/cmd", 10)
            self.create_subscription(String, base + "/state",
                                     lambda msg, n=name: self.on_state(n, msg.data), 10)
            self.queues[name] = deque()
            self.waiting[name] = None          # (cmd, 보낸 시각)
        self.release_pub = self.create_publisher(String, "/wheel_cell/amr_release", LATCHED)
        self.create_subscription(String, "/amr/work_station", self.on_station, LATCHED)
        self.create_subscription(String, "/amr/state", self.on_amr, LATCHED)
        self.result = None
        self.log = []
        self.reset_cycle()
        self.create_timer(.05, self.tick)
        self.say("시작: /amr/work_station 대기")

    def reset_cycle(self):
        """한 사이클 처음 상태. 시뮬레이션이 Stop → Play로 다시 시작하면(/clock이 뒤로 감) 여기서부터 다시 한다."""
        self.station = None                    # 최신 work_station JSON
        self.phase = "wait_A"
        self.done = set()                      # 끝난 cmd 문자열
        self.sent = set()                      # 보낸 cmd 문자열
        for name in self.queues:
            self.queues[name].clear()
            self.waiting[name] = None
        self.stages = {side: rail_stages(side) for side in ("left", "right")} if self.rail else {}
        self.stage_i = {side: -1 for side in self.stages}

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

    def tick_rail(self):
        if self.phase == "wait_A" and self.at("B"):
            self.phase = "B"
        if self.phase == "out_rail":
            self.tick_out_rail()
            return
        if self.phase != "B":
            return
        for side, stages in self.stages.items():
            i = self.stage_i[side]
            if i >= len(stages):
                continue                       # 이 쪽은 끝남 — 다른 쪽을 기다린다
            names = list(stages[i]) if i >= 0 else []
            if i < len(stages) and all(self.idle(n) for n in names):
                if i + 1 < len(stages):
                    self.stage_i[side] = i + 1
                    for name, cmds in stages[i + 1].items():
                        self.push(name, cmds)
                    self.say("%s 단계 %d/%d" % (side, i + 2, len(stages)))
                else:
                    self.stage_i[side] = len(stages)
        # 마지막 단계(캐리지 P0 복귀)는 출차와 동시에: 그 단계에 들어가면 B 허가를 보낸다
        if all(i >= len(self.stages[s]) - 1 for s, i in self.stage_i.items()):
            self.release("B")
            self.phase = "out_rail"
        return

    def tick_out_rail(self):
        """B 허가 뒤에도 캐리지 P0 복귀 명령은 끝까지 보낸다."""
        for side, stages in self.stages.items():
            if self.stage_i[side] < len(stages) and all(self.idle(n) for n in stages[self.stage_i[side]]):
                self.stage_i[side] = len(stages)

    def tick(self):
        t = self.now()
        if t + 1. < self.last_t:
            self.say("시뮬레이션 재시작 감지 (%.1f → %.1f s): 사이클을 처음부터" % (self.last_t, t))
            self.reset_cycle()
        self.last_t = t
        if self.result is not None or self.phase == "halted":
            return
        self.pump()
        if self.rail:
            self.tick_rail()
            return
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
        elif p == "B" and {"FL:tighten", "FR:tighten"} <= self.done and self.idle(*ROBOTS):
            self.release("B")
            self.phase = "wait_C"
        elif p == "wait_C" and self.at("C"):
            self.push("fasten_left", ["FL:reload", "RL:tighten"])
            self.push("fasten_right", ["FR:reload", "RR:tighten"])
            self.phase = "C"
        elif p == "C" and {"RL:tighten", "RR:tighten"} <= self.done:
            self.release("C")
            self.phase = "out"

    def finish(self, code, why):
        if self.loop:
            if self.phase != "halted":
                self.phase = "halted"
                self.say("끝: %s (code %d) — 다음 Play를 기다림" % (why, code))
            return
        if self.result is None:
            self.result = code
            self.say("끝: %s (code %d)" % (why, code))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--timeout", type=float, default=120., help="명령 하나의 응답 제한(시뮬레이션 s)")
    ap.add_argument("--fixed", action="store_true", help="고정 셀(AMR A→B→C, 레일 없음)")
    ap.add_argument("--loop", action="store_true", help="GUI용: 끝나거나 실패해도 종료하지 않고 Stop → Play마다 다시 진행")
    args = ap.parse_args()
    rclpy.init()
    node = Sequencer(args.timeout, rail=not args.fixed, loop=args.loop)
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
