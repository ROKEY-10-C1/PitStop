"""검증용 셀 시퀀서 (시스템 ROS 2 Jazzy) — 공정 순서를 ROS2 토픽만으로 OmniGraph 셀에 지시한다.

시뮬레이터 쪽 코드는 모른다. 토픽 계약만 쓴다(isaac/README.md). 1대 1사이클.

레일 셀: 차는 B에 한 번 도킹. 좌우 레일마다 캐리지가 둘이다: 장착 캐리지(P+ 2.39 / P0 -0.33)와 체결 캐리지(F 4.99 /
R 2.27, 장착이 항상 -x 쪽, 간격 2.5 m 이상). 평벨트 정지점은 P+ 장착 로봇 앞이라 두 타이어를 모두 P+에서 집는다:
    장착: (차가 들어오는 동안) P+ FL 집기 → 허브 바깥 450 mm 대기 → (B 도킹) FL 밀어 넣기 → 놓기 → P+ RL 타이어 집기
          → 캐리지 P0(든 채, 가는 동안 팔은 타이어를 세움) → RL 장착 → 캐리지 P+(체결 캐리지가 비키면)
    체결: (B 도킹 때 명령 3개를 한꺼번에) F에서 FL 체결(FL을 놓자마자) → R로 이동·재장전 → RL 체결(RL을 놓자마자) → F
    후륜 장착 단계에 들어가면 B 허가(출발은 설비 인터록: 4바퀴 체결·팔이 차 옆을 벗어남). 끝: /amr_<k>/state charging.
허가(/wheel_cell/amr_release)는 /amr_<k>/work_station의 amr·order·cycle·station에 4개 플래그를 붙여 보낸다.
시뮬레이터도 내부 인터록(체결 완료·후륜 유지)을 따로 확인하므로, 허가가 일러도 조건이 될 때까지 기다린다.

    isaac/tools/cell_sequencer.sh [--timeout 120]
시간은 /clock(시뮬레이션 시간) 기준이다.
외부 일시정지(/cell/hold true)면 셀이 /cell/hold_state를 holding·held로 알린다. 그동안은 명령 응답 제한 시간을 세지
않는다(일시정지가 길어도 timeout으로 끝나지 않음). 시퀀서는 명령을 그대로 보내고, 셀이 받아 두었다가 풀리면 시작한다.
"""
import argparse
import json
import os
import sys
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))  # 저장소 루트
from common.contract import MOUNT_STEPS, ROBOT_KINDS, SIDE_NAMES  # noqa: E402
from common.amr_topics import AMR_COUNT, amr_topic  # noqa: E402  AMR별 /amr_<k>/ (2026-12-02)
from common.cell.process import sequencer_event  # noqa: E402  차 여러 대(2026-12-05)

LATCHED = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
FLAGS = ("work_complete", "robots_clear", "load_retained", "route_clear")
ROBOTS = [f"{kind}_{side}" for kind in ROBOT_KINDS for side in SIDE_NAMES]
RAILS = [f"rail_{side}" for side in SIDE_NAMES]


PRE_B = 2                                  # rail_stages 앞에서 B 도킹 없이 하는 단계 수
RELEASE_FROM_END = 2                       # 끝에서 이만큼 앞 단계(후륜 체결)에 들어가면 B 허가를 보낸다


def rail_stages(side):
    f, r = ("FL", "RL") if side == "left" else ("FR", "RR")
    m, n, c = f"mount_{side}", f"fasten_{side}", f"rail_{side}"
    # judge(놓고 접은 뒤 2 s 관찰)는 다음 캐리지 이동과 겹친다 (plant.can_move_rail이 judge 중 이동을 허용)
    # 앞의 두 단계는 차가 들어오는 동안(B 도킹 전) 한다: 전륜 타이어를 집어 허브 축 450 mm 바깥에 세워 둔다(stage).
    # PRE_B개 단계 뒤부터는 B 도킹을 기다린다.
    # 장착 로봇 캐리지 단계만. 체결 로봇은 자기 캐리지(같은 레일)를 따로 움직이므로 fasten_chain으로 따로 보낸다.
    return [
        {c: ["P+:move"]},                                           # 시작 위치(캐리지는 처음부터 P+)
        {m: [f"{f}:{s}" for s in ("prepare", "wait_tire", "pick", "stage")]},
        # 도킹 뒤 바로 밀어 넣고, 놓은 뒤 홈·판정과 같은 자리(P+)에서 후륜 타이어 집기
        {m: [f"{f}:{s}" for s in ("transfer", "align", "insert", "release", "home", "judge")]
         + [f"{r}:{s}" for s in ("prepare", "wait_tire", "pick")]},
        # 타이어를 든 채 뒤로(체결을 기다리지 않음): 캐리지가 가는 동안 팔은 타이어를 세워 허브 바깥 450 mm에 대기
        {m: [f"{r}:stage"], c: ["P0:move"]},
        {m: [f"{r}:{s}" for s in ("transfer", "align", "insert", "release", "home", "judge")]},   # 들어가면 B 허가
        {c: ["P+:move"]},                                           # 체결 캐리지가 비키면 시작 위치로
    ]


def fasten_chain(side):
    """체결 로봇 명령: B 도킹 때 한꺼번에 보낸다. 설비가 바퀴 놓기·체결 캐리지 위치(F 전륜, R 후륜·재장전)를
    맞춰 가며 하나씩 시작한다(장착 로봇이 그 바퀴를 놓고 팔이 비키는 즉시)."""
    f, r = ("FL", "RL") if side == "left" else ("FR", "RR")
    # 마지막 재장전: 다음 차 전륜용(차가 B에 있는 동안 R에서, interlock.can_leave가 기다린다, 2026-12-05)
    return {f"fasten_{side}": [f"{f}:tighten", f"{f}:reload", f"{r}:tighten", f"{r}:reload"]}


class Sequencer(Node):
    def __init__(self, timeout, loop=False, cars=1):
        super().__init__("cell_sequencer", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.timeout = timeout
        self.cars, self.charged = cars, 0      # 처리할 차 수, 끝난 차 수(charging 보고 수)
        self.gate = None                       # 마지막 /cell/gate_clear(다시 열리면 다음 차 사이클)
        self.loop = loop                       # GUI용: 끝나거나 실패해도 종료하지 않고 다음 Play를 기다림
        self.last_t = 0.
        self.pubs, self.queues, self.waiting = {}, {}, {}
        self.hold_until, self.held = {}, set()        # name -> 다시 보낼 수 있는 시각, 기다림을 알린 명령
        for name in ROBOTS + RAILS:
            kind, side = name.split("_")
            base = f"/rail/{side}" if kind == "rail" else f"/{kind}_robot/{side}"
            self.pubs[name] = self.create_publisher(String, base + "/cmd", 10)
            self.create_subscription(String, base + "/state",
                                     lambda msg, n=name: self.on_state(n, msg.data), 10)
            self.queues[name] = deque()
            self.waiting[name] = None          # (cmd, 보낸 시각)
        self.release_pub = self.create_publisher(String, "/wheel_cell/amr_release", LATCHED)
        self.amr_subs = []
        self.hold_state = "run"
        self.subscribe_amr()
        self.result = None
        self.log = []
        self.reset_cycle()
        self.create_timer(.05, self.tick)
        self.say("시작: /amr_<k>/work_station 대기 (k=1~%d)" % AMR_COUNT)

    def subscribe_amr(self):
        """AMR 상태(latched) 구독. 시뮬레이션을 다시 시작하면 새로 구독해 마지막 메시지를 다시 받는다: 새 Isaac이 처음에
        보낸 'B 도킹'을 재시작 감지보다 먼저 받고 reset_cycle이 지워서, 도킹을 영영 기다렸다(2026-11-30)."""
        for sub in self.amr_subs:
            self.destroy_subscription(sub)
        # 허가는 work_station JSON의 amr(=AMR 번호)로 보낸다 → 어느 AMR이 B에 와도 같은 처리
        self.amr_subs = [sub for k in range(1, AMR_COUNT + 1) for sub in (
            self.create_subscription(String, amr_topic(k, "work_station"), self.on_station, LATCHED),
            self.create_subscription(String, amr_topic(k, "state"), lambda m, k=k: self.on_amr(m, k), LATCHED))]
        self.amr_subs.append(self.create_subscription(String, "/cell/hold_state", self.on_hold, LATCHED))
        self.amr_subs.append(self.create_subscription(Bool, "/cell/gate_clear", self.on_gate, LATCHED))

    def reset_cycle(self):
        """한 사이클 처음 상태. 시뮬레이션이 Stop → Play로 다시 시작하면(/clock이 뒤로 감) 여기서부터 다시 한다."""
        self.station = None                    # 최신 work_station JSON
        self.phase = "wait_B"
        self.done = set()                      # 끝난 cmd 문자열
        self.sent = set()                      # 보낸 cmd 문자열
        for name in self.queues:
            self.queues[name].clear()
            self.waiting[name] = None
        self.stages = {side: rail_stages(side) for side in ("left", "right")}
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

    def on_amr(self, msg, k=1):
        self.say("amr_%d/state %s" % (k, msg.data))
        self.charged += msg.data == "charging"   # 차 한 대 끝: 차를 출고 칸에 두고 AGV가 충전 칸에 주차
        if sequencer_event(msg.data, self.charged, self.cars, self.phase != "wait_B") == "finish":
            self.finish(0, "charging")
        elif msg.data == "fault":
            self.finish(1, "amr fault")

    def on_gate(self, msg):
        """/cell/gate_clear: false → true면 앞 차가 출차 지점을 지나고 B 설비를 되돌렸다 → 다음 차 사이클(2026-12-05)."""
        opened = bool(msg.data) and self.gate is False
        self.gate = bool(msg.data)
        if opened and sequencer_event("gate_open", self.charged, self.cars, self.phase != "wait_B") == "reset":
            self.say("게이트 다시 열림(앞 차 출차·설비 되돌림): 다음 차 사이클")
            self.reset_cycle()

    def on_hold(self, msg):
        try:
            state = json.loads(msg.data).get("state", "run")
        except (ValueError, AttributeError):
            return
        if state != self.hold_state:
            self.hold_state = state
            self.say("cell/hold_state %s" % msg.data)

    def on_state(self, name, text):
        waiting = self.waiting[name]
        parts = text.split(":")
        if waiting is None or ":".join(parts[:2]) != waiting[0]:
            self.say("무시 %s %s" % (name, text))
            return
        result = parts[2] if len(parts) > 2 else ""
        if result == "busy" or ":".join(parts[2:]) == "fail:not_ready":
            # 설비가 아직 안 만들어졌으면(Play 직후) 다시 보낸다
            self.say("%s %s %s → 다시 보냄" % (":".join(parts[2:]), name, waiting[0]))
            self.waiting[name] = None
            self.queues[name].appendleft(waiting[0])
            return
        if ":".join(parts[2:]) == "fail:not_at_pick" and parts[1] in ("prepare", "wait_tire", "pick"):
            # 배출구 판별을 통과(불량은 교체 통과)하기 전에는 장착 로봇이 집지 않는다: 1 s 뒤 다시 보낸다
            if waiting[0] not in self.held:
                self.held.add(waiting[0])
                self.say("%s 타이어 판별 통과 대기 → 1 s마다 다시 보냄" % waiting[0])
            self.waiting[name] = None
            self.queues[name].appendleft(waiting[0])
            self.hold_until[name] = self.now() + 1.0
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
                if self.now() < self.hold_until.get(name, 0.0):
                    continue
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
        if self.phase == "wait_B" and self.at("B"):
            self.phase = "B"
            for side in self.stages:
                for name, cmds in fasten_chain(side).items():
                    self.push(name, cmds)
        for side, stages in self.stages.items():
            i = self.stage_i[side]
            if i >= len(stages):
                continue                       # 이 쪽은 끝남 — 다른 쪽을 기다린다
            if self.phase == "wait_B" and i + 1 >= PRE_B:
                continue                       # 도킹 전에는 앞의 PRE_B개 단계만
            names = list(stages[i]) if i >= 0 else []
            if i < len(stages) and all(self.idle(n) for n in names):
                if i + 1 < len(stages):
                    self.stage_i[side] = i + 1
                    for name, cmds in stages[i + 1].items():
                        self.push(name, cmds)
                    self.say("%s 단계 %d/%d" % (side, i + 2, len(stages)))
                else:
                    self.stage_i[side] = len(stages)
        # 후륜 체결 단계에 들어가면 B 허가: 설비가 체결 로봇이 물러나 차 통과 영역 밖이 되는 순간 출발시킨다.
        # 허가 뒤에도 남은 단계(캐리지 P+ 복귀)는 끝까지 보낸다.
        if self.phase == "B" and all(i >= len(self.stages[s]) - RELEASE_FROM_END for s, i in self.stage_i.items()):
            self.release("B")
            self.phase = "out_rail"
        return

    def tick(self):
        t = self.now()
        if t + 1. < self.last_t:
            self.say("시뮬레이션 재시작 감지 (%.1f → %.1f s): 사이클을 처음부터" % (self.last_t, t))
            self.charged = 0
            self.gate = None
            self.reset_cycle()
            self.subscribe_amr()
        elif self.hold_state != "run" and t > self.last_t:
            for name, waiting in self.waiting.items():   # 일시정지 동안은 응답 제한 시간을 세지 않는다
                if waiting is not None:
                    self.waiting[name] = (waiting[0], waiting[1] + t - self.last_t)
        self.last_t = t
        if self.result is not None or self.phase == "halted":
            return
        self.pump()
        self.tick_rail()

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
    ap.add_argument("--cars", type=int, default=1, help="처리할 차 수: 이만큼 charging을 받으면 끝(2026-12-05)")
    ap.add_argument("--loop", action="store_true", help="GUI용: 끝나거나 실패해도 종료하지 않고 Stop → Play마다 다시 진행")
    args = ap.parse_args()
    os.environ.setdefault("ROS_DOMAIN_ID", os.environ.get("CN7_ROS_DOMAIN", "103"))   # 기본 운영 도메인 103
    rclpy.init()
    node = Sequencer(args.timeout, loop=args.loop, cars=args.cars)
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
