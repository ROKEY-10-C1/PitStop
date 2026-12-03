"""--demo: ROS 없이 서버 안에서 더미 데이터를 만들어 모든 실시간 칸을 채운다(화면 확인용).

- 셀 공정·AMR·주문·체결 측정: fake_cell.FakeCell의 계획을 그대로 쓰되 발행 대신 화면 상태에 바로 넣는다.
- 관절: 팔 4대 x 관절 6개를 작업 중일 때 움직이는 사인파로 만든다(관절 이름·단위는 가짜).
- 비전 서비스 응답: 체결·장착 작업 중 가끔 /cn7_vision/result 모양의 JSON을 넣는다.
DB 페이지는 더미가 아니라 CELL_DB_URL의 실제 기록을 읽는다(없으면 "DB를 읽지 못했습니다").
"""
import json
import math
import random
import threading
import time

import fake_cell
from fake_cell import FakeCell, plan

ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
VISION_FNS = [("fasten_frame", 180, 60), ("mount_tire_pose", 120, 40)]


class _Pub:
    def __init__(self, sink, topic):
        self.sink, self.topic = sink, topic

    def publish(self, msg):
        self.sink(self.topic, msg)


class _Log:
    def info(self, text):
        print("[demo]", text, flush=True)


class DemoCell(FakeCell):
    """FakeCell과 같은 시간표. Node를 만들지 않고 발행을 함수 호출로 바꾼다."""

    def __init__(self, sink, speed, stall, fail):           # noqa: D107  Node.__init__을 부르지 않는다
        from cn7_common.amr_topics import amr_topic
        from cn7_common.contract import robot_slots
        self.speed, self.loop, self.stall, self.fail = speed, True, stall, fail
        self.pub = {}
        for name, (cmd, state) in robot_slots().items():
            self.pub[(name, "cmd")] = _Pub(sink, "/" + cmd)
            self.pub[(name, "state")] = _Pub(sink, "/" + state)
            self.pub[(name, "feedback")] = _Pub(sink, "/" + state.rsplit("/", 1)[0] + "/feedback")
        self.amr_pub = {1: _Pub(sink, amr_topic(1, "feedback"))}
        self.safety = {1: _Pub(sink, amr_topic(1, "safety"))}
        self.order_pub = _Pub(sink, "/cell/order_state")
        self.hold_pub = _Pub(sink, "/cell/hold_state")
        self.clock_pub = _Pub(sink, "/clock")
        self.sim, self.base, self.cycle, self.history, self.fb_due = 0., 0., 13, [], 0.
        self.new_cycle()
        self.hold_pub.publish(_Msg(json.dumps({"state": "run", "active": [], "deferred": 0})))
        self.safety[1].publish(_Msg(json.dumps({"amr": "amr_1", "state": "clear", "field": "full", "hold": False,
                                                "nearest_m": None, "stopped_s": 0.0})))

    def get_logger(self):
        return _Log()

    def busy_slots(self):
        t = self.sim - self.base
        return {slot for slot, jobs in self.jobs.items() for a, b, _ in jobs if a <= t < b}


class _Msg:
    def __init__(self, data):
        self.data = data


def start_demo(model, live, lock, handle_text, joint_topics, vision_topic, speed=4.0, stall=False, fail=False):
    String = fake_cell.String

    def sink(topic, msg):
        if topic == "/clock":
            live.seen(topic)
            model.on_clock(msg.clock.sec + msg.clock.nanosec * 1e-9)
        else:
            handle_text(model, live, topic, msg.data if isinstance(msg, (String, _Msg)) else str(msg))

    with lock:
        cell = DemoCell(sink, speed, stall, fail)
    rng = random.Random(7)
    phase = {arm: [rng.uniform(0, 6.28) for _ in ARM_JOINTS] for arm in joint_topics}

    def joints(busy):
        for arm, topic in joint_topics.items():
            amp = 0.6 if arm in busy else 0.03
            t = cell.sim
            pos = [0.4 * math.sin(0.2 * t + p) * (1 if arm in busy else 0.1) + 0.3 * i / 6 for i, p in enumerate(phase[arm])]
            vel = [amp * math.cos(0.8 * t + p) for p in phase[arm]]
            eff = [(12 - 1.5 * i) * (0.4 + amp) * (1 + 0.3 * math.sin(1.3 * t + p)) for i, p in enumerate(phase[arm])]
            live.seen(topic)
            live.on_joint(arm, ARM_JOINTS, pos, vel, eff, t)

    def loop():
        last_tick, busy = 0., set()
        while True:
            time.sleep(0.02)                                   # 관절은 실제처럼 50 Hz, 셀 시계는 20 Hz
            with lock:
                if time.time() - last_tick >= 0.05:
                    last_tick = time.time()
                    cell.tick()
                    busy = cell.busy_slots()
                joints(busy)
                if True:
                    if any(s.startswith(("fasten", "mount")) for s in busy) and rng.random() < 0.08:
                        fn, mean, sd = rng.choice(VISION_FNS)
                        ok = rng.random() > 0.05
                        handle_text(model, live, vision_topic, json.dumps(
                            {"id": "demo", "fn": fn, "ok": ok, "compute_ms": max(20, rng.gauss(mean, sd)), "node": "demo",
                             **({} if ok else {"error": "no circle fit"})}))

    threading.Thread(target=loop, daemon=True).start()
    print("[demo] 더미 셀 시작 (%.0f배속%s)" % (speed, ", 정체" if stall else ", 실패" if fail else ""), flush=True)
    return cell


__all__ = ["start_demo", "plan"]
