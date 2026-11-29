"""셀 런타임 — 매 물리 스텝: 받은 ROS 메시지 처리 → AMR → 로봇 칸 → 바뀐 발행 노드 목록.

수신은 구독 노드의 execOut마다(Rx 노드) receive()로 쌓인다. 같은 문자열이 다시 와도 새 메시지로 처리한다.
상태 토픽은 바뀔 때만 한 번 발행한다(노드마다 대기열, 스텝당 1개).
"""
from collections import deque

import omni.timeline
import omni.usd

from .amr import Amr
from .graph_io import GraphIO
from .robots import FakeRobot


class Runtime:
    def __init__(self, graph, config):
        self.io = GraphIO(graph)
        self.config = config
        self.amr = Amr(omni.usd.get_context().get_stage(), config["route"], self.io)
        self.robots = {}                       # cmd 구독 노드 이름 → (RobotSlot, state 발행 노드 이름)
        for name, spec in config["robots"].items():
            self.robots[spec["cmd_node"]] = (FakeRobot(name, spec["durations"]), spec["state_node"])
        self.inbox = []
        self.outq = {}
        self.cmd = self.lift_cmd = None        # 받아 두기만 함(AMR은 정해진 경로를 따름)
        tl = omni.timeline.get_timeline_interface()
        tl.set_looping(False)
        self.stop_sub = tl.get_timeline_event_stream().create_subscription_to_pop_by_type(
            int(omni.timeline.TimelineEventType.STOP), lambda e: self.reset())
        self.reset()

    def close(self):
        self.stop_sub = None

    def reset(self):
        self.inbox.clear()
        self.outq.clear()
        self.cmd = self.lift_cmd = None
        self.amr.reset()
        for robot, state_node in self.robots.values():
            robot.reset()
            self.io.set(state_node, "inputs:data", "")

    def receive(self, name, value):
        self.inbox.append((name, value))

    def queue(self, node, text):
        if text:
            self.outq.setdefault(node, deque()).append(text)

    def step(self, dt):
        """이번 스텝에 발행할 노드 이름 집합을 돌려준다."""
        messages, self.inbox = self.inbox, []
        work = release = None
        events = []
        for name, value in messages:
            if name == "WorkStation":
                work = value
            elif name == "Release":
                release = value
            elif name == "CellEvents":
                events.append(value)
            elif name == "CmdVel":
                self.cmd = value
            elif name == "LiftCmd":
                self.lift_cmd = value
            elif name in self.robots:
                robot, state_node = self.robots[name]
                self.queue(state_node, robot.request(value))

        self.amr.step(dt, work, release, events)
        if 0. < dt <= .1:
            for robot, state_node in self.robots.values():
                self.queue(state_node, robot.update(dt))

        fire = set(self.amr.dirty)
        self.amr.dirty.clear()
        for node, pending in self.outq.items():
            if pending and self.io.set(node, "inputs:data", pending.popleft()):
                fire.add(node)
        return fire
