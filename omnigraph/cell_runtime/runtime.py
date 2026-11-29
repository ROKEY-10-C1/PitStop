"""셀 런타임 — 매 물리 스텝: 받은 ROS 메시지 처리 → AMR → 로봇 칸 → 바뀐 발행 노드 목록.

수신은 구독 노드의 execOut마다(Rx 노드) receive()로 쌓인다. 같은 문자열이 다시 와도 새 메시지로 처리한다.
상태 토픽은 바뀔 때만 한 번 발행한다(노드마다 대기열, 스텝당 1개).

로봇 칸: 설정의 real=True 칸(fasten_left/right)은 실제 체결 로봇(fasten.FastenRobot), 나머지는 가짜 로봇.
체결 설비(fasten.FastenPlant)는 첫 물리 스텝에 만들고, Stop하면 session 변경을 지운 뒤 다음 Play에 새로 만든다.
장착 가짜 로봇이 RL/RR의 insert를 끝내면 그 측면 후륜을 설비에 가조립한다(모사).
이 스텝의 USD 변경(관절·너트·drive 목표·보이기)은 모두 session 레이어에 쓴다.
"""
import time
from collections import deque

import carb
import omni.timeline
import omni.usd
from pxr import Sdf, Usd

from .amr import Amr
from .graph_io import GraphIO
from .robots import FakeRobot

COST_PERIOD = 10.                          # 런타임 파이썬 시간 로그 주기(물리 s)
PRIME_STEPS = 2                            # 발행 노드 준비 실행 횟수 (아래 _step 참고)
REAR_MOUNT_STEP = "insert"                 # 이 단계 완료 시 후륜이 허브에 올라간 것으로 본다


class Runtime:
    def __init__(self, graph, config):
        self.io = GraphIO(graph)
        self.config = config
        self.stage = omni.usd.get_context().get_stage()
        self.amr = Amr(self.stage, config["route"], self.io)
        self.fasten_cfg = config.get("fasten")
        self.plant = None
        self.robots = {}                       # cmd 구독 노드 이름 → (RobotSlot, state 발행 노드 이름)
        self.real = []
        for name, spec in config["robots"].items():
            if spec.get("real") and self.fasten_cfg:
                from .fasten import FastenRobot
                robot = FastenRobot(name, "L" if name.endswith("left") else "R")
                self.real.append(robot)
            else:
                robot = FakeRobot(name, spec["durations"])
            self.robots[spec["cmd_node"]] = (robot, spec["state_node"])
        self.inbox = []
        self.outq = {}
        self.cost = self.cost_sim = 0.
        self.cmd = self.lift_cmd = None        # 받아 두기만 함(AMR은 정해진 경로를 따름)
        tl = omni.timeline.get_timeline_interface()
        tl.set_looping(False)
        self.stop_sub = tl.get_timeline_event_stream().create_subscription_to_pop_by_type(
            int(omni.timeline.TimelineEventType.STOP), lambda e: self.reset())
        self.reset()

    def close(self):
        self.stop_sub = None

    def clear_fasten_session(self):
        from .fasten import SESSION_ROOTS
        layer = self.stage.GetSessionLayer()
        edit, count = Sdf.BatchNamespaceEdit(), 0
        for path in SESSION_ROOTS:
            if layer.GetPrimAtPath(path):
                edit.Add(path, Sdf.Path.emptyPath)
                count += 1
        if count:
            layer.Apply(edit)

    def reset(self):
        self.prime_left = PRIME_STEPS
        self.inbox.clear()
        self.outq.clear()
        self.cmd = self.lift_cmd = None
        if self.fasten_cfg:
            self.clear_fasten_session()        # 체결 관절·장전 너트·drive 목표·보이기를 원래대로
        self.plant = None                      # PhysX가 원위치로 돌아간 뒤 첫 스텝에 새로 만든다
        self.amr.plant = None
        self.amr.reset()
        for robot, state_node in self.robots.values():
            robot.reset()
            self.io.set(state_node, "inputs:data", "")
        for robot in self.real:
            robot.plant = None

    def ensure_plant(self):
        if self.plant is not None or not self.fasten_cfg:
            return
        from .fasten import FastenPlant
        self.plant = FastenPlant(self.stage, self.fasten_cfg["live"])
        self.amr.plant = self.plant
        for robot in self.real:
            robot.bind(self.plant)
        carb.log_warn("[CellGraph] 체결 설비 준비 (실제 체결 로봇 %d대)" % len(self.real))

    def receive(self, name, value):
        self.inbox.append((name, value))

    def queue(self, node, text):
        if text:
            self.outq.setdefault(node, deque()).append(text)

    def rear_mount(self, text):
        """장착 가짜 로봇의 'RL:insert:done' → 설비에 후륜 가조립. 실패하면 답을 fail로 바꾼다."""
        parts = (text or "").split(":")
        if self.plant is None or len(parts) != 3 or parts[2] != "done":
            return text
        wheel, step = parts[0], parts[1]
        if step != REAR_MOUNT_STEP or wheel not in ("RL", "RR"):
            return text
        why = self.plant.mount_rear(wheel)
        return text if why is None else "%s:%s:fail:%s" % (wheel, step, why)

    def step(self, dt):
        """이번 스텝에 발행할 노드 이름 집합을 돌려준다."""
        tic = time.perf_counter()
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            fire = self._step(dt)
        self.cost += time.perf_counter() - tic
        self.cost_sim += max(dt, 0.)
        if self.cost_sim >= COST_PERIOD:
            carb.log_warn("[CellGraph] 런타임 파이썬 %.2f s / 물리 %.1f s" % (self.cost, self.cost_sim))
            self.cost = self.cost_sim = 0.
        return fire

    def _step(self, dt):
        if 0. < dt <= .1:
            self.ensure_plant()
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
                text = robot.update(dt)
                if isinstance(robot, FakeRobot):
                    text = self.rear_mount(text)
                self.queue(state_node, text)

        fire = set(self.amr.dirty)
        self.amr.dirty.clear()
        if self.prime_left and 0. < dt <= .1:
            # generic ROS2Publisher는 처음 두 번 실행될 때 발행하지 않는다(Isaac 5.1에서 execOut 횟수로 확인:
            # 1·2회차 발행 0, 3회차부터 발행). 바뀔 때만 실행하면 노드마다 첫 두 메시지가 사라지므로,
            # 시작할 때 모든 발행 노드를 빈 값으로 두 번 실행해 둔다(그동안은 아무것도 나가지 않는다).
            self.prime_left -= 1
            fire |= set(self.config["tx_nodes"])
        for node, pending in self.outq.items():
            if pending and self.io.set(node, "inputs:data", pending.popleft()):
                fire.add(node)
        return fire
