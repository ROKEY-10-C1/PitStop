"""셀 런타임 — 매 물리 스텝: 받은 ROS 메시지 처리 → AMR → 로봇 칸 → 바뀐 발행 노드 목록.

수신은 구독 노드의 execOut마다(Rx 노드) receive()로 쌓인다. 같은 문자열이 다시 와도 새 메시지로 처리한다.
상태 토픽은 바뀔 때만 한 번 발행한다(노드마다 대기열, 스텝당 1개).

로봇 칸: 설정의 real=True 칸은 실제 로봇 — mount_* 는 장착(mount.MountRobot), fasten_* 는 체결(fasten.FastenRobot).
나머지(real=False)는 가짜 로봇. 실제 로봇이 쓰는 물리 설비(plant.CellPlant: 장착 셀·차·체결 컨트롤러)는
첫 물리 스텝에 만들기를 예약하고(물리 스텝 밖에서 만든다), Stop하면 그 레이어와 session 변경을 지운다.
매 스텝 순서: 받은 메시지 → AMR → 설비(이동·로봇 제어·셀) → 로봇 칸 상태 → 발행.

외부 일시정지(/cell/hold, std_msgs/Bool): true면 하던 동작(로봇 한 단계·캐리지 이동)은 끝까지 하고 새 동작은 시작하지
않는다. 그동안 들어온 로봇 명령은 받아 두었다가(busy로 돌려보내지 않음) false가 오면 받은 순서대로 넘긴다. AMR은 안전
정지와 같은 감속으로 서고 다음 단계로 넘어가지 않는다. 상태는 /cell/hold_state(latched String):
run | holding(아직 끝내는 동작이 있음) | held(모두 섬, 안전하게 손댈 수 있음).
이 스텝의 USD 변경(관절·너트·drive 목표·보이기)은 모두 session 레이어에 쓴다.
"""
import json
import time
from collections import deque

import carb
import omni.timeline
import omni.usd
from pxr import Sdf, Usd

from common.amr_topics import split_amr_node
from .amr_sim.amr import Amr
from .feedback import Feedback
from .graph_io import GraphIO

COST_PERIOD = 10.                          # 런타임 파이썬 시간 로그 주기(물리 s)
PRIME_STEPS = 2                            # 발행 노드 준비 실행 횟수 (아래 _step 참고)


class Runtime:
    def __init__(self, graph, config):
        self.io = GraphIO(graph)
        self.config = config
        self.stage = omni.usd.get_context().get_stage()
        # 장면의 AMR 번호들(빌더가 config["amrs"]에 씀, 기본 AMR 1 한 대). self.amr = 첫 AMR(공정 끝·B 설비 기준)
        self.amrs = {k: Amr(self.stage, config["route"], self.io, k) for k in config.get("amrs", (1,))}
        self.cars = int(config.get("cars", 1))   # 한 Play에서 처리할 차 수(2 이상이면 차마다 설비 초기화)
        self.amr = self.amrs[min(self.amrs)]
        self.plant_cfg = config.get("plant")
        self.plant = None
        self.robots = {}                       # cmd 구독 노드 이름 → (RobotSlot, state 발행 노드 이름)
        self.real = []
        for name, spec in config["robots"].items():
            side = "L" if name.endswith("left") else "R"
            if name.startswith("rail"):
                from .rail.slot import RailSlot
                robot = RailSlot(name, side)
            elif name.startswith("mount"):
                from .mount.slot import MountRobot
                robot = MountRobot(name, side)
            else:
                from .fasten.slot import FastenRobot
                robot = FastenRobot(name, side)
            self.real.append(robot)
            self.robots[spec["cmd_node"]] = (robot, spec["state_node"])
        self.feedback = Feedback(graph, self.stage, config, self.robots)   # joint_states·feedback 발행
        self.inbox = []
        self.outq = {}
        self.cost = self.cost_sim = 0.
        self.parts = {}                        # 구성요소별 시간(step 로그용)
        self.cmd = {k: None for k in self.amrs}           # AMR별 마지막 /amr_<k>/cmd_vel
        self.lift_cmd = {k: None for k in self.amrs}      # 마지막 lift_cmd
        self.safety_field = {k: None for k in self.amrs}  # mission이 고른 안전 구역 세트(/amr_<k>/safety_field)
        self.hold = False                      # 외부 일시정지
        self.deferred = []                     # 일시정지 중에 받은 로봇 명령 (cmd 노드, 문자열)
        self.hold_state = None
        tl = omni.timeline.get_timeline_interface()
        tl.set_looping(False)
        self.stop_sub = tl.get_timeline_event_stream().create_subscription_to_pop_by_type(
            int(omni.timeline.TimelineEventType.STOP), lambda e: self.reset())
        self.reset()

    def close(self):
        self.stop_sub = None
        self.close_plant_sensors()

    def close_plant_sensors(self):
        if self.plant is None:
            return
        from .mount.sensors import close_windows

        for vision in getattr(self.plant, "vision", {}).values():
            vision.release()
        close_windows()

    def clear_plant(self):
        """설비 live 레이어를 session에서 떼고, session에 남은 설비 쪽 변경을 지운다."""
        from .fasten.slot import SESSION_ROOTS
        layer = self.stage.GetSessionLayer()
        if self.plant is not None and self.plant.layer is not None:
            if self.plant.prev_edit_target is not None:
                self.stage.SetEditTarget(self.plant.prev_edit_target)
            elif self.stage.GetEditTarget().GetLayer() == self.plant.layer:
                self.stage.SetEditTarget(Usd.EditTarget(self.stage.GetRootLayer()))
            ident = self.plant.layer.identifier
            paths = list(layer.subLayerPaths)
            if ident in paths:
                paths.remove(ident)
                layer.subLayerPaths = paths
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
        self.cmd = {k: None for k in self.amrs}
        self.lift_cmd = {k: None for k in self.amrs}
        self.safety_field = {k: None for k in self.amrs}
        self.hold = False
        self.deferred.clear()
        self.hold_state = None
        self.io.set("HoldPub", "inputs:data", "")
        self.b_user = None                     # B를 마지막으로 쓴(docked를 보고한) AGV 번호
        self.gate_state = None                 # 마지막으로 낸 /cell/gate_clear
        self.close_plant_sensors()
        if self.plant_cfg:
            self.clear_plant()                 # 설비·체결 관절·장전 너트·drive 목표·보이기를 원래대로
        self.plant = None                      # 다음 Play의 첫 물리 스텝에 새로 만든다
        self.cars_done = 0                     # 이번 Play에서 B 설비가 끝낸 차 수(차마다 설비 초기화, 2026-12-05)
        self._renew_sub = None                 # 설비 다시 만들기 예약(물리 스텝 밖)
        for amr in self.amrs.values():
            amr.plant = None
            amr.reset()
        for robot, state_node in self.robots.values():
            robot.reset()
            self.io.set(state_node, "inputs:data", "")
        for robot in self.real:
            robot.plant = None
        self.feedback.reset()

    def set_hold(self, on):
        if on != self.hold:
            carb.log_warn("[CellGraph] 외부 일시정지 %s" % ("시작(/cell/hold true)" if on else
                                                    "해제(/cell/hold false) — 받아 둔 명령 %d개" % len(self.deferred)))
        self.hold = on

    def active(self):
        """일시정지 중에도 아직 끝내고 있는 동작(AMR 감속, 로봇 한 단계, 캐리지 이동) 이름."""
        names = []
        for k, amr in self.amrs.items():
            if amr.safety.scale > 0. and amr.index < len(amr.plan) and not amr.physical:
                names.append("amr" if k == 1 else "amr_%d" % k)
        for robot, _ in self.robots.values():
            if robot.busy and not getattr(robot, "pending", None):
                names.append(robot.name)
        return names

    def publish_hold(self):
        if not self.hold:
            state, busy = "run", []
        else:
            busy = self.active()
            state = "holding" if busy else "held"
        if state != self.hold_state:
            self.hold_state = state
            carb.log_warn("[CellGraph] 일시정지 상태 %s%s" % (state, (" (끝내는 중: %s)" % ", ".join(busy)) if busy else ""))
            self.queue("HoldPub", json.dumps({"state": state, "active": busy, "deferred": len(self.deferred)}))

    def publish_gate(self):
        """/cell/gate_clear(Bool latched): 앞 차가 출차 지점을 지나고 B 설비가 다음 차를 받을 수 있다. 바뀔 때만."""
        from .interlock import gate_clear
        user = self.amrs.get(self.b_user)
        clear = gate_clear(user.pose[0] if user else None, next(iter(self.amrs.values())).route["exit_x"],
                           self.plant_ready)
        if clear == self.gate_state or not self.io.set("GateClearPub", "inputs:data", clear):
            return set()
        self.gate_state = clear
        carb.log_warn("[CellGraph] 게이트 %s" % ("통과 가능(/cell/gate_clear true)" if clear else "대기(false)"))
        return {"GateClearPub"}

    def all_charged(self):
        """공정 끝: AGV들이 보고한 charging 수가 처리할 차 수에 닿았다(차 여러 대, 2026-12-05)."""
        from common.cell.process import cars_finished
        return cars_finished(sum(a.charged for a in self.amrs.values()), self.cars)

    def plant_spent(self):
        """B 설비가 차 한 대를 끝냈다: 언도크(deactivate)했고 장착 로봇이 쉬며 두 레일 캐리지가 모두 멈췄다."""
        p = self.plant
        if p is None or getattr(p, "state", None) != "bound" or p.active or getattr(p, "phase", None) != "done":
            return False
        if not getattr(p, "frozen", False) or getattr(p, "renewing", False):
            return False                                   # 체결·재장전이 끝나 짐을 멈춘 뒤, 되돌리는 중이 아닐 때
        if p.busy_units():
            return False
        rails = list(getattr(p, "rail", {}).values()) + list(getattr(p, "frail", {}).values())
        return all(r.get("gen") is None for r in rails)

    @property
    def plant_ready(self):
        """B 설비가 다음 차를 받을 수 있다(새로 만든 설비가 묶였고 아직 차를 받지 않음)."""
        p = self.plant
        return p is not None and p.ready and not p.active and getattr(p, "phase", None) != "done"

    def _schedule_renew(self):
        """renew_plant를 물리 스텝 밖(다음 앱 업데이트)에서 한 번 부른다(물리 스텝 안의 EditContext와 섞이지 않게,
        2026-12-05 spike4)."""
        import omni.kit.app

        def once(_):
            self._renew_sub = None
            try:
                self.renew_plant()
            except Exception as error:
                import traceback
                traceback.print_exc()
                carb.log_error("[CellGraph] 다음 차 준비 실패: %s" % error)
        self._renew_sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(once)

    def renew_plant(self):
        """다음 차를 위해 B 설비를 되돌린다(2026-12-05 차 여러 대): 설비 레이어를 떼고 다시 만들면 PhysX가 장면 전체를
        다시 읽어 크래시했다(spike8). 그래서 B의 물리 몸체 한 벌을 그대로 두고 CellPlant.next_car가 처음 상태로 되돌린다
        (체결 로봇은 R에서 다음 차용 너트를 장전한 채다)."""
        self.cars_done += 1
        carb.log_warn("[CellGraph] 차 %d 끝: 다음 차를 위해 B 물리 몸체를 되돌린다" % self.cars_done)
        self.plant.next_car()
        for amr in self.amrs.values():
            amr._twin = None                   # B 물리 쌍둥이 외형을 다시 잰다
            amr.gate_passed = False
            amr.want_plant = False
        for robot, state_node in self.robots.values():   # 로봇 칸의 단계 기록(마지막 바퀴 등)도 처음부터
            robot.reset()
            self.io.set(state_node, "inputs:data", "")

    def ensure_plant(self):
        if self.plant is not None or not self.plant_cfg:
            return
        from .plant import CellPlant
        self.plant = CellPlant(self.stage, self.plant_cfg)
        self.plant.schedule_build()
        for amr in self.amrs.values():
            amr.plant = self.plant
        for robot in self.real:
            robot.bind(self.plant)
        carb.log_warn("[CellGraph] 물리 설비 만들기 예약 (실제 로봇 %d대)" % len(self.real))

    def receive(self, name, value):
        self.inbox.append((name, value))

    def queue(self, node, text):
        if text:
            self.outq.setdefault(node, deque()).append(text)

    def step(self, dt):
        """이번 스텝에 발행할 노드 이름 집합을 돌려준다."""
        tic = time.perf_counter()
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            fire = self._step(dt)
        self.cost += time.perf_counter() - tic
        self.cost_sim += max(dt, 0.)
        if self.cost_sim >= COST_PERIOD:
            carb.log_warn("[CellGraph] 런타임 파이썬 %.2f s / 물리 %.1f s (AMR %.2f, 설비 %.2f, 로봇 %.2f, 피드백 %.2f)"
                          % (self.cost, self.cost_sim, *(self.parts.get(k, 0.) for k in ("amr", "plant", "robots", "feedback"))))
            self.cost = self.cost_sim = 0.
            self.parts = {}
        return fire

    def _step(self, dt):
        if 0. < dt <= .1:
            if self.cars_done + 1 < self.cars and self._renew_sub is None and self.plant_spent():
                self._schedule_renew()                       # 마지막 차 뒤에는 만들지 않는다
            self.ensure_plant()
        messages, self.inbox = self.inbox, []
        states = {k: [] for k in self.amrs}
        lift_cmd = {k: None for k in self.amrs}
        for name, value in messages:
            base, k = split_amr_node(name)               # AMR 노드는 '<이름>' 또는 '<이름>_<k>'
            if base == "CmdVel" and k in self.amrs:
                self.cmd[k] = value
                self.amrs[k].drive.command(*value)
            elif base == "LiftCmd" and k in self.amrs:
                self.lift_cmd[k] = lift_cmd[k] = value
            elif base == "AmrState" and k in self.amrs:
                states[k].append(value)
                if value == "docked":
                    self.b_user = k
            elif base == "SafetyField" and k in self.amrs:
                self.safety_field[k] = value or None
            elif base == "Teleport" and k in self.amrs:
                try:
                    pose = json.loads(value)
                    self.amrs[k].teleport(pose["x"], pose["y"], pose["yaw"])
                except (ValueError, KeyError, TypeError) as error:
                    carb.log_warn("[CellGraph] AGV %d 순간이동 메시지 오류: %r (%s)" % (k, value, error))
            elif name == "Hold":
                self.set_hold(bool(value))
            elif name in self.robots:
                if self.hold:
                    self.deferred.append((name, value))
                    carb.log_warn("[CellGraph] 일시정지 중 받아 둠: %s %s" % (name, value))
                    continue
                robot, state_node = self.robots[name]
                self.queue(state_node, robot.request(value))
        if not self.hold and self.deferred:
            pending, self.deferred = self.deferred, []
            for name, value in pending:            # 받은 순서대로
                robot, state_node = self.robots[name]
                self.queue(state_node, robot.request(value))
        for amr in self.amrs.values():
            amr.hold = self.hold
        for robot, _ in self.robots.values():
            robot.held = self.hold

        # 발행 노드 준비(처음 두 스텝) 동안은 AMR을 진행하지 않는다(준비 전 발행 노드로 간 값은 사라진다, 2026-11-29)
        t0 = time.perf_counter()
        for k, amr in self.amrs.items():
            amr.step(0. if self.prime_left else dt, lift_cmd[k], states[k], self.safety_field[k])
        t1 = time.perf_counter()
        if 0. < dt <= .1:
            if self.plant is not None:
                self.plant.step(dt)
            t2 = time.perf_counter()
            for robot, state_node in self.robots.values():
                self.queue(state_node, robot.update(dt))
        else:
            t2 = time.perf_counter()
        t3 = time.perf_counter()
        joints = set() if self.prime_left else self.feedback.step(dt, self.plant, self.queue, tuple(self.amrs.values()))
        t4 = time.perf_counter()
        # 구성요소별 시간(로그 한 줄에 합산, COST_PERIOD마다): AMR(라이다 판정 포함)·설비·로봇 6대·피드백 발행
        for key, span in (("amr", t1 - t0), ("plant", t2 - t1), ("robots", t3 - t2), ("feedback", t4 - t3)):
            self.parts[key] = self.parts.get(key, 0.) + span

        fire = set(joints)
        if not self.prime_left:
            self.publish_hold()                    # 발행 노드 준비가 끝난 뒤(준비 실행 중 보낸 값은 사라진다)
            fire |= self.publish_gate()
        for amr in self.amrs.values():
            fire |= amr.dirty
            amr.dirty.clear()
        if self.prime_left and 0. < dt <= .1:
            # generic ROS2Publisher는 처음 두 번 실행될 때 발행하지 않는다(Isaac 5.1에서 execOut 횟수로 확인:
            # 1·2회차 발행 0, 3회차부터 발행). 바뀔 때만 실행하면 노드마다 첫 두 메시지가 사라지므로,
            # 시작할 때 모든 발행 노드를 빈 값으로 두 번 실행해 둔다(그동안은 아무것도 나가지 않는다).
            self.prime_left -= 1
            # joint_states는 generic 노드가 아니고 설비 전에는 대상 로봇이 없어 빼고 실행한다
            fire |= set(self.config["tx_nodes"]) - set(self.feedback.joint_nodes)
        for node, pending in self.outq.items():
            if pending and self.io.set(node, "inputs:data", pending.popleft()):
                fire.add(node)
        return fire
