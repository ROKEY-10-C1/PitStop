"""가짜 셀 발행기: Isaac 없이 통합 셀 한 사이클을 실제 토픽 형식으로 발행한다(관제 화면 시험용).

    ros_set
    python3 -m services.control_tower.app.fake_cell [--speed 4] [--loop] [--stall] [--fail]

단계 시간은 실행 #44(12-02) 근처 값이다. 실제 셀과 같은 토픽을 쓰므로 Isaac 셀과 동시에 켜지 말 것.
  --stall  좌측 체결 캐리지 F→R 이동을 200 s 늦춘다(정체 알림 확인)
  --fail   우측 RR 체결을 fail:vision으로 끝낸다(작업 중단 알림 확인)
"""
import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..", "..", "..")))

import rclpy  # noqa: E402
from builtin_interfaces.msg import Time  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from common.amr_topics import amr_topic  # noqa: E402
from common.cell import process as P  # noqa: E402
from common.cell.layout import LAYOUT  # noqa: E402
from common.contract import robot_slots  # noqa: E402

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
MOUNT_DUR = {"prepare": 2, "wait_tire": 12, "pick": 6, "stage": 6, "transfer": 4, "align": 3, "insert": 5,
             "release": 2, "home": 2, "judge": 2}
REAR_WAIT_TIRE = 18
DOCK_T = 22.                       # AMR 입고 → B 도킹
TIGHTEN_S, RELOAD_S, FRAIL_S = 28, 12, 6
MX, FX = P.MOUNT_CARRIAGE_X, P.FASTEN_CARRIAGE_X
CHARGE_X, ENTRY_X = -6.0, -6.0


class Move:
    def __init__(self, t0, t1, a, b, pos_from, pos_to):
        self.t0, self.t1, self.a, self.b, self.p0, self.p1 = t0, t1, a, b, pos_from, pos_to

    def at(self, t):
        if t <= self.t0:
            return self.a, False, self.p0
        if t >= self.t1:
            return self.b, False, self.p1
        r = (t - self.t0) / (self.t1 - self.t0)
        return self.a + (self.b - self.a) * r, True, self.p0


def plan(stall=False, fail=False):
    """실제 시퀀서(isaac/tools/cell_sequencer.py rail_stages·fasten_chain) 순서를 시간으로 펼친다.

    칸마다 명령은 하나씩: cmd → (설비가 job으로 맡음) → state done. 장착 캐리지는 rail 칸 명령(P+/P0:move),
    체결 캐리지는 체결 명령이 기다리는 동안 설비가 스스로 옮긴다(plant.fasten_prepare: F 전륜, R 후륜·재장전).
    반환: 사건 (t, 칸, cmd|state, 문자열), 칸별 job 구간 [(t0, t1, "wheel:step")], 캐리지 움직임, 체결 구간, 출차 시각, 끝.
    """
    ev, jobs, moves, tighten, done_at = [], {}, {}, {}, {}

    def job(slot, label, t0, t1, result="done"):
        ev.append((t0, slot, "cmd", label))
        ev.append((t1, slot, "state", "%s:%s" % (label, result)))
        jobs.setdefault(slot, []).append((t0, t1, label))
        return t1

    for side, f, r, lag, rail_s in (("left", "FL", "RL", 0., 34.), ("right", "FR", "RR", .5, 28.)):
        m, n, c = "mount_" + side, "fasten_" + side, "rail_" + side
        job(c, "P+:move", lag, lag + .2)                         # 시작 위치(이미 P+)
        t = lag
        for st in ("prepare", "wait_tire", "pick", "stage"):     # 차가 들어오는 동안
            t = job(m, "%s:%s" % (f, st), t, t + MOUNT_DUR[st])
        t = max(t, DOCK_T + lag)                                  # B 도킹 뒤
        for st in ("transfer", "align", "insert", "release"):
            t = job(m, "%s:%s" % (f, st), t, t + MOUNT_DUR[st])
        front_released = t
        for st in ("home", "judge"):
            t = job(m, "%s:%s" % (f, st), t, t + MOUNT_DUR[st])
        for st in ("prepare", "wait_tire", "pick"):              # 같은 자리(P+)에서 후륜 타이어 집기
            t = job(m, "%s:%s" % (r, st), t, t + (REAR_WAIT_TIRE if st == "wait_tire" else MOUNT_DUR[st]))
        p0 = job(c, "P0:move", t, t + rail_s)                     # 타이어를 든 채 P0로 ‖ 세워 대기
        moves[c] = [Move(t, p0, MX["P+"], MX["P0"], "P+", "P0")]
        t = max(job(m, "%s:stage" % r, t, t + MOUNT_DUR["stage"]), p0)
        for st in ("transfer", "align", "insert", "release"):
            t = job(m, "%s:%s" % (r, st), t, t + MOUNT_DUR[st])
        rear_released = t
        for st in ("home", "judge"):
            t = job(m, "%s:%s" % (r, st), t, t + MOUNT_DUR[st])
        # 체결: B 도킹 때 fasten_chain [f:tighten, f:reload, r:tighten]을 하나씩 보낸다
        t0 = DOCK_T + lag
        a = max(t0, front_released)
        tighten[(side, f)] = (a, a + TIGHTEN_S)
        t = job(n, "%s:tighten" % f, t0, a + TIGHTEN_S)
        mv0 = max(t, p0)                                          # 장착 캐리지가 P0로 비켜야 R로 간다(간격 인터록)
        mv1 = mv0 + FRAIL_S + (200 if stall and side == "left" else 0)
        moves["frail_" + side] = [Move(mv0, mv1, FX["F"], FX["R"], "F", "R")]
        t = job(n, "%s:reload" % f, t, mv1 + RELOAD_S)
        a = max(t, rear_released)
        if fail and side == "right":
            job(n, "%s:tighten" % r, t, a + 10, "fail:vision")
            tighten[(side, r)] = (a, a + 10)
            done_at[side] = None
        else:
            tighten[(side, r)] = (a, a + TIGHTEN_S)
            done_at[side] = job(n, "%s:tighten" % r, t, a + TIGHTEN_S)
    if None in done_at.values():
        return sorted(ev, key=lambda e: e[0]), jobs, moves, tighten, None, max(e[0] for e in ev) + 30
    rel = max(done_at.values()) + 2                               # 완료 확인 → 출차, 캐리지 시작 위치로
    for side in ("left", "right"):
        moves["frail_" + side].append(Move(rel, rel + FRAIL_S, FX["R"], FX["F"], "R", "F"))
        p = job("rail_" + side, "P+:move", rel + FRAIL_S, rel + FRAIL_S + 30)
        moves["rail_" + side].append(Move(rel + FRAIL_S, p, MX["P0"], MX["P+"], "P0", "P+"))
    return sorted(ev, key=lambda e: e[0]), jobs, moves, tighten, rel, rel + 60


def _measure(order, wheel):
    """바퀴마다 고정된 가짜 측정값(같은 주문·바퀴는 같은 값). 가끔 허용치를 넘는 값을 섞는다."""
    import random
    r = random.Random("%s/%s" % (order, wheel))
    big = r.random() < 0.12
    return {"seat_error_mm": round(r.uniform(0.05, 0.45) + (0.5 if big else 0), 3), "nut_drift_mm": round(r.uniform(0, 0.3), 3),
            "position_error_mm": round(r.uniform(0.1, 0.6), 3), "axis_error_deg": round(r.uniform(0.05, 0.4), 3),
            "pattern_error_deg": round(r.uniform(0.02, 0.3), 3), "wheel_gap_mm": round(r.uniform(0.5, 4.0), 3),
            "wheel_tilt_deg": round(r.uniform(0.1, 1.5), 3), "min_stud_protrusion_mm": round(r.uniform(3.5, 8.0), 3)}


class FakeCell(Node):
    def __init__(self, speed, loop, stall, fail):
        super().__init__("cn7_fake_cell")
        self.speed, self.loop, self.stall, self.fail = speed, loop, stall, fail
        self.pub = {}
        for name, (cmd, state) in robot_slots().items():
            self.pub[(name, "cmd")] = self.create_publisher(String, "/" + cmd, 10)
            self.pub[(name, "state")] = self.create_publisher(String, "/" + state, 10)
            self.pub[(name, "feedback")] = self.create_publisher(String, "/" + state.rsplit("/", 1)[0] + "/feedback", 10)
        # 지금 셀 그래프는 AMR 1대(build_cell_graph AMR_K = 1)만 /amr_1/로 발행한다
        self.amr_pub = {1: self.create_publisher(String, amr_topic(1, "feedback"), 10)}
        self.safety = {1: self.create_publisher(String, amr_topic(1, "safety"), LATCHED)}
        self.order_pub = self.create_publisher(String, "/cell/order_state", LATCHED)
        self.hold_pub = self.create_publisher(String, "/cell/hold_state", LATCHED)
        self.clock_pub = self.create_publisher(Clock, "/clock", 10)
        self.sim, self.base, self.cycle, self.history = 0., 0., 13, []
        self.new_cycle()
        self.hold_pub.publish(String(data=json.dumps({"state": "run", "active": [], "deferred": 0})))
        self.safety[1].publish(String(data=json.dumps({"amr": "amr_1", "state": "clear", "field": "full", "hold": False,
                                                       "nearest_m": None, "stopped_s": 0.0})))
        self.create_timer(0.05, self.tick)
        self.fb_due = 0.

    def new_cycle(self):
        self.events, self.jobs, self.moves, self.tighten, self.release, self.end = plan(self.stall, self.fail)
        self.i, self.base = 0, self.sim
        self.order = "ORD-%03d" % self.cycle
        self.publish_order("bring")
        self.get_logger().info("사이클 %s 시작 (끝 %.0f s, 속도 %.1f배)" % (self.order, self.end, self.speed))

    def publish_order(self, stage, done=None):
        if done:
            self.history.append({"order_id": self.order, "code": done, "message": ""})
        active = None if done else {"order_id": self.order, "stage": stage}
        self.order_pub.publish(String(data=json.dumps({"blocked": None, "active": active, "queued": [],
                                                       "history": self.history[-10:]}, ensure_ascii=False)))

    def tick(self):
        self.sim += 0.05 * self.speed
        t = self.sim - self.base
        c = Clock(clock=Time(sec=int(self.sim), nanosec=int((self.sim % 1) * 1e9)))
        self.clock_pub.publish(c)
        while self.i < len(self.events) and self.events[self.i][0] <= t:
            _, slot, kind, text = self.events[self.i]
            self.pub[(slot, kind)].publish(String(data=text))
            self.i += 1
        if self.release is not None and t >= self.release and not getattr(self, "_released", False):
            self._released = True
            self.publish_order("discharge")
        if self.sim >= self.fb_due:
            self.fb_due = self.sim + 0.1
            self.feedback(t)
        if t >= self.end:
            self.publish_order(None, done="done" if self.release is not None else "aborted")
            self._released = False
            if not self.loop:
                self.get_logger().info("사이클 끝. --loop이면 반복한다")
                raise SystemExit
            self.cycle += 1
            self.new_cycle()

    def feedback(self, t):
        for side in ("left", "right"):
            x, moving, pos = self._carriage("rail_" + side, t)
            target = "P0" if moving and pos == "P+" else "P+" if moving else None
            self._fb("rail_" + side, {"rail": {"pos": pos, "x": round(x, 4), "target": target, "moving": moving}})
            self._fb("mount_" + side, {"rail_x": round(x, 4)})
            fx, fmoving, fpos = self._carriage("frail_" + side, t)
            ctrl = {"state": "IDLE", "operation": None, "corner": None, "message": ""}
            for (s, wheel), (a, b) in self.tighten.items():
                if s == side and a <= t <= b + 2.0:      # 끝난 뒤 DONE을 잠시 유지(실제 컨트롤러도 다음 명령까지 DONE)
                    ctrl = {"state": "RUN" if t < b else "DONE", "operation": "fasten", "corner": wheel, "message": "",
                            "attached_nuts": min(5, int(5 * (t - a) / max(b - a, 1e-6)))}
                    if t >= b:                  # 체결이 끝날 때 컨트롤러가 내는 측정값(FastenController.result) 모양
                        ctrl.update(_measure(self.order, wheel))
            self._fb("fasten_" + side, {"ctrl": ctrl, "rail": {"pos": fpos, "x": round(fx, 4), "moving": fmoving}})
        self.amr(t)

    def _carriage(self, name, t):
        cur = self.moves[name][0].at(t)
        for m in self.moves[name]:
            if t >= m.t0:
                cur = m.at(t)
        return cur

    def _fb(self, slot, d):
        t = self.sim - self.base
        job = next((lab for a, b, lab in self.jobs.get(slot, []) if a <= t < b), None)
        job = ":".join(job.split(":")[:2]) if job else None
        self.pub[(slot, "feedback")].publish(String(data=json.dumps(
            dict(d, t=round(self.sim, 3), slot=slot, job=job, busy=job is not None, held=False))))

    def amr(self, t):
        dock, exit_x, ret = LAYOUT.dock_x, LAYOUT.exit_x, LAYOUT.return_x
        rel = self.release if self.release is not None else 1e9
        segs = [(0, DOCK_T, ENTRY_X, dock, True, "입고"), (DOCK_T, rel, dock, dock, True, "B 도킹"),
                (rel, rel + 10, dock, exit_x, True, "출차"), (rel + 10, rel + 25, exit_x, ret, True, "출고 통로"),
                (rel + 25, rel + 30, ret, ret, False, "출고 받침대에 내림"), (rel + 30, rel + 55, ret, CHARGE_X, False, "충전 복귀")]
        x, carrying, step, speed, done = CHARGE_X, False, "충전", 0., True
        for a, b, xa, xb, car, name in segs:
            if a <= t < b:
                r = (t - a) / (b - a)
                x, carrying, step, done = xa + (xb - xa) * r, car, name, False
                speed = abs(xb - xa) / (b - a)
                break
        row = {"amr": "amr_1", "order": self.order, "step": step, "x": round(x, 3), "y": 0., "yaw": 0.,
               "speed": round(speed, 3), "in_cell": not done, "carrying": carrying, "done": done, "safety": "clear"}
        self.amr_pub[1].publish(String(data=json.dumps({"t": round(self.sim, 3), "amrs": [row]}, ensure_ascii=False)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--speed", type=float, default=1.0, help="sim 시간 배속")
    ap.add_argument("--loop", action="store_true")
    ap.add_argument("--stall", action="store_true")
    ap.add_argument("--fail", action="store_true")
    a = ap.parse_args()
    os.environ.setdefault("ROS_DOMAIN_ID", os.environ.get("CN7_ROS_DOMAIN", "103"))   # 기본 운영 도메인 103
    rclpy.init()
    node = FakeCell(a.speed, a.loop, a.stall, a.fail)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
