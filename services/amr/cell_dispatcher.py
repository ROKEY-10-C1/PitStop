"""셀 주문 접수기 — /cell/order(CellOrder) 액션 서버 (2026-12-03 동시 진행).

주문 한 건 = 입고 칸 차 한 대 = AMR 한 대(시작 순서대로 1, 2, 3). 받은 순서대로 시작하고,
앞 주문의 AMR이 B에서 나가(/amr_k/state = undocked) B가 비면 다음 주문이 시작된다.
각 주문은 bring(입고 칸 → B 도킹) → discharge(B 대기 → 충전 칸) 두 작업을 그 AMR의
/amr_k/amr_task 액션으로 보낸다. 규칙은 order_book.py(ROS 없이 시험 가능).
"""
import json
import os
import sys
import threading
import time

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from cn7_fleet_msgs.action import AmrTask, CellOrder

try:
    from order_book import OrderBook
except ImportError:  # pragma: no cover
    from services.amr.order_book import OrderBook

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from common.amr_topics import AMR_COUNT, amr_topic  # noqa: E402

LATCHED = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, depth=1)
POLL_S = .1


class Dispatcher(Node):
    def __init__(self):
        super().__init__("cell_dispatcher")
        self.group = ReentrantCallbackGroup()
        self.book = OrderBook()
        self.lock = threading.Lock()
        self.entries = {}       # goal id bytes -> (entry 또는 None, 거절 이유)
        self.active = {}        # order_id -> 진행 중 정보(amr_k, stage, ...)
        self.amr_clients = {}       # amr k -> ActionClient
        self.state_pub = self.create_publisher(String, "/cell/order_state", LATCHED)
        for k in range(1, AMR_COUNT + 1):
            self.create_subscription(String, amr_topic(k, "state"), lambda msg, k=k: self.on_amr_state(k, msg.data),
                                     LATCHED, callback_group=self.group)
        ActionServer(self, CellOrder, "/cell/order", execute_callback=self.execute,
                     goal_callback=lambda _g: GoalResponse.ACCEPT, handle_accepted_callback=self.on_accepted,
                     cancel_callback=lambda _c: CancelResponse.ACCEPT, callback_group=self.group)
        self.publish_state()
        self.get_logger().info("주문 대기: /cell/order (CellOrder), 상태 /cell/order_state")

    # --- AMR 상태 ---------------------------------------------------------------------------------
    def on_amr_state(self, k, text):
        """AMR k가 B에서 나갔다(undocked): B를 놓아 다음 주문이 시작되게 한다. discharge 중일 때만(래치된 옛 값 무시)."""
        if text != "undocked":
            return
        with self.lock:
            for info in self.active.values():
                if info["amr_k"] == k and info["stage"] == "discharge":
                    self.book.left_b(info["entry"])
        self.publish_state()

    def client(self, k):
        if k not in self.amr_clients:
            self.amr_clients[k] = ActionClient(self, AmrTask, amr_topic(k, "amr_task"), callback_group=self.group)
        return self.amr_clients[k]

    # --- 주문 접수 --------------------------------------------------------------------------------
    def on_accepted(self, gh):
        with self.lock:
            entry, why = self.book.admit(gh.request.order_id, gh.request.in_slot, gh.request.out_slot)
            self.entries[bytes(gh.goal_id.uuid)] = (entry, why)
        if entry:
            self.get_logger().info("주문 접수 %s: 입고 칸 %d → 출고 칸 %d" % (entry["order_id"], entry["in_slot"], entry["out_slot"]))
        else:
            self.get_logger().warning("주문 거절 %s: %s" % (gh.request.order_id, why))
        gh.execute()

    def execute(self, gh):
        entry, why = self.entries.pop(bytes(gh.goal_id.uuid), (None, "알 수 없는 주문"))
        if entry is None:
            return self.finish(gh, None, "rejected", why, "queued")
        self.publish_state()
        while True:
            with self.lock:   # 판단은 잠금 안에서 한 번만 하고, 밖에서는 그 결과(지역 변수)만 본다
                blocked = self.book.blocked
                cancel = not blocked and gh.is_cancel_requested
                if blocked:
                    self.book.drop_queued(entry, "rejected", "앞 주문 멈춤")
                elif cancel:
                    self.book.drop_queued(entry, "canceled", "대기 중 취소")
                elif self.book.can_start(entry):
                    why = self.book.start(entry)
                    if why:
                        self.book.drop_queued(entry, "rejected", why)
                    break
                else:
                    pos = self.book.line.index(entry) + 1 if entry in self.book.line else 0
            if blocked:
                return self.finish(gh, entry, "rejected", "앞 주문이 멈춰 대기열이 막힘: %s" % blocked, "queued")
            if cancel:
                return self.finish(gh, entry, "canceled", "대기 중 취소", "queued", canceled=True)
            gh.publish_feedback(CellOrder.Feedback(stage="queued", queue_position=pos))
            self.publish_state()
            time.sleep(POLL_S)
        if why:
            return self.finish(gh, entry, "rejected", why, "queued")

        with self.lock:
            claimed = self.book.claim_b(entry)
            self.active[entry["order_id"]] = {"entry": entry, "order_id": entry["order_id"], "amr_k": entry["amr_k"],
                                              "in_slot": entry["in_slot"], "out_slot": entry["out_slot"],
                                              "charge_slot": entry["charge_slot"], "stage": "bring"}
        self.get_logger().info("주문 %s 시작: AMR %d, 입고 칸 %d → 출고 칸 %d, 충전 칸 %d" % (
            entry["order_id"], entry["amr_k"], entry["in_slot"], entry["out_slot"], entry["charge_slot"]))
        code, msg, stage = "done", "", "done"
        if not claimed:
            code, msg, stage = "error", "B가 비어 있지 않음", "bring"
        else:
            for task, slots in (("bring", (entry["in_slot"], 0)), ("discharge", (0, entry["out_slot"]))):
                stage = task
                self.active[entry["order_id"]]["stage"] = task
                self.publish_state()
                ok, code, msg = self.run_amr(gh, entry, task, slots)
                if not ok:
                    break
            else:
                stage = "done"
        with self.lock:
            self.book.finish(entry, code if code in ("done", "canceled") else "failed", msg)
            self.active.pop(entry["order_id"], None)
        return self.finish(gh, entry, code, msg, stage, canceled=code == "canceled")

    def run_amr(self, gh, entry, task, slots):
        """AMR 작업 하나를 보내고 끝날 때까지 기다린다. 반환 (성공, 코드, 메시지)."""
        client = self.client(entry["amr_k"])
        # mission은 AMCL 위치가 잡혀야 주문 서버를 연다(Isaac Play 직후 수십 초). 준비될 때까지 계속 기다린다
        # (제한 시간 없음, 주문 취소만 받는다)
        waited = 0.
        while not client.wait_for_server(2.):
            waited += 2.
            if gh.is_cancel_requested:
                return False, "canceled", "AMR %d 미션 대기 중 취소" % entry["amr_k"]
            if waited % 10 < 2:
                self.get_logger().info("AMR %d 미션 준비 대기 (%.0f s)" % (entry["amr_k"], waited))
                # 클라이언트에도 알린다(아무 응답이 없어 멈춘 것처럼 보였다, 2026-12-03)
                gh.publish_feedback(CellOrder.Feedback(stage=task, queue_position=0,
                                                       leg="AMR %d 미션 준비 대기 %.0f s (위치 잡는 중)" % (entry["amr_k"], waited)))

        def fb(msg):
            f = msg.feedback
            gh.publish_feedback(CellOrder.Feedback(stage=task, queue_position=0, leg=f.leg,
                                                   leg_index=f.leg_index, leg_count=f.leg_count))

        future = client.send_goal_async(
            AmrTask.Goal(task=task, in_slot=slots[0], out_slot=slots[1], order_id=entry["order_id"]), feedback_callback=fb)
        while not future.done():
            time.sleep(POLL_S)
        amr_gh = future.result()
        if amr_gh is None or not amr_gh.accepted:
            return False, "rejected", "AMR %d이 %s 작업을 거절" % (entry["amr_k"], task)
        result_future = amr_gh.get_result_async()
        sent_cancel = False
        while not result_future.done():
            if gh.is_cancel_requested and not sent_cancel:
                self.get_logger().warning("주문 %s 취소 요청: AMR %d 작업 중단" % (entry["order_id"], entry["amr_k"]))
                amr_gh.cancel_goal_async()
                sent_cancel = True
            time.sleep(POLL_S)
        r = result_future.result().result
        if r.success:
            return True, "done", ""
        code = "canceled" if sent_cancel or r.code == "canceled" else r.code
        return False, code, "%s %s: %s (구간 %s)" % (task, r.code, r.message, r.leg)

    def finish(self, gh, entry, code, message, stage, canceled=False):
        result = CellOrder.Result(success=code == "done", code=code, message=message, stage=stage)
        if entry:
            result.in_slot, result.out_slot, result.charge_slot = entry["in_slot"], entry["out_slot"], entry["charge_slot"]
        if code == "done":
            gh.succeed()
            self.get_logger().info("주문 %s 끝: %s %s" % (entry["order_id"] if entry else "-", code, message))
        else:
            if canceled and gh.is_cancel_requested:
                gh.canceled()
            else:
                gh.abort()
            self.get_logger().warning("주문 %s 끝: %s %s" % (entry["order_id"] if entry else "-", code, message))
        self.publish_state()
        return result

    def publish_state(self):
        with self.lock:
            active = [{k: v for k, v in info.items() if k != "entry"} for info in self.active.values()]
            queued = [e["order_id"] for e in self.book.line]
            state = self.book.state(active, queued)   # active = 진행 중 주문 목록
        self.state_pub.publish(String(data=json.dumps(state, ensure_ascii=False)))


def main():
    rclpy.init()
    node = Dispatcher()
    executor = MultiThreadedExecutor(8)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
