#!/usr/bin/env python3
"""셀 주문 관제 (시스템 ROS 2 Jazzy, 2026-12-05 AGV 3대 주문 공정).

  /cell/order        (cn7_fleet_msgs/action/CellOrder)  주문 한 건 = 입고 칸 차 한 대
  /cell/order_state  (std_msgs/String JSON, latched)     주문마다 칸·AGV·단계, 막힘, 남은 칸
  /cell/orders_done  (std_msgs/Bool, latched)            받은 주문이 모두 끝남(done·failed·rejected·canceled)

칸 k의 주문은 AGV k가 맡는다: 충전 칸 k → 출발점 순간이동(teleport.send_teleport) → /amr_<k>/amr_task bring
(입고 칸 k → 게이트에서 /cell/gate_clear 대기 → B 도킹) → discharge(셀 허가 → 출고 칸 k → 충전 칸 k).
앞 주문의 AGV가 B에 도킹하면 다음 주문이 출발한다(order_book.OrderBook.next_to_start). B 장착·체결은 셀 시퀀서가 한다.
취소는 대기 중일 때만. 도중 실패면 그 주문 failed, 대기 주문 rejected, 진행 중인 다른 주문은 끝까지.

    python3 services/amr/cell_dispatcher.py --ros-args -p use_sim_time:=true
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
from std_msgs.msg import Bool, String

from cn7_fleet_msgs.action import AmrTask, CellOrder

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
sys.path.insert(0, REPO)
from cell_route import load_route  # noqa: E402
from order_book import OrderBook, Rejected  # noqa: E402
from teleport import send_teleport  # noqa: E402
from common.amr_topics import AMR_COUNT, amr_topic  # noqa: E402

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
POLL_S = .1
CONFIG = os.path.join(REPO, 'isaac', 'scene', 'cell_runtime.json')
STATE_STAGES = {'at_gate': 'at_gate', 'undocked': 'discharge'}   # /amr_<k>/state → 주문 단계


class Dispatcher(Node):
    def __init__(self):
        super().__init__('cell_dispatcher')
        self.group = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.book = OrderBook()
        self.start_pose = load_route(CONFIG)['start']
        self.goals = {}                                  # goal id → Order 또는 Rejected
        self.last_state = None
        self.state_pub = self.create_publisher(String, '/cell/order_state', LATCHED)
        self.done_pub = self.create_publisher(Bool, '/cell/orders_done', LATCHED)
        self.agvs = {k: ActionClient(self, AmrTask, amr_topic(k, 'amr_task'), callback_group=self.group)
                     for k in range(1, AMR_COUNT + 1)}
        for k in self.agvs:
            self.create_subscription(String, amr_topic(k, 'state'), lambda m, k=k: self.on_agv_state(k, m.data),
                                     LATCHED, callback_group=self.group)
        ActionServer(self, CellOrder, '/cell/order', execute_callback=self.execute, goal_callback=self.on_goal,
                     handle_accepted_callback=self.on_accepted, cancel_callback=self.on_cancel,
                     callback_group=self.group)
        self.create_timer(.5, self.publish_state, callback_group=self.group)
        self.publish_state()
        self.info('주문 대기: /cell/order (CellOrder), 상태 /cell/order_state, AGV %d대' % len(self.agvs))

    def info(self, text):
        self.get_logger().info(text)

    # ---- 받기 ----
    def on_goal(self, _goal):
        return GoalResponse.ACCEPT                       # 거절 이유는 결과(rejected)로 돌려준다

    def on_accepted(self, gh):
        g = gh.request
        with self.lock:
            try:
                order = self.book.admit(g.order_id, g.in_slot)
                self.info('주문 %s 받음: 칸 %d, AGV %d' % (order.order_id, order.slot, order.agv))
            except Rejected as error:
                order = error
                self.get_logger().warn('주문 %s 거절: %s' % (g.order_id or '-', error))
            self.goals[bytes(gh.goal_id.uuid)] = order
        gh.execute()

    def on_cancel(self, gh):
        with self.lock:
            order = self.goals.get(bytes(gh.goal_id.uuid))
            ok = not isinstance(order, Rejected) and order is not None and order.stage == 'queued'
        if not ok:
            self.get_logger().warn('취소 거절: 대기 중인 주문만 취소할 수 있음')
        return CancelResponse.ACCEPT if ok else CancelResponse.REJECT

    def on_agv_state(self, k, state):
        stage = STATE_STAGES.get(state)
        if not stage:
            return
        with self.lock:
            order = next((o for o in self.book.orders if o.agv == k and o.stage in ('bring', 'at_gate', 'in_cell')), None)
            if order and order.stage != stage:
                self.book.set_stage(order.order_id, stage)
                self.info('주문 %s: %s' % (order.order_id, stage))

    # ---- 진행 ----
    def sets(self):
        running = {o.agv for o in self.book.orders if o.stage in ('bring', 'at_gate', 'in_cell', 'discharge')}
        docked = {o.agv for o in self.book.orders if o.stage in ('in_cell', 'discharge')}
        return docked, running

    def execute(self, gh):
        order = self.goals.get(bytes(gh.goal_id.uuid))
        if isinstance(order, Rejected) or order is None:
            return self.finish(gh, None, 'rejected', str(order or '내부 오류'), 'queued')
        while True:                                       # 차례 기다리기(lock 안에서 finish를 부르지 않는다: publish_state가 lock)
            with self.lock:
                if gh.is_cancel_requested and self.book.cancel(order.order_id):
                    end = 'canceled', '대기 중 취소'
                elif order.stage == 'rejected':
                    end = 'rejected', order.message
                elif self.book.next_to_start(*self.sets()) is order:
                    self.book.start(order.order_id)
                    break
                else:
                    end = None
                    queued = [o for o in self.book.orders if o.stage == 'queued']
                    pos = queued.index(order) if order in queued else 0
            if end:
                return self.finish(gh, order, *end, 'queued')
            gh.publish_feedback(CellOrder.Feedback(stage='queued', queue_position=pos))
            time.sleep(POLL_S)
        k = order.agv
        self.info('주문 %s 출발: AGV %d를 출발점으로 옮김 → 입고 칸 %d' % (order.order_id, k, order.slot))
        if not send_teleport(self, k, self.start_pose, spin=False):
            return self.fail(gh, order, 'AGV %d 순간이동 실패(AMCL이 출발점을 못 잡음)' % k, 'bring')
        for task in ('bring', 'discharge'):
            ok, message = self.run_agv(gh, order, task)
            if not ok:
                return self.fail(gh, order, message, order.stage)
            if task == 'bring':
                with self.lock:
                    self.book.set_stage(order.order_id, 'in_cell')
                self.info('주문 %s: B 도킹(in_cell)' % order.order_id)
        with self.lock:
            self.book.finish(order.order_id)
        return self.finish(gh, order, 'done', '', 'done')

    def run_agv(self, gh, order, task):
        """AGV 작업 한 건. 반환 (성공, 메시지)."""
        client = self.agvs[order.agv]
        if not client.wait_for_server(timeout_sec=10.):
            return False, 'AGV %d 미션(%s)이 없음' % (order.agv, amr_topic(order.agv, 'amr_task'))
        goal = AmrTask.Goal(task=task, in_slot=order.slot if task == 'bring' else 0,
                            out_slot=order.slot if task == 'discharge' else 0, order_id=order.order_id)

        def feedback(msg):
            f = msg.feedback
            gh.publish_feedback(CellOrder.Feedback(stage=order.stage, queue_position=0, leg=f.leg,
                                                   leg_index=f.leg_index, leg_count=f.leg_count))
        fut = client.send_goal_async(goal, feedback_callback=feedback)
        while not fut.done():
            time.sleep(POLL_S)
        agv_gh = fut.result()
        if not agv_gh.accepted:
            return False, 'AGV %d가 %s를 거절' % (order.agv, task)
        res = agv_gh.get_result_async()
        while not res.done():
            time.sleep(POLL_S)
        r = res.result().result
        if r.success:
            return True, ''
        return False, 'AGV %d %s %s: %s (구간 %s)' % (order.agv, task, r.code, r.message, r.leg)

    def fail(self, gh, order, message, stage):
        with self.lock:
            rejected = self.book.fail(order.order_id, message)
        if rejected:
            self.get_logger().warn('대기 주문 거절: %s' % ', '.join(o.order_id for o in rejected))
        return self.finish(gh, order, 'failed', message, stage)

    def finish(self, gh, order, code, message, stage):
        result = CellOrder.Result(success=code == 'done', code=code, message=message, stage=stage)
        if order is not None and not isinstance(order, Rejected):
            result.slot, result.agv = order.slot, order.agv
        if code == 'done':
            gh.succeed()
        elif code == 'canceled':
            gh.canceled()
        else:
            gh.abort()
        (self.info if code == 'done' else self.get_logger().warn)(
            '주문 %s 끝: %s %s' % (getattr(order, 'order_id', '-'), code, message))
        self.publish_state()
        return result

    def publish_state(self):
        with self.lock:
            data = self.book.state()
        text = json.dumps(data, ensure_ascii=False)
        if text == self.last_state:
            return
        self.last_state = text
        self.state_pub.publish(String(data=text))
        self.done_pub.publish(Bool(data=data['all_done']))


def main():
    rclpy.init()
    node = Dispatcher()
    ex = MultiThreadedExecutor(num_threads=8)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
