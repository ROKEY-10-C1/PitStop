#!/usr/bin/env python3
"""셀 주문 디스패처 (시스템 ROS 2 Jazzy, 2026-12-02): 주문(액션)이 들어오면 공정을 진행한다.

  /cell/order   (cn7_fleet_msgs/action/CellOrder)  주문 한 건 = 입고 칸 차 한 대. 받은 순서대로 한 건씩.
  /cell/order_state (std_msgs/String JSON, latched)  대기열·진행 중 주문·최근 결과·막힘

주문을 받으면 AMR 미션(/amr_<k>/amr_task)에 bring(입고 칸 → B 도킹) → discharge(셀 허가 → 출고 칸 → 충전 칸)를 차례로 보낸다.
B 장착·체결은 셀 시퀀서가 B 도킹(/amr_<k>/work_station)을 보고 진행한다. 칸·충전 칸 규칙과 막힘은 order_book.py.

취소: 대기 중이면 바로 없앰. 진행 중이면 AMR 작업을 취소(AMR은 감속해 서고 상태를 저장)하고 canceled로 끝낸 뒤
대기열을 막는다(차·AMR이 중간 자리). 실패도 같다. 막힌 동안 오는 주문은 rejected.

    python3 services/amr/cell_dispatcher.py --ros-args -p use_sim_time:=true
"""
import json
import os
import sys
import threading
import time
from collections import deque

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
except ImportError:                                     # 저장소 루트에서 python3 -m 으로 실행
    from services.amr.order_book import OrderBook
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from common.amr_topics import amr_topic  # noqa: E402  AMR별 이름 /amr_<k>/ (2026-12-02)

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
POLL_S = .1
AMR_K = 1                                               # 2단계: AMR 한 대(4단계에서 주문마다 k)


class Dispatcher(Node):
    def __init__(self):
        super().__init__('cell_dispatcher')
        self.group = ReentrantCallbackGroup()
        self.book = OrderBook()
        self.lock = threading.Lock()
        self.entries = {}                               # goal id → (entry 또는 None, 거절 이유)
        self.line = deque()                             # 받은 순서의 goal id (대기·진행)
        self.active = None                              # 진행 중 entry(+stage)
        self.state_pub = self.create_publisher(String, '/cell/order_state', LATCHED)
        self.amr = ActionClient(self, AmrTask, amr_topic(AMR_K, 'amr_task'), callback_group=self.group)
        self.server = ActionServer(self, CellOrder, '/cell/order', execute_callback=self.execute,
                                   goal_callback=self.on_goal, handle_accepted_callback=self.on_accepted,
                                   cancel_callback=self.on_cancel, callback_group=self.group)
        self.publish_state()
        self.get_logger().info('주문 대기: /cell/order (CellOrder), 상태 /cell/order_state')

    # ---- 받기 ----
    def on_goal(self, _goal):
        return GoalResponse.ACCEPT                      # 거절 이유는 결과(rejected)로 돌려준다

    def on_accepted(self, gh):
        """받은 순서대로 칸을 정한다(goal id와 함께)."""
        g = gh.request
        with self.lock:
            entry, why = self.book.admit(g.order_id, g.in_slot, g.out_slot)
            self.entries[bytes(gh.goal_id.uuid)] = (entry, why)
            if entry is not None:
                self.line.append(bytes(gh.goal_id.uuid))
        self.get_logger().info('주문 %s: %s' % (g.order_id or '-', 'in %d out %d' % (entry['in_slot'], entry['out_slot'])
                                                if entry else '거절 — ' + why))
        gh.execute()

    def on_cancel(self, _gh):
        return CancelResponse.ACCEPT

    # ---- 진행 ----
    def execute(self, gh):
        key = bytes(gh.goal_id.uuid)
        with self.lock:
            entry, why = self.entries.get(key, (None, '내부 오류: 주문 정보 없음'))
        if entry is None:
            return self.finish(gh, None, 'rejected', why, 'queued')
        self.publish_state()
        # 차례 기다리기
        while True:
            with self.lock:
                head = self.line[0] == key
                blocked = self.book.blocked
            if blocked:
                with self.lock:
                    self.line.remove(key)
                    self.book.drop_queued(entry, 'rejected', '앞 주문 멈춤')
                return self.finish(gh, entry, 'rejected', '앞 주문이 멈춰 대기열이 막힘: %s' % blocked, 'queued')
            if gh.is_cancel_requested:
                with self.lock:
                    self.line.remove(key)
                    self.book.drop_queued(entry, 'canceled', '대기 중 취소')
                return self.finish(gh, entry, 'canceled', '대기 중 취소', 'queued', canceled=True)
            if head:
                break
            with self.lock:
                pos = list(self.line).index(key)
            gh.publish_feedback(CellOrder.Feedback(stage='queued', queue_position=pos))
            time.sleep(POLL_S)
        with self.lock:
            why = self.book.start(entry)
        if why:
            with self.lock:
                self.line.popleft()
                self.book.drop_queued(entry, 'rejected', why)
            return self.finish(gh, entry, 'rejected', why, 'queued')
        self.active = dict(entry, stage='bring')
        self.publish_state()
        self.get_logger().info('주문 %s 시작: 입고 칸 %d → 출고 칸 %d, 충전 칸 %d'
                               % (entry['order_id'], entry['in_slot'], entry['out_slot'], entry['charge_slot']))
        code, msg, stage = 'done', '', 'done'
        for task, slots in (('bring', (entry['in_slot'], 0)), ('discharge', (0, entry['out_slot']))):
            self.active['stage'] = stage = task
            self.publish_state()
            ok, code, msg = self.run_amr(gh, task, slots, entry['order_id'])
            if not ok:
                break
        else:
            stage = 'done'
        with self.lock:
            self.line.popleft()
            self.book.finish(entry, code if code in ('done', 'canceled') else 'failed', msg)
        self.active = None
        return self.finish(gh, entry, code if code in ('done', 'canceled') else 'failed', msg, stage,
                           canceled=code == 'canceled')

    def run_amr(self, gh, task, slots, order_id):
        """AMR 미션 작업 한 건. 반환 (성공, code, message). 주문 취소가 오면 AMR 작업을 취소한다."""
        if not self.amr.wait_for_server(timeout_sec=10.):
            return False, 'error', 'AMR 미션(/amr_task)이 없음'
        goal = AmrTask.Goal(task=task, in_slot=slots[0], out_slot=slots[1], order_id=order_id)

        def feedback(msg):
            f = msg.feedback
            gh.publish_feedback(CellOrder.Feedback(stage=task, queue_position=0, leg=f.leg,
                                                   leg_index=f.leg_index, leg_count=f.leg_count))
        fut = self.amr.send_goal_async(goal, feedback_callback=feedback)
        while not fut.done():
            time.sleep(POLL_S)
        amr_gh = fut.result()
        if not amr_gh.accepted:
            return False, 'rejected', 'AMR이 %s 작업을 거절' % task
        res = amr_gh.get_result_async()
        sent_cancel = False
        while not res.done():
            if gh.is_cancel_requested and not sent_cancel:
                self.get_logger().warn('주문 취소: AMR %s 작업 취소' % task)
                amr_gh.cancel_goal_async()
                sent_cancel = True
            time.sleep(POLL_S)
        r = res.result().result
        if r.success:
            return True, 'done', ''
        code = 'canceled' if sent_cancel or r.code == 'canceled' else r.code
        return False, code, '%s %s: %s (구간 %s)' % (task, r.code, r.message, r.leg)

    def finish(self, gh, entry, code, message, stage, canceled=False):
        result = CellOrder.Result(success=code == 'done', code=code, message=message, stage=stage)
        if entry:
            result.in_slot, result.out_slot, result.charge_slot = entry['in_slot'], entry['out_slot'], entry['charge_slot']
        if code == 'done':
            gh.succeed()
        elif canceled and gh.is_cancel_requested:
            gh.canceled()
        else:
            gh.abort()
        (self.get_logger().info if code == 'done' else self.get_logger().warn)(
            '주문 %s 끝: %s %s' % (entry['order_id'] if entry else '-', code, message))
        self.publish_state()
        return result

    def publish_state(self):
        with self.lock:
            queued = [self.entries[k][0]['order_id'] for k in self.line
                      if self.entries.get(k, (None,))[0] and (self.active is None or
                                                              self.entries[k][0]['order_id'] != self.active['order_id'])]
            data = self.book.state(self.active, queued)
        self.state_pub.publish(String(data=json.dumps(data, ensure_ascii=False)))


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
