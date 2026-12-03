#!/usr/bin/env python3
"""셀 주문 보내기 (/cell/order, CellOrder 액션 클라이언트). 서버: services/amr/cell_dispatcher.py

python3 services/amr/cell_order.py CN7-001                      다음 입고 칸 차 한 대(1→2→3)
python3 services/amr/cell_order.py CN7-002 --in-slot 2 --out-slot 2
python3 services/amr/cell_order.py CN7-001 CN7-002 CN7-003       여러 건을 한꺼번에(받은 순서대로 처리)
Ctrl+C = 보낸 주문 모두 취소(진행 중이면 AMR이 서고 대기열이 막힌다)
결과: 모두 done이면 종료 코드 0
"""
import argparse
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from cn7_fleet_msgs.action import CellOrder


class Client(Node):
    def __init__(self):
        super().__init__('cell_order_client')
        self.cli = ActionClient(self, CellOrder, '/cell/order')
        self.last = {}

    def feedback(self, order):
        def cb(msg):
            f = msg.feedback
            key = (f.stage, f.queue_position, f.leg_index, f.leg if not f.leg_count else '')
            if self.last.get(order) != key:
                self.last[order] = key
                where = ('대기 %d번째' % f.queue_position if f.stage == 'queued'
                         else f.leg if not f.leg_count             # 구간 정보 없음: 디스패처 알림(미션 준비 대기 등)
                         else '[%d/%d] %s' % (f.leg_index + 1, f.leg_count, f.leg))
                self.get_logger().info('%s %s %s' % (order, f.stage, where))
        return cb


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('orders', nargs='+')
    ap.add_argument('--in-slot', type=int, default=0)
    ap.add_argument('--out-slot', type=int, default=0)
    a, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    c = Client()
    if not c.cli.wait_for_server(timeout_sec=10.):
        c.get_logger().error('주문 서버 없음: /cell/order (cell_dispatcher.py 켰는지)')
        return 2
    handles = []
    for order in a.orders:
        g = CellOrder.Goal(order_id=order, in_slot=a.in_slot if len(a.orders) == 1 else 0,
                           out_slot=a.out_slot if len(a.orders) == 1 else 0)
        fut = c.cli.send_goal_async(g, feedback_callback=c.feedback(order))
        rclpy.spin_until_future_complete(c, fut)
        handles.append((order, fut.result()))
    results = [(order, gh.get_result_async()) for order, gh in handles]
    ok = True
    try:
        for order, res in results:
            rclpy.spin_until_future_complete(c, res)
    except KeyboardInterrupt:
        c.get_logger().warn('취소 보냄')
        for _, gh in handles:
            gh.cancel_goal_async()
        for order, res in results:
            rclpy.spin_until_future_complete(c, res, timeout_sec=30.)
    for order, res in results:
        r = res.result().result if res.done() else None
        if r is None:
            c.get_logger().error('%s 결과 못 받음' % order)
            ok = False
            continue
        line = '결과 %s: %s %s (단계 %s, 입고 %d → 출고 %d, 충전 칸 %d)' % (
            order, r.code, r.message, r.stage, r.in_slot, r.out_slot, r.charge_slot)
        (c.get_logger().info if r.success else c.get_logger().error)(line)
        ok = ok and r.success
    c.destroy_node()
    rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
