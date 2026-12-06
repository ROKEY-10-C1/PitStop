#!/usr/bin/env python3
"""셀 주문 보내기 (/cell/order, CellOrder 액션 클라이언트). 서버: services/amr/cell_dispatcher.py (2026-12-05)

python3 services/amr/cell_order.py CN7-001                    다음 입고 칸 차 한 대(1→2→3)
python3 services/amr/cell_order.py CN7-002 --in-slot 2        칸을 정해서
python3 services/amr/cell_order.py CN7-001 CN7-002 CN7-003    여러 건을 한꺼번에(받은 순서대로, 앞 차 B 도킹 뒤 다음 출발)
python3 services/amr/cell_order.py A B C --cancel C            C는 보낸 뒤 바로 취소(대기 중일 때만 됨)
결과: 취소한 것 말고 모두 done이면 종료 코드 0
"""
import argparse
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from cn7_fleet_msgs.action import CellOrder


class Client(Node):
    def __init__(self):
        super().__init__('cell_order_client')
        self.cli = ActionClient(self, CellOrder, '/cell/order')
        self.last = {}

    def feedback(self, order):
        def cb(msg):
            f = msg.feedback
            key = (f.stage, f.queue_position, f.leg_index)
            if self.last.get(order) != key:
                self.last[order] = key
                where = ('대기 %d번째' % f.queue_position if f.stage == 'queued'
                         else '[%d/%d] %s' % (f.leg_index, f.leg_count, f.leg))
                self.get_logger().info('%s %s %s' % (order, f.stage, where))
        return cb


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('orders', nargs='+')
    ap.add_argument('--in-slot', type=int, default=0, help='주문이 한 건일 때만')
    ap.add_argument('--cancel', nargs='*', default=[], help='보낸 뒤 바로 취소할 주문 번호')
    a, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    c = Client()
    log = c.get_logger()
    if not c.cli.wait_for_server(timeout_sec=30.):
        log.error('주문 서버 없음: /cell/order (cell_dispatcher.py 켰는지)')
        return 2
    handles = []
    for order in a.orders:
        g = CellOrder.Goal(order_id=order, in_slot=a.in_slot if len(a.orders) == 1 else 0)
        fut = c.cli.send_goal_async(g, feedback_callback=c.feedback(order))
        rclpy.spin_until_future_complete(c, fut)
        handles.append((order, fut.result()))
    for order, gh in handles:
        if order in a.cancel:
            fut = gh.cancel_goal_async()
            rclpy.spin_until_future_complete(c, fut)
            log.info('%s 취소 요청: %s' % (order, '받음' if fut.result().goals_canceling else '거절'))
    ok = True
    try:
        for order, gh in handles:
            fut = gh.get_result_async()
            rclpy.spin_until_future_complete(c, fut)
            r = fut.result().result
            (log.info if r.success else log.warn)('결과 %s: %s 칸 %d AGV %d 단계 %s %s'
                                                  % (order, r.code, r.slot, r.agv, r.stage, r.message))
            ok &= r.success or (order in a.cancel and r.code == 'canceled')
    except KeyboardInterrupt:
        return 130
    finally:
        c.destroy_node()
        rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
