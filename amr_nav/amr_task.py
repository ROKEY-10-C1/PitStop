#!/usr/bin/env python3
"""AmrTask action 클라이언트 (관제 없이 시험용). 서버: mission.py

python3 amr_nav/amr_task.py bring --in-slot 1            입고 칸 1 → 도킹
python3 amr_nav/amr_task.py discharge                  B 셀 허가 → 출고 칸 1 → 충전 칸
python3 amr_nav/amr_task.py bring                        멈췄던 bring 이어서 (칸 번호 0 = 저장된 값)
python3 amr_nav/amr_task.py auto --in-slot 1            bring 뒤 discharge (B 도킹 → 셀 허가 → 출고 칸 → 충전 칸)
python3 amr_nav/amr_task.py batch                       입고 1·2·3번 차례로 (지금 mission은 1번만 받음)
옵션: --ns /amr_01 (action 이름 앞), --order CN7-001
Ctrl+C = goal 취소 (AMR은 그 자리에서 멈추고 상태를 저장 → 같은 명령으로 이어서)
"""
import argparse
import math

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from cn7_fleet_msgs.action import AmrTask


class Client(Node):
    def __init__(self, ns):
        super().__init__('amr_task_client')
        self.cli = ActionClient(self, AmrTask, f'{ns.rstrip("/")}/amr_task')
        self.last_leg = None

    def on_feedback(self, msg):
        f = msg.feedback
        key = (f.leg_index, f.phase)
        if key != self.last_leg:
            self.last_leg = key
            self.get_logger().info(f'[{f.leg_index + 1}/{f.leg_count}] {f.leg} · {f.phase}'
                                   f'{" (이어서)" if f.resumed else ""}  ({f.x:.2f}, {f.y:.2f}, '
                                   f'{math.degrees(f.yaw):.0f}°) 리프트 {f.lift:.3f} m{" 적재" if f.carrying else ""}')

    def run(self, task, in_slot, out_slot, order):
        if not self.cli.wait_for_server(timeout_sec=5.0):
            self.get_logger().error(f'action 서버 없음: {self.cli._action_name} (mission.py 켰는지)')
            return None
        g = AmrTask.Goal(task=task, in_slot=in_slot, out_slot=out_slot, order_id=order)
        fut = self.cli.send_goal_async(g, feedback_callback=self.on_feedback)
        rclpy.spin_until_future_complete(self, fut)
        gh = fut.result()
        if not gh.accepted:
            self.get_logger().error('goal 거절: 다른 작업 실행 중')
            return None
        res_fut = gh.get_result_async()
        try:
            rclpy.spin_until_future_complete(self, res_fut)
        except KeyboardInterrupt:
            self.get_logger().warn('취소 보냄')
            c = gh.cancel_goal_async()
            rclpy.spin_until_future_complete(self, c, timeout_sec=3.0)
            rclpy.spin_until_future_complete(self, res_fut, timeout_sec=10.0)
        r = res_fut.result().result if res_fut.done() else None
        if r is None:
            self.get_logger().error('결과를 못 받음')
            return None
        detail = (f'결과 {task}: {r.code} {r.message}  stage {r.stage}, '
                  f'구간 [{r.leg_index + 1}/{r.leg_count}] {r.leg}, '
                  f'({r.x:.3f}, {r.y:.3f}, {math.degrees(r.yaw):.2f}°) 리프트 {r.lift:.3f} m')
        if r.dock_error_mm >= 0:
            detail += f', 도킹 오차 {r.dock_error_mm:.2f} mm {r.dock_error_deg:+.3f}°'
        if r.success:
            self.get_logger().info(detail)
        else:
            self.get_logger().error(detail)
        return r

    def transfer(self, slot, out_slot, order):
        brought = self.run('bring', slot, 0, order)
        if not brought or not brought.success:
            return False
        placed = self.run('discharge', 0, out_slot, order)
        return bool(placed and placed.success)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('task', choices=['bring', 'discharge', 'auto', 'batch'])
    ap.add_argument('--in-slot', type=int, default=0)
    ap.add_argument('--out-slot', type=int, default=0)
    ap.add_argument('--order', default='')
    ap.add_argument('--ns', default='')
    a = ap.parse_args()
    if a.task == 'batch' and (a.out_slot or a.order or a.in_slot not in (0, 1, 2, 3)):
        ap.error('batch는 --in-slot 1|2|3으로 시작 칸만 지정할 수 있습니다')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # Ctrl+C를 직접 받아 goal 취소를 보냄
    c = Client(a.ns)
    try:
        if a.task == 'auto':
            return 0 if c.transfer(a.in_slot, a.out_slot, a.order) else 1
        elif a.task == 'batch':
            return 0 if all(c.transfer(slot, 0, '') for slot in range(a.in_slot or 1, 4)) else 1
        else:
            result = c.run(a.task, a.in_slot, a.out_slot, a.order)
            return 0 if result and result.success else 1
    except KeyboardInterrupt:
        return 130
    finally:
        c.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
