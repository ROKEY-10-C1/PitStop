#!/usr/bin/env python3
"""AmrTask action 클라이언트 (관제 없이 시험용). 서버: mission.py

python3 services/amr/amr_task.py bring --in-slot 1            입고 칸 1 → 도킹
python3 services/amr/amr_task.py discharge                  B 셀 허가 → 출고 칸 1 → 충전 칸
python3 services/amr/amr_task.py bring                        멈췄던 bring 이어서 (칸 번호 0 = 저장된 값)
python3 services/amr/amr_task.py auto --in-slot 1            bring 뒤 discharge (B 도킹 → 셀 허가 → 출고 칸 → 충전 칸)
옵션: --ns /amr_1 (action 이름 앞, 기본 /amr_1), --order CN7-001
Ctrl+C = goal 취소 (AMR은 그 자리에서 멈추고 상태를 저장 → 같은 명령으로 이어서)
"""
import os
import sys
import argparse
import json
import math

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from cn7_fleet_msgs.action import AmrTask

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
sys.path.insert(0, REPO)
from common.contract import robot_slots  # noqa: E402

RETRY_WAIT = {'not_at_pick': '타이어 판별 통과 전', 'not_ready': '설비 준비 전'}   # 관제 model.RETRY_REASONS와 같은 코드
SLOT_KO = {'mount_left': '장착 좌', 'mount_right': '장착 우', 'fasten_left': '체결 좌', 'fasten_right': '체결 우'}


class Client(Node):
    def __init__(self, ns):
        super().__init__('amr_task_client')
        self.cli = ActionClient(self, AmrTask, f'{ns.rstrip("/")}/amr_task')
        self.last_leg = None
        self.waiting = {}          # 칸 -> 마지막으로 알린 재시도 대기(같은 대기는 한 번만 출력)
        # 장착·체결 로봇팔: 단계 결과(state)와 핵심 이벤트(장착 feedback의 events)를 AMR 로그와 같이 보여 준다(2026-12-04)
        for slot, (_, state) in robot_slots().items():
            if slot.startswith(('mount_', 'fasten_')):
                self.create_subscription(String, '/' + state, lambda m, n=slot: self.on_arm_state(n, m.data), 10)
        for side in ('left', 'right'):        # 핵심 이벤트는 장착 feedback JSON의 events 칸으로 온다
            self.create_subscription(String, f'/mount_robot/{side}/feedback',
                                     lambda m, n=f'mount_{side}': self.on_arm_feedback(n, m.data), 30)

    def on_arm_state(self, slot, text):
        bits = text.split(':')                      # 'FL:insert:done' / 'FL:insert:fail:<사유>' / '...:busy'
        if len(bits) < 3 or bits[2] == 'busy':
            return
        if bits[2] == 'fail' and len(bits) > 3 and bits[3] in RETRY_WAIT:
            # 실패가 아니라 시퀀서가 1 s마다 다시 보내는 재시도 응답(타이어 판별 통과 대기 등): 처음 한 번만 알린다
            key = (slot, bits[0], bits[1], bits[3])
            if self.waiting.get(slot) != key:
                self.waiting[slot] = key
                self.get_logger().info(f'  [{SLOT_KO.get(slot, slot)}] {bits[0]} {bits[1]} 대기: {RETRY_WAIT[bits[3]]}')
            return
        self.waiting.pop(slot, None)
        detail = ' '.join(bits[2:]) if bits[2] != 'done' else '완료'
        text = f'  [{SLOT_KO.get(slot, slot)}] {bits[0]} {bits[1]} {detail}'
        # rclpy는 호출 위치마다 심각도를 고정한다: 같은 줄에서 error·info를 번갈아 부르면 ValueError로 클라이언트가 죽는다
        if bits[2] == 'fail':
            self.get_logger().error(text)
        else:
            self.get_logger().info(text)

    def on_arm_feedback(self, slot, text):
        if '"events"' not in text:
            return
        try:
            events = json.loads(text).get('events') or []
        except ValueError:
            return
        for e in events:
            self.on_arm_event(dict(e, slot=slot))

    def on_arm_event(self, e):
        extra = ' '.join(f'{k}={v}' for k, v in e.items() if k not in ('code', 'slot', 'wheel', 't') and v is not None)
        text = (f'  [{SLOT_KO.get(e.get("slot"), e.get("slot"))}] {e.get("wheel")} 이벤트 {e.get("code")}'
                f'{" · " + extra if extra else ""}  (sim {e.get("t")} s)')
        if e.get('code') in ('failed', 'vision_failed', 'jam_retry', 'jam_backed'):   # 같은 줄 심각도 고정 때문에 호출 위치를 나눈다
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)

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
    ap.add_argument('task', choices=['bring', 'discharge', 'auto'])
    ap.add_argument('--in-slot', type=int, default=0)
    ap.add_argument('--out-slot', type=int, default=0)
    ap.add_argument('--order', default='')
    ap.add_argument('--ns', default='/amr_1')
    ap.add_argument('--teleport', action='store_true',
                    help='bring 전에 AGV를 출발점(입고 통로 끝)으로 옮기고 AMCL을 다시 잡는다(충전 칸에서 시작, 2026-12-05)')
    a = ap.parse_args()
    os.environ.setdefault("ROS_DOMAIN_ID", os.environ.get("CN7_ROS_DOMAIN", "103"))   # 기본 운영 도메인 103
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # Ctrl+C를 직접 받아 goal 취소를 보냄
    c = Client(a.ns)
    try:
        if a.teleport and a.task in ('bring', 'auto'):
            from cell_route import load_route
            from teleport import send_teleport
            k = int(a.ns.rstrip('/').rsplit('_', 1)[1])
            start = load_route(os.path.join(REPO, 'isaac', 'scene', 'cell_runtime.json'))['start']
            if not send_teleport(c, k, start):
                c.get_logger().error(f'AGV {k} 순간이동 실패: AMCL이 출발점 {start}을 못 잡음')
                return 1
            c.get_logger().info(f'AGV {k} 출발점으로 순간이동')
        if a.task == 'auto':
            return 0 if c.transfer(a.in_slot, a.out_slot, a.order) else 1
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
