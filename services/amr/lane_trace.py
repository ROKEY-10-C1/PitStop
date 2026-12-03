#!/usr/bin/env python3
"""레인 이탈 실측: Isaac 정답 위치와 AMCL 위치를 같이 기록해, 레인을 실제로 벗어났는지 AMCL만 흔들렸는지 가린다 (2026-12-02).

cycle11에서 mission이 본(AMCL 기준) 셀 안 레인 이탈이 178~228 mm였다. 레일 로봇과 차 사이 여유(0.14 m)보다 커서,
실제 이탈인지 위치 추정 오차인지 확인한다.

  record  시스템 ROS 2 Jazzy, Isaac·AMCL이 도는 동안 (run_cycle.sh가 같이 띄움)
            python3 services/amr/lane_trace.py record --out <로그>/lane_trace.jsonl --ros-args -p use_sim_time:=true
  report  기록 분석 (ROS 불필요)
            python3 services/amr/lane_trace.py report <로그>/lane_trace.jsonl

레인: mission.follow()는 출발 위치 → 목표 직선을 따라간다. 출발은 정차점 마커 안(마커 = 정답 위치)이고 도착은 목표 2 cm 안이라,
정답 위치로 본 "멈춤 → 다음 멈춤" 직선을 그 구간의 레인으로 쓴다. 움직인 거리 MIN_MOVE 미만(fine_dock 등)은 뺀다.
  true_cross  정답 위치가 레인에서 벗어난 거리(실제 이탈)
  amcl_cross  AMCL 위치가 같은 레인에서 벗어난 거리(mission이 본 이탈)
  amcl_err    같은 시각 AMCL − 정답 거리, yaw 차
"""
import os
import argparse
import json
import math
import sys

RATE = 20.0          # Hz, 기록 주기
MOVING_SPEED = 0.01  # m/s, 이보다 빠르면 움직이는 중
STOP_GAP = 0.5       # s, 이보다 짧게 멈춘 것은 같은 구간으로 봄
MIN_MOVE = 0.3       # m, 이보다 짧은 구간은 레인 구간에서 뺌(정밀 도킹·제자리 회전)
CLEARANCE = 0.14     # m, 레일 로봇과 차 사이 여유(참고 표시용)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def cross_track(p, a, b):
    """점 p가 직선 a→b에서 옆으로 벗어난 거리(+ = 진행 방향 왼쪽)."""
    lx, ly = b[0] - a[0], b[1] - a[1]
    n = math.hypot(lx, ly)
    if n < 1e-9:
        return math.hypot(p[0] - a[0], p[1] - a[1])
    return (-ly * (p[0] - a[0]) + lx * (p[1] - a[1])) / n


def split_moves(rows):
    """정답 위치 기준으로 움직인 구간을 [(시작 i, 끝 i)]로. 시작은 움직이기 직전 멈춘 샘플."""
    moving = [False] * len(rows)
    for i in range(1, len(rows)):
        dt = rows[i]['t'] - rows[i - 1]['t']
        if dt > 0:
            d = math.hypot(rows[i]['tx'] - rows[i - 1]['tx'], rows[i]['ty'] - rows[i - 1]['ty'])
            moving[i] = d / dt > MOVING_SPEED
    segs, start, last = [], None, None
    for i, m in enumerate(moving):
        if not m:
            continue
        if start is not None and rows[i]['t'] - rows[last]['t'] > STOP_GAP:
            segs.append((start, last))
            start = None
        if start is None:
            start = max(i - 1, 0)
        last = i
    if start is not None:
        segs.append((start, last))
    return [(s, e) for s, e in segs
            if math.hypot(rows[e]['tx'] - rows[s]['tx'], rows[e]['ty'] - rows[s]['ty']) >= MIN_MOVE]


def analyze(rows):
    """구간마다 실제·AMCL 이탈과 AMCL 오차."""
    out = []
    for s, e in split_moves(rows):
        a, b = (rows[s]['tx'], rows[s]['ty']), (rows[e]['tx'], rows[e]['ty'])
        seg = [r for r in rows[s:e + 1] if r.get('ax') is not None]
        if not seg:
            continue
        true_c = [cross_track((r['tx'], r['ty']), a, b) for r in seg]
        amcl_c = [cross_track((r['ax'], r['ay']), a, b) for r in seg]
        err = [math.hypot(r['ax'] - r['tx'], r['ay'] - r['ty']) for r in seg]
        yerr = [abs(wrap(r['ayaw'] - r['tyaw'])) for r in seg]
        legs = [r.get('leg') or '' for r in seg]
        out.append({
            'leg': max(set(legs), key=legs.count),
            'carrying': any(r.get('carrying') for r in seg),
            't0': rows[s]['t'], 't1': rows[e]['t'],
            'length': math.hypot(b[0] - a[0], b[1] - a[1]),
            'true_cross_max': max(true_c, key=abs),
            'amcl_cross_max': max(amcl_c, key=abs),
            'amcl_err_max': max(err),
            'amcl_yaw_err_max_deg': math.degrees(max(yerr)),
        })
    return out


def report(path):
    rows = [json.loads(line) for line in open(path) if line.strip()]
    rows = [r for r in rows if r.get('tx') is not None]
    res = analyze(rows)
    print(f'{path}: 샘플 {len(rows)}개, 레인 구간 {len(res)}개 (단위 mm, yaw °)')
    print(f'{"구간":<22}{"적재":>4}{"시각 s":>14}{"길이 m":>8}{"실제 이탈":>10}{"AMCL 이탈":>10}{"AMCL 오차":>10}{"yaw 오차":>9}')
    for r in res:
        print(f'{r["leg"][:21]:<22}{"예" if r["carrying"] else "":>4}{r["t0"]:>7.1f}-{r["t1"]:<6.1f}{r["length"]:>8.2f}'
              f'{r["true_cross_max"] * 1e3:>10.0f}{r["amcl_cross_max"] * 1e3:>10.0f}'
              f'{r["amcl_err_max"] * 1e3:>10.0f}{r["amcl_yaw_err_max_deg"]:>9.2f}')
    if res:
        worst = max(res, key=lambda r: abs(r['true_cross_max']))
        verdict = '여유 안' if abs(worst['true_cross_max']) < CLEARANCE else '여유 초과 — 실제 이탈'
        print(f'실제 이탈 최대 {abs(worst["true_cross_max"]) * 1e3:.0f} mm ({worst["leg"]}), '
              f'AMCL 오차 최대 {max(r["amcl_err_max"] for r in res) * 1e3:.0f} mm, '
              f'레일 로봇 여유 {CLEARANCE * 1e3:.0f} mm 기준 {verdict}')
    return res


def record(out_path, argv):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.time import Time
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformListener

    def yaw_of(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    class Trace(Node):
        def __init__(self):
            super().__init__('lane_trace')
            self.truth, self.status = None, {}
            self.tf = Buffer()
            TransformListener(self.tf, self)
            self.create_subscription(Odometry, 'ground_truth', lambda m: setattr(self, 'truth', m), 10)
            self.create_subscription(String, 'status', self.on_status, 10)
            self.f = open(out_path, 'w')
            self.create_timer(1.0 / RATE, self.tick)
            self.get_logger().info(f'기록: {out_path}')

        def on_status(self, msg):
            try:
                self.status = json.loads(msg.data)
            except ValueError:
                pass

        def tick(self):
            if self.truth is None:
                return
            p = self.truth.pose.pose
            st = self.truth.header.stamp
            row = {'t': st.sec + st.nanosec * 1e-9,
                   'tx': p.position.x, 'ty': p.position.y, 'tyaw': yaw_of(p.orientation),
                   'ax': None, 'ay': None, 'ayaw': None,
                   'leg': self.status.get('leg', ''), 'phase': self.status.get('phase', ''),
                   'carrying': self.status.get('carrying', False)}
            try:     # AMCL 위치 = map→base_link (mission이 마커 밖에서 쓰는 값)
                tr = self.tf.lookup_transform('map', 'base_link', Time())
                row.update(ax=tr.transform.translation.x, ay=tr.transform.translation.y,
                           ayaw=yaw_of(tr.transform.rotation))
            except Exception:  # noqa: BLE001  TF가 아직 없음
                pass
            self.f.write(json.dumps(row) + '\n')
            self.f.flush()

    os.environ.setdefault("ROS_DOMAIN_ID", os.environ.get("CN7_ROS_DOMAIN", "103"))   # 기본 운영 도메인 103
    rclpy.init(args=argv)
    node = Trace()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.f.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('record')
    r.add_argument('--out', required=True)
    p = sub.add_parser('report')
    p.add_argument('path')
    args, rest = ap.parse_known_args()
    if args.cmd == 'record':
        record(args.out, [sys.argv[0], *rest])
    else:
        report(args.path)


if __name__ == '__main__':
    main()
