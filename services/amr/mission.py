#!/usr/bin/env python3
"""차량 이송 action 서버: cn7_fleet_msgs/action/AmrTask, 이름 amr_task (관제·amr_task.py가 goal을 보냄).

레일 셀 공정(2026-12-01, services/amr/): 경로는 셀 그래프와 같은 common/cell/plan.make_plan()을
isaac/scene/cell_runtime.json의 route로 만든다(services/amr/cell_route.py). Isaac AMR은 cmd_vel·lift_cmd로만 움직인다.
네임스페이스: AMR k마다 /amr_<k>(common/amr_topics.py, 2026-12-02). 아래 이름은 모두 그 아래 상대 이름이다
  (/amr_1/state 등). TF도 그 아래 tf·tf_static을 쓴다(실행: -r __ns:=/amr_1 -r /tf:=tf -r /tf_static:=tf_static).
  bring      입고 통로 끝 → 입고 칸 1 차 밑 → 들어 올림('picked') → 입고 통로 → 0° 회전 → 게이트(작업 높이)
             → B 정밀 도킹 → dock_pose, work_station, 'docked'
  discharge  B 셀 허가(/wheel_cell/amr_release) → 'undocked' → 이송 높이 → 전방 출차 → 동쪽 복귀 통로
             → 출고 통로 → 출고 칸 1 내려놓기('placed') → 서쪽 통로 → 충전 칸 주차('charging')

주행: 고정 레인 추종(cmd_vel 직접, 구간마다 yaw 고정). Nav2 자유 경로(NavigateToPose + MPPI)는 2026-11-26 시험에서
  레인을 벗어나 차를 135° 돌려 주차 차량에 겹쳤다 → 쓰지 않음.
위치: TF map→base_link(Nav2 AMCL: 지도 + /scan_merged(라이다 두 개) + /odom). 정차점(경로 단계 목표마다, 실제 공장의
  바닥 QR 코드·반사판 자리) station_marker_radius 안에서는 dock_marker_topic(기본 Isaac ground_truth) 값을 마커 판독으로
  쓰고, 정차할 때마다 그 값으로 AMCL을 다시 맞춘다(initialpose).
B 도킹: 도크 앞 0.15 m까지 레인 추종 → fine_dock(마커 판독 위치로 mm 맞춤, 목표 0.5 mm·0.001°).
  opennav_docking은 시험했지만 40 mm대·1.6°가 남아 정밀도에 기여하지 않아 뺐다(2026-12-01).
리프트: lift_cmd(Float64, lift_joint m)로 목표를 주고 Isaac이 내는 lift(String)가 1 mm 안이면 다음 단계.
안전: 단계마다 safety_field에 구역 세트(full/near/idle/cell). 감속·정지는 Isaac(차량 쪽 안전 스캐너)이 한다.

에러 (멈추고 보고, 자동 복구는 도킹 재시도 한 번만):
  - 정밀 도킹: 목표 0.5 mm·0.001° (2026-12-01 사용자) / 하드 한계 ±5 mm (KUKA KMP 1500 데이터시트) · 0.2° (추정)
  - 시간 제한: 구간마다 (예상 시간 × 3 + 10 s). 넘으면 'timeout'
  - /cell/estop (Bool, latched) true → 즉시 정지 'estop'
  - 취소 → 'canceled', 프로그램 종료(Ctrl+C) → 'interrupted'
이어서 하기: 구간마다 state_file(JSON, services/amr/state/)에 계획·다음 구간·리프트를 쓴다. 같은 task를 다시 보내면 멈춘 구간부터.
  처음부터: -p reset_state:=true

토픽
  state (String, latched): picked, docked, undocked, placed, charging, dock_failed
  dock_pose (PoseStamped, map, latched), work_station (String JSON, latched)
  status (String JSON, latched, 2 Hz): 관제 cc_gateway용 전체 상태
  표시: payload, route, trail, lift_joint_states

실행: services/amr/README.md
"""
import json
import math
import os
import sys
import threading
import time
import traceback
from uuid import uuid4

import rclpy
from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from cn7_fleet_msgs.action import AmrTask

from cell_route import REPO, goal_slot, load_route, mission_steps             # noqa: E402  경로는 cell plan.py 하나
from fine_dock import PRE_DIST, FineDock, pre_dock                 # noqa: E402
sys.path.insert(0, REPO)
from common.cell.physical_data import (AMR_ACCELERATION, AMR_LIFT_SPEED,   # noqa: E402  0.25 m/s², 0.05 m/s
                                           AMR_SPEED_X, AMR_SPEED_Y)           # 1.0 / 0.56 m/s (KMP 1500)
from common.cell.process import AMR_LIFT_ENTRY                 # noqa: E402
from common.cell.fitment import BODY_LENGTH, BODY_WIDTH        # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
STATE_DIR = os.path.join(HERE, 'state')       # 이어서 하기 파일 <amr_id>.json
DEFAULT_CONFIG = os.path.join(REPO, 'isaac', 'scene', 'cell_runtime.json')  # isaac/build_cell_graph.py가 씀
PLAN_VERSION = 3                           # 2026-12-01 레일 셀 경로(B 한 번 도킹 → 충전 칸)
CAR_SIZE = (BODY_LENGTH, BODY_WIDTH)
HANGER_SIZE = (3.60, 0.88)                 # build.py carrier(): SaddleRail 3.60 m, Crossmember 0.88 m
LIFT_OFFSET = -AMR_LIFT_ENTRY              # lift_joint = 행거 높이 - entry
RELEASE_FLAGS = ('work_complete', 'robots_clear', 'load_retained', 'route_clear')

# 차체 높이 (AssetLibrary Body, 행거 기준 좌표, 2026-11-26 측정): 바닥 1.008 ~ 지붕 2.081 m
BODY_BOTTOM, BODY_TOP = 1.008, 2.081
URDF_LIFT_Z = 0.44                         # URDF lift_joint 원점 높이 (lift_table 프레임)
HANGER_TOP = 0.985                         # build.py carrier(): ChassisPad 윗면 (도킹 높이 기준)
LIFT_PLATE = 0.03                          # URDF lift_table 판 두께
NEAR_AISLE = 0.3                           # m, bring을 받을 때 통로 끝에 있다고 보는 거리 (추정)
TURN_RATE = 0.2                            # rad/s, follow()의 회전 속도 한계


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def quat_yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


class Abort(Exception):
    """작업 중단: code는 result.code (dock_failed, timeout, estop, canceled, interrupted)."""

    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


class Reject(Exception):
    """goal을 시작 전에 거절 (상태가 안 맞음). 움직이지 않았으므로 state는 그대로."""


def route_markers(stamp, steps):
    """경로 표시: 단계 목표를 잇는 선 하나."""
    m = Marker()
    m.header.frame_id, m.header.stamp, m.ns, m.id, m.type = 'map', stamp, 'route', 0, Marker.LINE_STRIP
    m.scale.x, m.pose.orientation.w = 0.05, 1.0
    m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.6, 1.0, 0.8
    m.points = [Point(x=s['target'][0], y=s['target'][1], z=0.02) for s in steps]
    return MarkerArray(markers=[m])


class Mission(Node):
    def __init__(self):
        super().__init__('amr_mission')
        p = lambda n, v: type(v)(self.declare_parameter(n, v).value)
        # 주행 한계 = Isaac 장면 키프레임(isaac/scene_build/process.py amr_travel_time)과 같은 사양 값.
        # 로봇 기준 직진 AMR_SPEED_X, 옆 AMR_SPEED_Y를 넘지 않게 자르고 가속·감속은 AMR_ACCELERATION.
        self.lane_speed = p('lane_speed', AMR_SPEED_X)  # m/s, 레인 속도 상한 (옆 이동은 0.56으로 잘림)
        self.accel = p('accel', AMR_ACCELERATION)       # m/s²
        self.dock_speed = p('dock_speed', 0.3)          # m/s, 셀·칸 안 (추정)
        self.lane_tol = p('lane_tol', 0.02)             # m, 구간 끝 정차 오차
        self.yaw_tol = math.radians(p('yaw_tol_deg', 0.5))
        self.dock_goal = p('dock_goal', 0.0005)             # m, 정밀 도킹 목표 (2026-12-01 사용자: 0.5 mm)
        self.dock_goal_yaw = math.radians(p('dock_goal_yaw_deg', 0.001))   # 사실상 0°(사용자, 4.7 m 끝 0.08 mm)
        self.dock_tol = p('dock_tol', 0.005)                # m, 하드 한계: KMP 1500 데이터시트 ±5 mm
        self.dock_yaw_tol = math.radians(p('dock_yaw_tol_deg', 0.2))   # 추정
        self.timeout_factor = p('timeout_factor', 3.0)      # 구간 시간 제한 = 예상 × 이 값 + 10 s (추정)
        self.release_timeout = p('release_timeout', 180.0)
        self.amr_id = p('amr_id', self.get_namespace().strip('/') or 'amr_1')
        self.state_file = p('state_file', os.path.join(STATE_DIR, self.amr_id + '.json'))   # AMR마다 따로
        reset = p('reset_state', False)
        # 경로·리프트 높이: 셀 그래프 빌더가 쓴 설정(isaac/scene/cell_runtime.json)의 route
        self.route = load_route(p('config', DEFAULT_CONFIG))
        self.lifts = self.route['lift']
        self.dock_target = (self.route['stops']['B'], 0., 0.)
        self.start = tuple(self.route['start'])
        # 정차점 마커 판독(2026-12-01): 경로 단계 목표 station_marker_radius 안이면 이 토픽(Isaac ground_truth)을
        # 바닥 QR·반사판 판독 대신 쓴다
        self.marker = None
        self.marker_radius = p('station_marker_radius', 0.3)   # m, 정차점 마커를 읽는 거리 (추정)
        marker_topic = p('dock_marker_topic', 'ground_truth')
        # 시작할 때 AMCL 초기 위치 = Isaac 시작 자세: 1대 공정은 route start(입고 통로 끝), 주문 공정(--agvs 3)은
        # AGV k가 충전 칸 k(route starts[k-1], 2026-12-05)
        starts = self.route.get('starts') or [self.start]
        k = int(self.amr_id.rsplit('_', 1)[-1]) if self.amr_id.rsplit('_', 1)[-1].isdigit() else 1
        home = tuple(starts[k - 1]) if len(starts) >= k else self.start
        self.init_pose = home if p('set_initial_pose', True) else None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.lift_pub = self.create_publisher(JointState, 'lift_joint_states', 10)
        self.lift_cmd_pub = self.create_publisher(Float64, 'lift_cmd', 10)     # Isaac AMR 리프트 목표
        self.field_pub = self.create_publisher(String, 'safety_field', latched)  # 안전 스캐너 구역 세트
        self.lift_seen = False
        self.create_subscription(String, 'lift', self.on_lift, latched)      # Isaac 리프트 위치
        self.payload_pub = self.create_publisher(MarkerArray, 'payload', latched)
        self.status_pub = self.create_publisher(String, 'state', latched)   # 'docked' 등 한 단어
        self.status_json_pub = self.create_publisher(String, 'status', latched)  # 관제용 전체 상태 JSON, 2 Hz
        self.dock_pose_pub = self.create_publisher(PoseStamped, 'dock_pose', latched)   # 실제로 선 위치
        self.station_pub = self.create_publisher(String, 'work_station', latched)
        self.release = None
        self.create_subscription(String, '/wheel_cell/amr_release', self.on_release, latched)
        self.gate_clear = None                     # /cell/gate_clear(Bool latched): 다음 AGV가 게이트를 지나도 되는가
        self.create_subscription(Bool, '/cell/gate_clear', self.on_gate, latched)
        self.route_pub = self.create_publisher(MarkerArray, 'route', latched)
        self.trail_pub = self.create_publisher(Path, 'trail', latched)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.trail = Path()
        self.trail.header.frame_id = 'map'
        self.estop = False
        self.world_mode = False                 # 월드 좌표 구간: pose()가 마커를 보지 않음
        self.create_subscription(Bool, '/cell/estop', self.on_estop, latched)   # 관제 cc_gateway와 같은 QoS
        self.tf_buf = Buffer()
        TransformListener(self.tf_buf, self)
        if marker_topic:
            self.create_subscription(Odometry, marker_topic, lambda m: setattr(self, 'marker', m.pose.pose), 10)
        # 정차점 마커 자리: 경로 단계 목표 전부(입고·출고 칸, 통로 끝, 게이트, B, 충전 칸), 칸 1~3 모두
        self.markers = sorted({(round(st_['target'][0], 3), round(st_['target'][1], 3))
                               for slot in range(1, len(self.route['slot_x']) + 1)
                               for task in ('bring', 'discharge') for st_ in mission_steps(self.route, task, slot)})

        self.state = self.load_state(reset)
        self.lift = self.state['lift']
        self.car_pose = self.state['car_pose']           # None = 표시할 차 없음
        self.gh = None                                    # 실행 중인 goal
        self.deadline = None
        self.step_info = ('', -1, 0, False)               # (구간, 번호, 개수, 이어서)
        self.busy_lock = threading.Lock()
        self.busy = False
        self.exiting = False
        self.create_timer(0.05, self.publish_lift_and_payload)
        self.create_timer(0.2, self.record_trail)
        self.phase = ''
        self.create_timer(0.5, self.publish_status)

    # ---------- 로그 ----------
    def info(self, s):
        self.get_logger().info(s)

    def warn(self, s):
        self.get_logger().warn(s)

    def error(self, s):
        self.get_logger().error(s)

    # ---------- 상태 파일 ----------
    def load_state(self, reset):
        empty = {'plan_version': PLAN_VERSION, 'stage': 'idle', 'task': '',
                 'in_slot': 0, 'out_slot': 0, 'order_id': '', 'cycle_id': '', 'station': '',
                 'plan': [], 'next': 0, 'lift': self.lifts['entry'], 'car_pose': None, 'fault': None}
        if reset or not os.path.exists(self.state_file):
            self.info(f'상태 파일 {"초기화" if reset else "없음 → 새로 시작"}: {self.state_file} (빈 차, idle)')
            st = empty
        else:
            with open(self.state_file) as f:
                saved = json.load(f)
            if saved.get('plan_version') != PLAN_VERSION and saved.get('stage') != 'idle':
                raise ValueError('이전 맵의 미완료 운행 기록입니다. 장면과 적재 상태 확인 후 reset_state 또는 새 state_file을 지정하세요.')
            st = {**empty, **saved, 'plan_version': PLAN_VERSION}
            if st['stage'] == 'running':            # 구간 도중에 프로그램이 죽음
                st['stage'] = 'fault'
                st['fault'] = {'code': 'interrupted', 'message': '작업 중 프로그램이 종료됨',
                               'leg': st['plan'][st['next']]['name'] if st['next'] < len(st['plan']) else ''}
            self.info(f'상태 불러옴: stage {st["stage"]}, task {st["task"] or "-"}, '
                      f'다음 구간 {st["next"]}/{len(st["plan"])}, 리프트 {st["lift"]:.3f} m'
                      + (f', 고장 {st["fault"]["code"]} ({st["fault"]["leg"]})' if st['fault'] else ''))
        self.state = st
        self.save_state()
        return st

    def save_state(self):
        st = self.state
        st['lift'] = getattr(self, 'lift', st['lift'])
        st['car_pose'] = list(self.car_pose) if getattr(self, 'car_pose', None) else st.get('car_pose')
        st['updated'] = time.strftime('%Y-%m-%d %H:%M:%S')
        os.makedirs(os.path.dirname(self.state_file), exist_ok=True)
        tmp = self.state_file + '.tmp'
        with open(tmp, 'w') as f:
            json.dump(st, f, ensure_ascii=False, indent=1)
        os.replace(tmp, self.state_file)           # 쓰다가 죽어도 이전 파일은 남음

    @property
    def carrying(self):
        return self.lift > self.lifts['stand'] + 1e-3

    def on_lift(self, msg):
        try:
            self.lift = float(msg.data)
        except ValueError:
            return
        self.lift_seen = True

    # ---------- 위치 ----------
    def pose(self):
        """주행 기준 위치: 정차점 마커 근처면 마커 판독, 아니면 AMCL(map→base_link)."""
        p = self.amcl_pose()
        if self.world_mode:
            return p                                   # 월드 구간: 마커를 보지 않는다
        return self.marker_pose(p) or p

    def amcl_pose(self):
        t = self.tf_buf.lookup_transform('map', 'base_link', rclpy.time.Time()).transform
        return t.translation.x, t.translation.y, quat_yaw(t.rotation)

    def marker_pose(self, near):
        """near(x, y)가 정차점 마커 station_marker_radius 안이면 마커 판독 자세, 아니면 None."""
        if self.marker is None or not any(math.hypot(near[0] - mx, near[1] - my) < self.marker_radius
                                          for mx, my in self.markers):
            return None
        m = self.marker
        return m.position.x, m.position.y, quat_yaw(m.orientation)

    def relocalize(self):
        """정차점에 섰을 때 마커 판독 값으로 AMCL을 다시 맞춘다(바닥 QR 코드를 읽은 것과 같음)."""
        try:
            m = self.marker_pose(self.amcl_pose())
        except Exception:
            return
        if m is None:
            return
        msg = PoseWithCovarianceStamped()
        g = self.goal(*m)
        msg.header, msg.pose.pose = g.header, g.pose
        msg.pose.covariance[0] = msg.pose.covariance[7] = 1e-4
        msg.pose.covariance[35] = 1e-4
        self.init_pub.publish(msg)

    def goal(self, x, y, yaw):
        g = PoseStamped()
        g.header.frame_id, g.header.stamp = 'map', self.get_clock().now().to_msg()
        g.pose.position.x, g.pose.position.y = x, y
        g.pose.orientation.z, g.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return g

    # ---------- 표시 ----------
    def record_trail(self):
        """지나간 자취 (주행 기준 위치, 5 cm마다 한 점)."""
        try:
            x, y, yaw = self.pose()
        except Exception:                     # TF가 아직 없음
            return
        last = self.trail.poses[-1].pose.position if self.trail.poses else None
        if last is None or math.hypot(x - last.x, y - last.y) > 0.05:
            self.trail.poses.append(self.goal(x, y, yaw))
            self.trail.header.stamp = self.get_clock().now().to_msg()
            self.trail_pub.publish(self.trail)

    def publish_lift_and_payload(self):
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name, js.position = ['lift_joint'], [self.lift]
        self.lift_pub.publish(js)

        out = MarkerArray()
        # 행거: 리프트 판 위 ~ 패드 윗면 (장면 높이 = lift_joint - 0.12)
        h = Marker()
        h.header.frame_id, h.ns, h.id, h.type = 'lift_table', 'hanger', 0, Marker.CUBE
        h.scale.x, h.scale.y = HANGER_SIZE
        h.scale.z = HANGER_TOP - LIFT_OFFSET - URDF_LIFT_Z - LIFT_PLATE
        h.pose.position.z = LIFT_PLATE + h.scale.z / 2
        h.pose.orientation.w = 1.0
        h.color.r, h.color.g, h.color.b, h.color.a = 0.75, 0.6, 0.2, 0.8
        out.markers.append(h)
        # 차: 리프트가 받침대 높이를 넘으면 행거에 얹혀 같이 움직임, 아니면 놓인 자리에 남음
        c = Marker()
        c.ns, c.id, c.type = 'cn7', 0, Marker.CUBE
        c.scale.x, c.scale.y = CAR_SIZE
        c.scale.z = BODY_TOP - BODY_BOTTOM
        c.color.r, c.color.g, c.color.b, c.color.a = 0.75, 0.1, 0.1, 0.55
        if self.carrying:
            c.header.frame_id = 'lift_table'
            c.pose.position.z = BODY_BOTTOM - LIFT_OFFSET - URDF_LIFT_Z + c.scale.z / 2
            c.pose.orientation.w = 1.0
        elif self.car_pose:
            c.header.frame_id = 'map'
            x, y, yaw = self.car_pose
            c.pose.position.x, c.pose.position.y = x, y
            c.pose.position.z = BODY_BOTTOM + self.lifts['stand'] - LIFT_OFFSET + c.scale.z / 2
            c.pose.orientation.z, c.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        else:
            c.header.frame_id, c.action = 'map', Marker.DELETE
        out.markers.append(c)
        self.payload_pub.publish(out)          # stamp 0 = RViz가 최신 TF로 그림

    def publish_status(self):
        """{ns}/status: 관제 cc_gateway가 robots[].state·mission·리프트·고장을 이 값으로 채운다."""
        st = self.state
        name, i, n, resumed = self.step_info
        try:
            x, y, yaw = self.pose()
        except Exception:
            x = y = yaw = None
        d = {'stage': st['stage'], 'task': st['task'], 'order_id': st['order_id'],
             'in_slot': st['in_slot'], 'out_slot': st['out_slot'],
             'leg': name if st['stage'] == 'running' else '', 'leg_index': i, 'leg_count': n,
             'phase': self.phase if st['stage'] == 'running' else '', 'resumed': resumed,
             'carrying': self.carrying, 'lift': round(float(self.lift), 4), 'estop': self.estop,
             'fault': st['fault'], 'x': x, 'y': y, 'yaw': yaw, 'stamp': time.time()}
        self.status_json_pub.publish(String(data=json.dumps(d, ensure_ascii=False)))

    def report(self, s):
        self.info(f'[상태] {s}')
        self.status_pub.publish(String(data=s))

    def feedback(self, phase):
        self.phase = phase
        if not self.gh:
            return
        name, i, n, resumed = self.step_info
        fb = AmrTask.Feedback()
        fb.leg, fb.leg_index, fb.leg_count, fb.phase, fb.resumed = name, i, n, phase, resumed
        fb.carrying, fb.lift = self.carrying, float(self.lift)
        try:
            fb.x, fb.y, fb.yaw = self.pose()
        except Exception:
            pass
        self.gh.publish_feedback(fb)

    # ---------- 멈춤 조건 ----------
    def on_estop(self, msg):
        if msg.data != self.estop:
            (self.warn if msg.data else self.info)(f'비상정지 {"ON" if msg.data else "해제"} (/cell/estop)')
        self.estop = msg.data
        if msg.data:
            self.stop()

    def stop(self):
        self.cmd_pub.publish(Twist())

    def check_abort(self):
        if self.exiting or not rclpy.ok():
            raise Abort('interrupted', 'ROS 종료')
        if self.estop:
            raise Abort('estop', '비상정지 (/cell/estop)')
        if self.gh and self.gh.is_cancel_requested:
            raise Abort('canceled', '취소 요청')
        # 시간 제한 없음(2026-12-04, 요청): deadline은 기록만 하고 넘어도 중단하지 않는다

    def now(self):
        """초. use_sim_time이면 /clock(Isaac 물리 시간): 물리가 실시간보다 느려도 시간 제한·대기가 맞음."""
        return self.get_clock().now().nanoseconds * 1e-9

    def wait(self, seconds):
        """멈춤 조건을 보면서 기다림 (executor가 다른 스레드에서 콜백을 돌림)."""
        end = self.now() + seconds
        while True:
            self.check_abort()
            left = end - self.now()
            if left <= 0:
                return
            time.sleep(min(0.02, left))

    def limit_time(self, seconds):
        self.deadline = self.now() + self.timeout_factor * seconds + 10.0

    # ---------- 동작 ----------
    def move_lift(self, target, tol=None):
        """Isaac AMR에 리프트 목표를 주고(lift_cmd), 보고된 높이(lift)가 tol 안에 들 때까지 기다린다(기본 1 mm).
        tol이 크면 남은 높이는 다음 단계 이동 중에 마저 올린다(Isaac은 마지막 lift_cmd를 목표로 유지)."""
        tol = max(1e-3, float(tol or 0.))
        self.info(f'리프트 {self.lift:.3f} → {target:.3f} m (lift_joint)')
        self.feedback('lift')
        # 시작 전 대기 한도는 release_timeout: B에서는 Isaac이 설비 인터록(체결 완료·팔 비킴)이 될 때까지 리프트를
        # 움직이지 않는다. 움직이기 시작하면 이동 시간 기준 한도로 바꾼다
        self.deadline = self.now() + self.release_timeout
        was_carrying, sent, start = self.carrying, -1e9, self.lift
        moving = False
        while not (self.lift_seen and abs(target - self.lift) <= tol):
            if self.now() - sent > 1.0:            # 늦게 붙은 구독자도 받게 1 s마다 다시
                self.lift_cmd_pub.publish(Float64(data=float(target)))
                sent = self.now()
            if not moving and abs(self.lift - start) > 1e-3:
                moving = True
                self.limit_time(abs(target - self.lift) / AMR_LIFT_SPEED + 2.0)
            self.wait(0.05)
        if was_carrying and not self.carrying:     # 받침대에 내려놓음 → 차는 그 자리에 남음(표시)
            self.car_pose = self.pose()
        self.save_state()

    def follow(self, name, target, speed, tol, yaw_tol=None):
        """고정 레인 추종: 지금 위치 → target 직선을 따라감 (레인에서 벗어난 만큼 되돌림). yaw는 target으로."""
        x0, y0, yaw0 = self.pose()
        lx, ly = target[0] - x0, target[1] - y0
        length = math.hypot(lx, ly)
        ux, uy = (lx / length, ly / length) if length > 1e-6 else (1.0, 0.0)
        self.info(f'→ {name} ({target[0]:.2f}, {target[1]:.2f}, {math.degrees(target[2]):.0f}°)  {length:.2f} m')
        worst, v_prev, dt = 0.0, 0.0, 0.05
        while True:
            x, y, yaw = self.pose()
            ex, ey, eyaw = target[0] - x, target[1] - y, wrap(target[2] - yaw)
            dist = math.hypot(ex, ey)
            cross = -uy * (x - x0) + ux * (y - y0)              # 레인 옆 벗어남 (+ = 왼쪽)
            worst = max(worst, abs(cross))
            if dist < tol and abs(eyaw) < (yaw_tol or self.yaw_tol):
                break
            along = ex * ux + ey * uy                           # 남은 거리 (레인 방향)
            c, s = math.cos(yaw), math.sin(yaw)
            vmax = min(speed, self.axis_limit(c * ux + s * uy, -s * ux + c * uy))   # 레인 방향의 사양 한계
            # 사다리꼴: 가속 한계 + 남은 거리에서 멈출 수 있는 속도 (+2 cm/s로 끝까지 밀어 줌)
            v = min(vmax, v_prev + self.accel * dt, math.sqrt(2 * self.accel * abs(along)) + 0.02)
            v_prev = v
            v = math.copysign(v, along)
            vx, vy = ux * v + uy * 1.5 * cross, uy * v - ux * 1.5 * cross   # map 기준 속도
            if dist < 0.05:                                     # 끝에서는 점 맞추기
                vx, vy = 0.8 * ex, 0.8 * ey
            if length < 0.05 and abs(eyaw) > (yaw_tol or self.yaw_tol):
                # 제자리 회전 단계: 회전만 하고 위치는 다 돈 뒤에 맞춘다. 회전하며 1 cm/s 보정을 섞으면 Isaac 안전 판정이
                # 주행으로 보고 차를 든 채 도는 동안 보호 구역 정지가 풀리지 않았다(2026-12-01 cycle6·7)
                vx = vy = 0.0
            cmd = Twist()
            cmd.linear.x, cmd.linear.y = c * vx + s * vy, -s * vx + c * vy    # 로봇 기준
            k = min(1.0, AMR_SPEED_X / max(abs(cmd.linear.x), 1e-9), AMR_SPEED_Y / max(abs(cmd.linear.y), 1e-9))
            cmd.linear.x, cmd.linear.y = k * cmd.linear.x, k * cmd.linear.y
            cmd.angular.z = max(-TURN_RATE, min(TURN_RATE, 1.5 * eyaw))
            self.cmd_pub.publish(cmd)
            self.wait(dt)
        self.stop()
        x, y, yaw = self.pose()
        self.info(f'   도착 오차 x {1000 * (target[0] - x):+.1f} mm, y {1000 * (target[1] - y):+.1f} mm, '
                  f'yaw {math.degrees(wrap(target[2] - yaw)):+.2f}°, 레인 최대 이탈 {1000 * worst:.0f} mm')

    @staticmethod
    def axis_limit(fx, fy):
        """로봇 기준 방향 (fx, fy)(단위 벡터)으로 낼 수 있는 최고 속도: 직진 AMR_SPEED_X, 옆 AMR_SPEED_Y."""
        return min(AMR_SPEED_X / max(abs(fx), 1e-9), AMR_SPEED_Y / max(abs(fy), 1e-9))

    def expected_time(self, target, speed):
        """사다리꼴 속도로 걸리는 시간 (process.amr_travel_time과 같은 식, 여유 제외)."""
        x, y, yaw = self.pose()
        d = math.hypot(target[0] - x, target[1] - y)
        if d > 1e-6:
            c, s = math.cos(yaw), math.sin(yaw)
            ux, uy = (target[0] - x) / d, (target[1] - y) / d
            v = min(speed, self.axis_limit(c * ux + s * uy, -s * ux + c * uy))
            t = 2 * math.sqrt(d / self.accel) if d <= v * v / self.accel else d / v + v / self.accel
        else:
            t = 0.0
        return t + abs(wrap(target[2] - yaw)) / TURN_RATE

    def dock(self, target, speed):
        """도크 앞에서 멈춘 뒤 fine_dock으로 mm 단위 맞춤. 하드 한계를 넘으면 뒤로 물러나 한 번 더.
        반환 (거리 오차 m, yaw 오차 rad). 두 번 다 넘으면 Abort('dock_failed')."""
        if self.marker is None:
            self.warn('도크 마커 위치가 없음(dock_marker_topic): AMCL 수 cm 오차로 mm 맞춤이 의미 없음')
        pre = pre_dock(self.pose(), target)
        back = pre or (target[0] - math.cos(target[2]) * PRE_DIST, target[1] - math.sin(target[2]) * PRE_DIST,
                       target[2])                       # 이어서 할 때 이미 도크 가까이면 진입 방향 뒤
        # 시간 제한: 접근 + 정밀 2번 (fine_dock TIMEOUT 30 s × 5번 + 확인)
        self.limit_time(self.expected_time(target, speed) + 2 * 5 * 31.0)

        def send(vx, vy, wz):
            cmd = Twist()
            cmd.linear.x, cmd.linear.y, cmd.angular.z = vx, vy, wz
            self.cmd_pub.publish(cmd)

        for attempt in (1, 2):
            if pre:
                self.follow('도킹 앞 정지', pre, speed, self.lane_tol)
            self.feedback('dock')
            fd = FineDock(self.pose, send, self.now, self.wait, self.info, self.dock_goal, self.dock_goal_yaw)
            ok, (ex, ey, eyaw), (x, y, yaw) = fd.run(target)
            d = math.hypot(ex, ey)
            if ok or (d <= self.dock_tol and abs(eyaw) <= self.dock_yaw_tol):
                break
            if attempt == 1:
                self.warn(f'   정밀 도킹 한계 초과 ({1000 * d:.1f} mm, {math.degrees(eyaw):+.2f}°) → '
                          f'{100 * PRE_DIST:.0f} cm 뒤로 물러나 한 번 더')
                pre = back
        else:
            self.report('dock_failed')
            raise Abort('dock_failed', f'정밀 도킹 실패 2번: {1000 * d:.1f} mm, {math.degrees(eyaw):+.2f}° '
                                       f'(한계 {1000 * self.dock_tol:.0f} mm, {math.degrees(self.dock_yaw_tol):.1f}°)')
        if not ok:
            self.warn(f'   목표({1000 * self.dock_goal:.0f} mm)는 못 맞췄지만 한계 안: {1000 * d:.1f} mm')
        self.info(f'   도킹 확인: {1000 * d:.2f} mm, {math.degrees(eyaw):+.3f}°')
        self.dock_pose_pub.publish(self.goal(x, y, yaw))    # 'docked'보다 먼저: 셀이 바퀴 위치를 보정
        return d, eyaw

    def fine_stop(self, target):
        """차 밑 정차(입고·출고 칸): 레인 정차 뒤 fine_dock으로 mm 맞춤. 한계를 넘으면 경고만 하고 이어 간다
        (차는 행거 핀 틈 ±5 mm 안으로 밀려 실리고, 남은 어긋남은 셀이 측정해 반영한다)."""
        if self.marker_pose(self.pose()) is None:
            self.warn('   정차점 마커 없음: 정밀 맞춤 생략')
            return

        def send(vx, vy, wz):
            cmd = Twist()
            cmd.linear.x, cmd.linear.y, cmd.angular.z = vx, vy, wz
            self.cmd_pub.publish(cmd)

        self.limit_time(5 * 31.0)
        self.feedback('dock')
        fd = FineDock(self.pose, send, self.now, self.wait, self.info, self.dock_goal, self.dock_goal_yaw)
        ok, (ex, ey, eyaw), _ = fd.run(target)
        self.deadline = None
        msg = f'   차 밑 정밀 정차: {1000 * math.hypot(ex, ey):.2f} mm, {math.degrees(eyaw):+.3f}°'
        (self.info if ok else self.warn)(msg)

    def do(self, action, lift_tol=None):
        kind, arg = action.split(':')
        if kind == 'lift':
            self.move_lift(self.lifts[arg], lift_tol)
        elif kind == 'report':
            self.report(arg)
        elif kind == 'station':
            self.state['station'] = arg
            self.publish_station(arg)              # work_station을 state보다 먼저(셀 그래프 내장 구동과 같음)
            self.report('docked')                  # Isaac: 물리 설비로 교대, 시퀀서: 공정 시작
        elif kind == 'wait' and arg == 'gate':
            self.wait_for_gate()
        elif kind == 'wait':
            self.wait_for_release(arg)

    def station_key(self, station):
        return dict(amr=self.amr_id, order=self.state['order_id'],
                    cycle=self.state['cycle_id'], station=station)

    def publish_station(self, station):
        x, y, yaw = self.pose()
        self.station_pub.publish(String(data=json.dumps(
            {**self.station_key(station), 'pose': [x, y, yaw]})))

    def on_release(self, message):
        try:
            data = json.loads(message.data)
        except ValueError:
            return
        if isinstance(data, dict) and data.get('amr') == self.amr_id:
            self.release = data

    def on_gate(self, message):
        self.gate_clear = bool(message.data)

    def wait_for_gate(self):
        """여러 대 공정: 입고 통로 끝(셀 축 밖)에 서서 앞 차가 출차 지점을 지나고 B 설비가 준비될 때까지 기다린다.
        앞 차 체결이 끝날 때까지라 시간 제한은 두지 않는다(취소·비상정지는 받는다)."""
        self.stop()
        self.feedback('wait')
        self.deadline = None
        if self.gate_clear is True:
            return
        self.report('at_gate')
        wait_t0, last_note = self.now(), self.now()
        self.info('게이트 대기: /cell/gate_clear true까지')
        while self.gate_clear is not True:
            self.check_abort()
            if self.now() - last_note >= 30.:
                last_note = self.now()
                self.info(f'   게이트 대기 중 {self.now() - wait_t0:.0f} s (gate_clear {self.gate_clear})')
            self.wait(.05)
        self.info(f'게이트 통과 허가 ({self.now() - wait_t0:.1f} s 기다림)')

    def wait_for_release(self, station):
        self.stop()
        self.feedback('wait')
        self.deadline = self.now() + self.release_timeout
        key = self.station_key(station)
        self.publish_station(station)
        wait_t0, last_note = self.now(), self.now()
        self.info(f'셀 허가 대기: {station} (주문 {key["order"] or "-"}, 제한 {self.release_timeout:.0f} s)')
        while True:
            self.check_abort()
            x, y, yaw = self.pose()
            tx, ty, angle = self.dock_target
            if (not self.carrying or math.hypot(x-tx, y-ty) > self.dock_tol
                    or abs(wrap(yaw-angle)) > self.dock_yaw_tol):
                raise Abort('dock_failed', f'{station} 정차 자세 또는 적재 상태 이탈')
            release = self.release or {}
            if (all(release.get(name) == value for name, value in key.items())
                    and all(release.get(flag) is True for flag in RELEASE_FLAGS)):
                self.info(f'셀 허가 받음: {station} ({self.now() - wait_t0:.1f} s 기다림)')
                return
            if self.now() - last_note >= 10.:        # 10 s마다: 무엇을 기다리는지(허가 키 불일치·미충족 플래그)
                last_note = self.now()
                miss = [f for f in RELEASE_FLAGS if release.get(f) is not True]
                same = all(release.get(n) == v for n, v in key.items())
                self.info(f'   셀 허가 대기 중 {self.now() - wait_t0:.0f} s: 허가 {"수신(키 일치)" if release and same else "없음" if not release else "수신(키 불일치)"}, '
                          f'미충족 {miss or "-"}')
            self.wait(.05)

    # ---------- action ----------
    def on_goal(self, req):
        with self.busy_lock:
            if self.busy:
                self.warn(f'goal 거절: 다른 작업 실행 중 ({self.state["task"]})')
                return GoalResponse.REJECT
            self.busy = True
        return GoalResponse.ACCEPT

    def on_cancel(self, _gh):
        self.info('취소 요청 받음 → 지금 위치에서 멈춤')
        return CancelResponse.ACCEPT

    def prepare(self, g):
        """goal 확인 → (계획, 시작 구간, 이어서 여부). 안 맞으면 Reject."""
        st = self.state
        if g.task not in ('bring', 'discharge'):
            raise Reject(f'알 수 없는 task "{g.task}" (bring | discharge)')
        if self.estop:
            raise Reject('비상정지 중 (/cell/estop)')
        if st['stage'] == 'fault':
            f = st['fault'] or {}
            if g.task != st['task']:
                raise Reject(f'이전 작업 {st["task"]}이(가) "{f.get("leg")}"에서 멈춤 ({f.get("code")}). '
                             f'같은 작업({st["task"]})을 보내면 이어서 함. 처음부터: -p reset_state:=true로 다시 켜기')
            for k in ('in_slot', 'out_slot'):
                v = getattr(g, k)
                if v and v != st[k]:
                    raise Reject(f'이어서 하기는 저장된 {k} {st[k]}로만 (받은 값 {v}, 0이면 저장된 값)')
            if g.order_id and g.order_id != st['order_id']:
                raise Reject('복구 요청의 주문 번호가 저장된 주문과 다릅니다')
            return st['plan'], st['next'], True
        if g.task == 'bring':
            if st['stage'] != 'idle' or self.carrying:
                raise Reject(f'bring은 빈 차 대기 상태에서만 (지금 stage {st["stage"]}, 리프트 {self.lift:.2f} m)')
            try:
                slot = goal_slot('bring', g.in_slot, g.out_slot, 0, len(self.route['slot_x']))
            except ValueError as e:
                raise Reject(str(e))
            x, y, _ = self.pose()
            if math.hypot(x - self.start[0], y - self.start[1]) > NEAR_AISLE:
                raise Reject(f'bring은 입고 통로 끝 {NEAR_AISLE} m 안에서만 (지금 {x:.2f}, {y:.2f})')
            st.update(in_slot=slot, out_slot=0, station='', cycle_id=uuid4().hex,
                      order_id=g.order_id or 'CN7-001')
            self.release = None
            self.car_pose = (self.route['slot_x'][slot - 1], self.route['bay_y'], self.route['yaw']['in'])   # 표시
            return mission_steps(self.route, 'bring', slot), 0, False
        if st['stage'] != 'docked' or st['station'] != 'B' or not self.carrying:
            raise Reject('discharge는 적재 차량이 B에 도킹했을 때만 허용합니다')
        if g.order_id and g.order_id != st['order_id']:
            raise Reject('출고 요청의 주문 번호가 적재된 주문과 다릅니다')
        try:
            slot = goal_slot('discharge', 0, g.out_slot, st['in_slot'] or 1, len(self.route['slot_x']))
        except ValueError as e:
            raise Reject(str(e))
        st['out_slot'] = slot
        return mission_steps(self.route, 'discharge', slot), 0, False

    def result(self, success, code, message, dock=None):
        r = AmrTask.Result()
        st = self.state
        r.success, r.code, r.message, r.stage = success, code, message, st['stage']
        r.leg, r.leg_index, r.leg_count = self.step_info[0], self.step_info[1], self.step_info[2]
        r.carrying, r.lift = self.carrying, float(self.lift)
        try:
            r.x, r.y, r.yaw = self.pose()
        except Exception:
            pass
        r.dock_error_mm, r.dock_error_deg = (1000 * dock[0], math.degrees(dock[1])) if dock else (-1.0, -1.0)
        return r

    def execute(self, gh):
        g = gh.request
        self.gh, self.deadline = gh, None
        self.step_info = ('', -1, 0, False)
        self.info(f'goal: {g.task} in_slot {g.in_slot} out_slot {g.out_slot} order {g.order_id or "-"}')
        try:
            try:
                plan, start, resumed = self.prepare(g)
            except Reject as e:
                self.warn(f'goal 거절: {e}')
                gh.abort()
                return self.result(False, 'rejected', str(e))
            st = self.state
            if resumed:
                self.info(f'이어서 하기: {st["task"]} {start + 1}/{len(plan)} "{plan[start]["name"]}"부터 '
                          f'(멈춘 이유 {st["fault"]["code"]})')
            else:
                st.update(task=g.task, plan=plan, next=0)
            st.update(stage='running', fault=None)
            self.save_state()
            task_t0 = self.now()
            self.info(f'작업 시작: {g.task}, 단계 {len(plan)}개 (시작 {start + 1}번째 "{plan[start]["name"] if start < len(plan) else "-"}")')
            self.route_pub.publish(route_markers(self.get_clock().now().to_msg(), plan))

            dock = None
            for i in range(start, len(plan)):
                s = plan[i]
                self.step_info = (s['name'], i, len(plan), resumed)
                step_t0 = self.now()
                self.info(f'[{i + 1}/{len(plan)}] 시작: {s["name"]} (구간 {s["kind"]}, 월드 {"예" if s.get("world") else "아니오"}, '
                          f'구역 {s.get("field", "full")})')
                st['next'] = i
                self.save_state()
                self.field_pub.publish(String(data=s.get('field', 'full')))   # 안전 스캐너 구역 세트 전환
                for a in s['pre']:
                    self.do(a)
                target, speed = tuple(s['target']), (self.dock_speed if s['slow'] else self.lane_speed)
                self.feedback('move')
                if s['kind'] == 'dock':
                    dock = self.dock(target, speed)
                elif s['kind'] == 'follow':
                    self.limit_time(self.expected_time(target, speed))
                    self.world_mode = bool(s.get('world'))
                    try:
                        self.follow(s['name'], target, speed, self.lane_tol)
                    finally:
                        self.world_mode = False
                    if s.get('world'):
                        pass                           # 월드 좌표만: 재위치·정밀 맞춤 없음
                    else:
                        self.relocalize()              # 정차점 마커로 AMCL을 다시 맞춤
                    if s.get('fine') and not s.get('world'):
                        self.fine_stop(target)         # 차 밑 정차: 마커로 mm 맞춤(차가 AMR 위에서 어긋나지 않게)
                self.deadline = None
                for a in s['post']:
                    self.do(a, s.get('lift_tol'))
                self.deadline = None
                st['next'] = i + 1
                self.save_state()
                self.info(f'[{i + 1}/{len(plan)}] 끝: {s["name"]} ({self.now() - step_t0:.1f} s)')

            st.update(stage='docked' if st['task'] == 'bring' else 'idle', plan=[], next=0)
            if st['task'] == 'discharge':
                st.update(task='', in_slot=0, out_slot=0,
                          order_id='', cycle_id='', station='')
            self.save_state()
            self.info(f'작업 끝: {g.task} → stage {st["stage"]} (총 {self.now() - task_t0:.1f} s, 단계 {len(plan) - start}개)')
            gh.succeed()
            return self.result(True, 'done', '', dock)
        except Abort as e:
            return self.fail(gh, e.code, str(e))
        except Exception as e:                  # 코드 오류 등: 그래도 멈추고 상태를 남김
            self.error(traceback.format_exc())
            return self.fail(gh, 'error', f'{type(e).__name__}: {e}')
        finally:
            self.stop()
            self.gh, self.deadline = None, None
            with self.busy_lock:
                self.busy = False

    def fail(self, gh, code, message):
        self.stop()
        st = self.state
        st.update(stage='fault', fault={'code': code, 'message': message, 'leg': self.step_info[0]})
        self.save_state()
        self.error(f'작업 멈춤 [{code}] {message} — "{self.step_info[0]}" 구간. '
                   f'같은 작업({st["task"]})을 다시 보내면 여기서부터 이어서 함')
        try:
            gh.canceled() if code == 'canceled' else gh.abort()
        except Exception as e:                  # 종료 중이면 goal 상태를 못 바꿀 수 있음
            self.warn(f'goal 상태 변경 실패: {e}')
        return self.result(False, code, message)

    # ---------- 시작 ----------
    def startup(self):
        """action 서버를 열기 전에: (필요하면) 초기 위치 → 주행 기준 위치가 들어올 때까지."""
        if self.init_pose:
            m = PoseWithCovarianceStamped()
            m.header = self.goal(*self.init_pose).header
            m.pose.pose = self.goal(*self.init_pose).pose
            self.init_pub.publish(m)
            self.info(f'AMCL 초기 위치 {self.init_pose}')
        self.info('위치 기다림 (TF map→base_link)...')
        sent = time.monotonic()
        while rclpy.ok():
            try:
                self.pose()
                break
            except Exception:
                rclpy.spin_once(self, timeout_sec=0.1)
            if self.init_pose and time.monotonic() - sent > 2.0:   # AMCL이 늦게 뜨면 초기 위치를 다시
                m = PoseWithCovarianceStamped()
                g = self.goal(*self.init_pose)
                m.header, m.pose.pose = g.header, g.pose
                self.init_pub.publish(m)
                sent = time.monotonic()
        self.route_pub.publish(route_markers(self.get_clock().now().to_msg(),
                                             mission_steps(self.route, 'bring') + mission_steps(self.route, 'discharge')))
        ActionServer(self, AmrTask, 'amr_task', execute_callback=self.execute, goal_callback=self.on_goal,
                     cancel_callback=self.on_cancel, callback_group=ReentrantCallbackGroup())
        self.info(f'action 서버 준비: {self.get_namespace().rstrip("/")}/amr_task (stage {self.state["stage"]})')

    def on_exit(self):
        self.exiting = True                        # 실행 중인 goal 스레드가 멈추게
        self.stop()
        if self.state['stage'] == 'running':
            self.state.update(stage='fault', fault={'code': 'interrupted', 'message': '프로그램 종료',
                                                    'leg': self.step_info[0]})
            self.save_state()
            self.warn(f'작업 중 종료 → 상태 저장 ("{self.step_info[0]}"에서 이어서 할 수 있음)')


def main():
    os.environ.setdefault("ROS_DOMAIN_ID", os.environ.get("CN7_ROS_DOMAIN", "103"))   # 기본 운영 도메인 103
    rclpy.init()
    m = Mission()
    ex = MultiThreadedExecutor()
    try:
        m.startup()
        ex.add_node(m)
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        m.on_exit()
        ex.shutdown()
        m.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
