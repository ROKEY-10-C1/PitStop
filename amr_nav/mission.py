#!/usr/bin/env python3
"""차량 이송 action 서버: cn7_fleet_msgs/action/AmrTask, 이름 amr_task (관제·amr_task.py가 goal을 보냄).

레일 셀 공정(2026-12-01, amr_nav/): 경로는 셀 그래프와 같은 omnigraph/cell_runtime/plan.make_plan()을
scene/cell_runtime.json의 route로 만든다(amr_nav/cell_route.py). Isaac AMR은 CN7_AMR_DRIVE=ros로 빌드한다.
  bring      입고 통로 끝 → 입고 칸 1 차 밑 → 들어 올림('picked') → 입고 통로 → 0° 회전 → 게이트(작업 높이)
             → B 정밀 도킹 → /amr/dock_pose, /amr/work_station, 'docked'
  discharge  B 셀 허가(/wheel_cell/amr_release) → 'undocked' → 이송 높이 → 전방 출차 → 동쪽 복귀 통로
             → 출고 통로 → 출고 칸 1 내려놓기('placed') → 서쪽 통로 → 충전 칸 주차('charging')

주행: 고정 레인 추종(cmd_vel 직접, 구간마다 yaw 고정). Nav2 자유 경로(NavigateToPose + MPPI)는 2026-11-26 시험에서
  레인을 벗어나 차를 135° 돌려 주차 차량에 겹쳤다 → 쓰지 않음.
위치: TF map→base_link(Nav2 AMCL: 지도 + /scan_merged(라이다 두 개) + /odom). 정차점(경로 단계 목표마다, 실제 공장의
  바닥 QR 코드·반사판 자리) station_marker_radius 안에서는 dock_marker_topic(기본 Isaac /ground_truth) 값을 마커 판독으로
  쓰고, 정차할 때마다 그 값으로 AMCL을 다시 맞춘다(/initialpose). pose_topic은 비교 시험용.
B 도킹: 도크 앞 0.7 m(staging)까지 레인 추종 → Nav2 opennav_docking(/dock_robot, 감지 값 /detected_dock_pose) →
  마커로 오차 확인, 하드 한계를 넘으면 fine_dock으로 한 번 더.
리프트: /amr/lift_cmd(Float64, lift_joint m)로 목표를 주고 Isaac이 내는 /amr/lift(String)가 1 mm 안이면 다음 단계.
안전: 단계마다 /amr/safety_field에 구역 세트(full/near/idle/cell). 감속·정지는 Isaac(차량 쪽 안전 스캐너)이 한다.

에러 (멈추고 보고, 자동 복구는 도킹 재시도 한 번만):
  - 정밀 도킹: 목표 0.5 mm·0.001° (2026-12-01 사용자) / 하드 한계 ±5 mm (KUKA KMP 1500 데이터시트) · 0.2° (추정)
  - 시간 제한: 구간마다 (예상 시간 × 3 + 10 s). 넘으면 'timeout'
  - /cell/estop (Bool, latched) true → 즉시 정지 'estop'
  - 취소 → 'canceled', 프로그램 종료(Ctrl+C) → 'interrupted'
이어서 하기: 구간마다 state_file(JSON, amr_nav/state/)에 계획·다음 구간·리프트를 쓴다. 같은 task를 다시 보내면 멈춘 구간부터.
  처음부터: -p reset_state:=true

토픽
  /amr/state (String, latched): picked, docked, undocked, placed, charging, dock_failed
  /amr/dock_pose (PoseStamped, map, latched), /amr/work_station (String JSON, latched)
  amr/status (String JSON, latched, 2 Hz): 관제 cc_gateway용 전체 상태
  표시: /amr/payload, /amr/route, /amr/trail, /amr/lift_joint_states

실행: amr_nav/README.md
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
from geometry_msgs.msg import Point, Point32, Polygon, PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, String
from nav2_msgs.action import DockRobot
from rclpy.action import ActionClient
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from cn7_fleet_msgs.action import AmrTask

from cell_route import REPO, load_route, mission_steps             # noqa: E402  경로는 omnigraph plan.py 하나
from fine_dock import PRE_DIST, FineDock, pre_dock                 # noqa: E402
from geom import relative_pose                                     # noqa: E402
sys.path.insert(0, REPO)
from cn7_common.cell.physical_data import (AMR_ACCELERATION, AMR_LIFT_SPEED,   # noqa: E402  0.25 m/s², 0.05 m/s
                                           AMR_SPEED_X, AMR_SPEED_Y)           # 1.0 / 0.56 m/s (KMP 1500)
from cn7_common.cell.process import AMR_LIFT_ENTRY                 # noqa: E402
from cn7_common.cell.fitment import BODY_LENGTH, BODY_WIDTH        # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_STATE = os.path.join(HERE, 'state', 'amr_state.json')
DEFAULT_CONFIG = os.path.join(REPO, 'scene', 'cell_runtime.json')  # omnigraph/build_cell_graph.py가 씀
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
        # 주행 한계 = Isaac 장면 키프레임(wheel_cell/process.py amr_travel_time)과 같은 사양 값.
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
        self.amr_id = p('amr_id', self.get_namespace().strip('/') or 'amr_01')
        self.state_file = p('state_file', DEFAULT_STATE)
        reset = p('reset_state', False)
        pose_topic = p('pose_topic', '')
        # 경로·리프트 높이: 셀 그래프 빌더가 쓴 설정(scene/cell_runtime.json)의 route
        self.route = load_route(p('config', DEFAULT_CONFIG))
        self.lifts = self.route['lift']
        self.dock_target = (self.route['stops']['B'], 0., 0.)
        self.start = tuple(self.route['start'])
        # 도크 마커 대신(2026-12-01): 도크에서 이 거리 안이면 정밀 도킹 위치를 이 토픽(Isaac /ground_truth)으로
        self.marker = None
        self.marker_radius = p('station_marker_radius', 0.3)   # m, 정차점 마커를 읽는 거리 (추정)
        self.staging = p('dock_staging', 0.7)                   # m, opennav_docking staging_x_offset과 같게
        marker_topic = p('dock_marker_topic', '/ground_truth')
        # 시작할 때 AMCL 초기 위치(route start = 입고 통로 끝). Isaac 시작 자세와 같다
        self.init_pose = self.start if p('set_initial_pose', True) else None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.lift_pub = self.create_publisher(JointState, 'amr/lift_joint_states', 10)
        self.lift_cmd_pub = self.create_publisher(Float64, 'amr/lift_cmd', 10)     # Isaac AMR 리프트 목표
        self.field_pub = self.create_publisher(String, '/amr/safety_field', latched)  # 안전 스캐너 구역 세트
        self.lift_seen = False
        self.create_subscription(String, '/amr/lift', self.on_lift, latched)      # Isaac 리프트 위치
        self.payload_pub = self.create_publisher(MarkerArray, 'amr/payload', latched)
        self.status_pub = self.create_publisher(String, '/amr/state', latched)   # 'docked' 등 한 단어 (wheel_part cell_node)
        self.status_json_pub = self.create_publisher(String, 'amr/status', latched)  # 관제용 전체 상태 JSON, 2 Hz
        self.dock_pose_pub = self.create_publisher(PoseStamped, '/amr/dock_pose', latched)   # 실제로 선 위치
        self.station_pub = self.create_publisher(String, '/amr/work_station', latched)
        self.release = None
        self.create_subscription(String, '/wheel_cell/amr_release', self.on_release, latched)
        self.route_pub = self.create_publisher(MarkerArray, 'amr/route', latched)
        self.trail_pub = self.create_publisher(Path, 'amr/trail', latched)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.trail = Path()
        self.trail.header.frame_id = 'map'
        self.fp_pubs = [self.create_publisher(Polygon, f'{c}/footprint', latched)
                        for c in ('global_costmap', 'local_costmap')]
        self.estop = False
        self.create_subscription(Bool, '/cell/estop', self.on_estop, latched)   # 관제 cc_gateway와 같은 QoS
        self.tf_buf = Buffer()
        TransformListener(self.tf_buf, self)
        self.truth = None
        if pose_topic:
            self.create_subscription(Odometry, pose_topic, lambda m: setattr(self, 'truth', m.pose.pose), 10)
            self.info(f'주행 기준 위치: {pose_topic} (AMCL 아님)')
        if marker_topic:
            self.create_subscription(Odometry, marker_topic, lambda m: setattr(self, 'marker', m.pose.pose), 10)
        # 정차점 마커 자리: 경로 단계 목표 전부(입고·출고 칸, 통로 끝, 게이트, B, 충전 칸)
        self.markers = sorted({(round(st_['target'][0], 3), round(st_['target'][1], 3))
                               for task in ('bring', 'discharge') for st_ in mission_steps(self.route, task)})
        self.detect_pub = self.create_publisher(PoseStamped, 'detected_dock_pose', 10)   # 도크 감지(반사판 역할)
        self.create_timer(0.05, self.publish_dock_detection)
        self.dock_client = ActionClient(self, DockRobot, 'dock_robot', callback_group=ReentrantCallbackGroup())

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
        empty = {'plan_version': PLAN_VERSION, 'next_slot': 1, 'stage': 'idle', 'task': '',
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
        if self.truth is not None:
            return self.truth.position.x, self.truth.position.y, quat_yaw(self.truth.orientation)
        p = self.amcl_pose()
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

    def dock_pose(self):
        return self.pose()

    def relocalize(self):
        """정차점에 섰을 때 마커 판독 값으로 AMCL을 다시 맞춘다(바닥 QR 코드를 읽은 것과 같음)."""
        if self.truth is not None:
            return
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

    def publish_dock_detection(self):
        """B 3 m 안이면 도크의 로봇 기준 자세를 detected_dock_pose로 (도크 반사판을 라이다로 잰 값 역할)."""
        if self.marker is None:
            return
        m = self.marker
        robot = (m.position.x, m.position.y, quat_yaw(m.orientation))
        if math.hypot(robot[0] - self.dock_target[0], robot[1] - self.dock_target[1]) > 3.0:
            return
        x, y, yaw = relative_pose(robot, self.dock_target)
        msg = PoseStamped()
        msg.header.frame_id, msg.header.stamp = 'base_link', self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = x, y
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.detect_pub.publish(msg)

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
        """{ns}/amr/status: 관제 cc_gateway가 robots[].state·mission·리프트·고장을 이 값으로 채운다."""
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

    def set_footprint(self, size):
        hl, hw = size[0] / 2, size[1] / 2
        poly = Polygon(points=[Point32(x=x, y=y) for x, y in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))])
        for pub in self.fp_pubs:
            pub.publish(poly)
        self.info(f'footprint {size[0]:.2f} x {size[1]:.2f} m')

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
        if self.deadline and self.now() > self.deadline:
            raise Abort('timeout', f'시간 제한 초과 ({self.step_info[0]})')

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
    def move_lift(self, target):
        """Isaac AMR에 리프트 목표를 주고(/amr/lift_cmd), 보고된 높이(/amr/lift)가 1 mm 안에 들 때까지 기다린다."""
        self.info(f'리프트 {self.lift:.3f} → {target:.3f} m (lift_joint)')
        self.feedback('lift')
        # 시작 전 대기 한도는 release_timeout: B에서는 Isaac이 설비 인터록(체결 완료·팔 비킴)이 될 때까지 리프트를
        # 움직이지 않는다. 움직이기 시작하면 이동 시간 기준 한도로 바꾼다
        self.deadline = self.now() + self.release_timeout
        was_carrying, sent, start = self.carrying, -1e9, self.lift
        moving = False
        while not (self.lift_seen and abs(target - self.lift) <= 1e-3):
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
        """B 도킹: staging(도크 앞 dock_staging m)까지 레인 추종 → opennav_docking → 마커로 확인.
        한계 안이면 끝, 아니면 아래 fine_dock(mm 맞춤)으로 한 번 더. 반환 (거리 오차 m, yaw 오차 rad)."""
        staging = (target[0] - math.cos(target[2]) * self.staging, target[1] - math.sin(target[2]) * self.staging,
                   target[2])
        x, y, _ = self.pose()
        if math.hypot(x - target[0], y - target[1]) > self.staging + 0.05:
            self.limit_time(self.expected_time(staging, speed))
            self.follow('도킹 staging', staging, speed, self.lane_tol)
            self.relocalize()
        self.feedback('dock')
        self.limit_time(120.0)
        if self.dock_client.wait_for_server(timeout_sec=5.0):
            goal = DockRobot.Goal(use_dock_id=True, dock_id='B', navigate_to_staging_pose=False)
            self.info('   opennav_docking: dock_robot B')
            fut = self.dock_client.send_goal_async(goal)
            while not fut.done():
                self.wait(0.05)
            gh = fut.result()
            if gh is None or not gh.accepted:
                self.warn('   opennav_docking이 goal을 거절 → fine_dock')
            else:
                res = gh.get_result_async()
                while not res.done():
                    self.wait(0.05)
                r = res.result().result
                self.info(f'   opennav_docking 결과: success {r.success}, error_code {r.error_code}, '
                          f'retries {r.num_retries}')
        else:
            self.warn('   docking_server 없음(/dock_robot) → fine_dock')
        self.stop()
        self.wait(0.5)
        x, y, yaw = self.pose()
        d, eyaw = math.hypot(target[0] - x, target[1] - y), wrap(target[2] - yaw)
        if d <= self.dock_goal and abs(eyaw) <= self.dock_goal_yaw:
            self.info(f'   도킹 확인: {1000 * d:.2f} mm, {math.degrees(eyaw):+.3f}° (opennav_docking)')
            self.dock_pose_pub.publish(self.goal(x, y, yaw))    # 'docked'보다 먼저: 셀이 바퀴 위치를 보정
            return d, eyaw
        self.info(f'   opennav_docking 뒤 {1000 * d:.1f} mm, {math.degrees(eyaw):+.2f}° → fine_dock으로 '
                  f'{1000 * self.dock_goal:.1f} mm까지')
        return self.fine_dock(target, speed)

    def fine_dock(self, target, speed):
        """도크 앞에서 멈춘 뒤 fine_dock으로 mm 단위 맞춤. 하드 한계를 넘으면 뒤로 물러나 한 번 더.
        반환 (거리 오차 m, yaw 오차 rad). 두 번 다 넘으면 Abort('dock_failed')."""
        if self.marker is None and not self.truth:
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
            fd = FineDock(self.dock_pose, send, self.now, self.wait, self.info, self.dock_goal, self.dock_goal_yaw)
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

    def do(self, action):
        kind, arg = action.split(':')
        if kind == 'lift':
            self.move_lift(self.lifts[arg])
        elif kind == 'footprint':
            self.set_footprint(CAR_SIZE if arg == 'car' else HANGER_SIZE)
        elif kind == 'report':
            self.report(arg)
        elif kind == 'station':
            self.state['station'] = arg
            self.publish_station(arg)              # /amr/work_station을 /amr/state보다 먼저(셀 그래프 내장 구동과 같음)
            self.report('docked')                  # Isaac: 물리 설비로 교대, 시퀀서: 공정 시작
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

    def wait_for_release(self, station):
        self.stop()
        self.feedback('wait')
        self.deadline = self.now() + self.release_timeout
        key = self.station_key(station)
        self.publish_station(station)
        while True:
            self.check_abort()
            x, y, yaw = self.dock_pose()
            tx, ty, angle = self.dock_target
            if (not self.carrying or math.hypot(x-tx, y-ty) > self.dock_tol
                    or abs(wrap(yaw-angle)) > self.dock_yaw_tol):
                raise Abort('dock_failed', f'{station} 정차 자세 또는 적재 상태 이탈')
            release = self.release or {}
            if (all(release.get(name) == value for name, value in key.items())
                    and all(release.get(flag) is True for flag in RELEASE_FLAGS)):
                return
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
            if g.in_slot not in (0, 1):
                raise Reject('지금은 입고 칸 1번만 (AMR 여러 대·칸 순서는 나중)')
            x, y, _ = self.pose()
            if math.hypot(x - self.start[0], y - self.start[1]) > NEAR_AISLE:
                raise Reject(f'bring은 입고 통로 끝 {NEAR_AISLE} m 안에서만 (지금 {x:.2f}, {y:.2f})')
            st.update(in_slot=1, out_slot=0, station='', cycle_id=uuid4().hex,
                      order_id=g.order_id or 'CN7-001')
            self.release = None
            self.car_pose = (self.route['slot_x'][0], self.route['bay_y'], self.route['yaw']['in'])   # 표시
            return mission_steps(self.route, 'bring'), 0, False
        if st['stage'] != 'docked' or st['station'] != 'B' or not self.carrying:
            raise Reject('discharge는 적재 차량이 B에 도킹했을 때만 허용합니다')
        if g.order_id and g.order_id != st['order_id']:
            raise Reject('출고 요청의 주문 번호가 적재된 주문과 다릅니다')
        if g.out_slot not in (0, 1):
            raise Reject('지금은 출고 칸 1번만')
        st['out_slot'] = 1
        return mission_steps(self.route, 'discharge'), 0, False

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
            self.route_pub.publish(route_markers(self.get_clock().now().to_msg(), plan))
            self.set_footprint(CAR_SIZE if self.carrying else HANGER_SIZE)

            dock = None
            for i in range(start, len(plan)):
                s = plan[i]
                self.step_info = (s['name'], i, len(plan), resumed)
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
                    self.follow(s['name'], target, speed, self.lane_tol)
                    self.relocalize()                  # 정차점 마커로 AMCL을 다시 맞춤
                self.deadline = None
                for a in s['post']:
                    self.do(a)
                self.deadline = None
                st['next'] = i + 1
                self.save_state()

            st.update(stage='docked' if st['task'] == 'bring' else 'idle', plan=[], next=0)
            if st['task'] == 'discharge':
                st.update(task='', in_slot=0, out_slot=0,
                          order_id='', cycle_id='', station='')
            self.save_state()
            self.info(f'작업 끝: {g.task} → stage {st["stage"]}')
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
        self.info('위치 기다림 (TF map→base_link 또는 pose_topic)...')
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
        self.set_footprint(CAR_SIZE if self.carrying else HANGER_SIZE)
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
