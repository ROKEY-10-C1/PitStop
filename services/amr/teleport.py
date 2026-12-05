"""주문 시작 순간이동(2026-12-05): 충전 칸에 선 빈 AGV k를 출발점으로 옮기고 AMCL을 같은 자세로 다시 잡는다.

Isaac 셀이 /amr_<k>/teleport(String JSON {"x","y","yaw"})를 받아 AGV를 옮긴다(빈 운동학 상태일 때만,
isaac/cell_runtime/interlock.can_teleport). 순서(next_action): Isaac odom(/amr_<k>/odom)이 새 자리를 보일 때까지
teleport를 보내고, 그다음에 같은 자세를 /amr_<k>/initialpose로 보내 /amr_<k>/amcl_pose가 POS_TOL·YAW_TOL 안에 들면 성공.
초기 위치를 먼저 보내면 AMCL이 옛 odom으로 map→odom을 잡아 위치가 어긋난다(2026-12-05 spike12: 쉬던 AGV의 odom이
1 s에 한 번이라 0.8 m). rclpy는 send_teleport 안에서만 import한다(pose_close·next_action은 순수).
"""
import json
import math
import os
import sys
import time

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, REPO)

from common.amr_topics import amr_topic  # noqa: E402

POS_TOL = .05                 # m
YAW_TOL = math.radians(1.)    # rad
RESEND = 1.0                  # s: AMCL이 아직 못 잡았으면 initialpose를 다시


def pose_close(a, b, pos_tol=POS_TOL, yaw_tol=YAW_TOL):
    """(x, y, yaw) 두 자세가 허용 오차 안인가."""
    dyaw = math.atan2(math.sin(a[2] - b[2]), math.cos(a[2] - b[2]))
    return math.hypot(a[0] - b[0], a[1] - b[1]) <= pos_tol and abs(dyaw) <= yaw_tol


def next_action(odom, amcl, goal):
    """지금 보낼 것: Isaac이 아직 옛 자리면 "teleport", Isaac은 옮겼고 AMCL이 아직이면 "initialpose", 둘 다 맞으면 "done"."""
    if odom is None or not pose_close(odom, goal):
        return "teleport"
    if amcl is None or not pose_close(amcl, goal):
        return "initialpose"
    return "done"


def send_teleport(node, k, pose, timeout=8.0, spin=True):
    """AGV k를 pose(x, y, yaw)로 옮기고 AMCL이 잡을 때까지 기다린다. 성공하면 True.
    spin=False: 노드가 다른 실행기에서 이미 돌고 있을 때(주문 관제) — 여기서는 기다리기만 한다."""
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    from nav_msgs.msg import Odometry

    x, y, yaw = (float(v) for v in pose)
    seen = {}

    def pose_of(p):
        q = p.orientation
        return (p.position.x, p.position.y, 2. * math.atan2(q.z, q.w))

    def on_amcl(m):
        seen["amcl"] = pose_of(m.pose.pose)

    def on_odom(m):
        seen["odom"] = pose_of(m.pose.pose)               # Isaac odom = 월드 자세(운동학 AGV)

    amcl_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
    tele_pub = node.create_publisher(String, amr_topic(k, "teleport"), 10)
    init_pub = node.create_publisher(PoseWithCovarianceStamped, amr_topic(k, "initialpose"), 10)
    sub = node.create_subscription(PoseWithCovarianceStamped, amr_topic(k, "amcl_pose"), on_amcl, amcl_qos)
    odom_sub = node.create_subscription(Odometry, amr_topic(k, "odom"), on_odom, 10)
    try:
        sent, t0, last = -1e9, time.monotonic(), None
        while time.monotonic() - t0 < timeout:
            action = next_action(seen.get("odom"), seen.get("amcl"), (x, y, yaw))
            if action == "done":
                return True
            # 연결 전에 보낸 것은 사라질 수 있어 다음 단계로 못 가면 RESEND마다 다시 보낸다(같은 자세라 여러 번 받아도 같음)
            if action != last or time.monotonic() - sent >= RESEND:
                if action == "teleport":
                    tele_pub.publish(String(data=json.dumps({"x": x, "y": y, "yaw": yaw})))
                else:
                    m = PoseWithCovarianceStamped()
                    m.header.frame_id = "map"        # stamp 0: AMCL이 최신 TF(이미 새 자리의 odom)로 받는다
                    m.pose.pose.position.x, m.pose.pose.position.y = x, y
                    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                    init_pub.publish(m)
                sent, last = time.monotonic(), action
            if spin:
                rclpy.spin_once(node, timeout_sec=.1)
            else:
                time.sleep(.1)
        return False
    finally:
        node.destroy_subscription(sub)
        node.destroy_subscription(odom_sub)
        node.destroy_publisher(tele_pub)
        node.destroy_publisher(init_pub)
