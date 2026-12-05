"""주문 시작 순간이동(2026-12-05): 충전 칸에 선 빈 AGV k를 출발점으로 옮기고 AMCL을 같은 자세로 다시 잡는다.

Isaac 셀이 /amr_<k>/teleport(String JSON {"x","y","yaw"})를 받아 AGV를 옮긴다(빈 운동학 상태일 때만,
isaac/cell_runtime/interlock.can_teleport). 같은 자세를 /amr_<k>/initialpose로 보내고 /amr_<k>/amcl_pose가
POS_TOL·YAW_TOL 안에 들면 성공. rclpy는 send_teleport 안에서만 import한다(pose_close는 순수).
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


def send_teleport(node, k, pose, timeout=5.0, spin=True):
    """AGV k를 pose(x, y, yaw)로 옮기고 AMCL이 잡을 때까지 기다린다. 성공하면 True.
    spin=False: 노드가 다른 실행기에서 이미 돌고 있을 때(주문 관제) — 여기서는 기다리기만 한다."""
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    x, y, yaw = (float(v) for v in pose)
    seen = {}

    def on_amcl(m):
        q = m.pose.pose.orientation
        seen["pose"] = (m.pose.pose.position.x, m.pose.pose.position.y,
                        2. * math.atan2(q.z, q.w))

    amcl_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
    tele_pub = node.create_publisher(String, amr_topic(k, "teleport"), 10)
    init_pub = node.create_publisher(PoseWithCovarianceStamped, amr_topic(k, "initialpose"), 10)
    sub = node.create_subscription(PoseWithCovarianceStamped, amr_topic(k, "amcl_pose"), on_amcl, amcl_qos)
    try:
        sent, t0 = -1e9, time.monotonic()
        while time.monotonic() - t0 < timeout:
            # 연결 전에 보낸 것은 사라질 수 있어 잡힐 때까지 둘 다 다시 보낸다(같은 자세라 여러 번 받아도 같음)
            if time.monotonic() - sent >= RESEND:
                tele_pub.publish(String(data=json.dumps({"x": x, "y": y, "yaw": yaw})))
                m = PoseWithCovarianceStamped()
                m.header.frame_id = "map"            # stamp 0: AMCL이 최신 TF로 받는다(sim time과 벽시계가 달라도)
                m.pose.pose.position.x, m.pose.pose.position.y = x, y
                m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                init_pub.publish(m)
                sent = time.monotonic()
            if "pose" in seen and pose_close(seen["pose"], (x, y, yaw)):
                return True
            if spin:
                rclpy.spin_once(node, timeout_sec=.1)
            else:
                time.sleep(.1)
        return False
    finally:
        node.destroy_subscription(sub)
        node.destroy_publisher(tele_pub)
        node.destroy_publisher(init_pub)
