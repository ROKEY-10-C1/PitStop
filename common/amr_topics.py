"""AMR별 ROS 이름 (2026-12-02, 주문 주도 공정 2단계): AMR k(1~AMR_COUNT)의 토픽·액션은 모두 /amr_<k>/ 아래에 둔다.

셀 공용 토픽(/clock, 로봇·레일, /cell/*, /wheel_cell/*, /tire_inspection/*)은 그대로다.
AMR 안의 이름(NAMES)은 네임스페이스 없이 쓴다: mission·scan_merge·Nav2는 네임스페이스 /amr_<k>에서 상대 이름으로 쓴다.
ROS를 모른다(Isaac 그래프 빌더·collector·시스템 모니터 공용).
"""
import re

AMR_COUNT = 3                       # 셀 AMR 수 = 주문 최대 수 = 충전 칸 수
# AMR 하나가 쓰는 이름 (네임스페이스 /amr_<k> 아래)
NAMES = ("cmd_vel", "odom", "ground_truth", "tf", "tf_static", "scan_front_left", "scan_rear_right", "scan_merged",
         "lift_cmd", "lift", "lift_joint_states", "state", "status", "safety_field", "safety", "feedback",
         "work_station", "dock_pose", "payload", "route", "trail", "initialpose", "amr_task")
_TOPIC = re.compile(r"^/?amr_(\d+)/(.+)$")


def amr_name(k):
    """'amr_<k>': 네임스페이스(앞 / 없이)이자 상태 JSON의 amr 값."""
    k = int(k)
    if not 1 <= k <= AMR_COUNT:
        raise ValueError("AMR 번호는 1~%d: %r" % (AMR_COUNT, k))
    return "amr_%d" % k


def amr_prim(k):
    """Isaac 장면의 AMR prim. AMR 1은 예전 이름 그대로(/World/RosAmr), 2 이상은 /World/RosAmr_<k>."""
    amr_name(k)
    return "/World/RosAmr" if int(k) == 1 else "/World/RosAmr_%d" % int(k)


def parked_prim(k):
    """충전 칸 k에 서 있는 AMR k의 모습(보이기만). 주문이 시작되면 숨고 amr_prim(k)가 출발점에 나타난다(2026-12-03)."""
    amr_name(k)
    return "/World/ParkedAMR_%d" % int(k)


def amr_node(base, k):
    """셀 그래프 노드 이름. AMR 1은 예전 이름 그대로(CmdVel, SafetyPub …), 2 이상은 '<이름>_<k>'."""
    amr_name(k)
    return base if int(k) == 1 else "%s_%d" % (base, int(k))


def split_amr_node(name):
    """'<이름>' 또는 '<이름>_<k>' → (이름, k). 접미사가 없으면 AMR 1."""
    base, sep, tail = name.rpartition("_")
    if sep and tail.isdigit() and 2 <= int(tail) <= AMR_COUNT:
        return base, int(tail)
    return name, 1


def amr_ns(k):
    """'/amr_<k>'"""
    return "/" + amr_name(k)


def amr_topic(k, name):
    """'/amr_<k>/<name>'"""
    return "%s/%s" % (amr_ns(k), name.strip("/"))


def amr_topics(name):
    """AMR 전부의 같은 이름 토픽: ('/amr_1/<name>', …)"""
    return tuple(amr_topic(k, name) for k in range(1, AMR_COUNT + 1))


def split_amr_topic(topic):
    """'/amr_<k>/<name>' → (k, name). AMR 토픽이 아니면 None."""
    m = _TOPIC.match(topic or "")
    if not m or not 1 <= int(m.group(1)) <= AMR_COUNT:
        return None
    return int(m.group(1)), m.group(2)
