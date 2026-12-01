"""레일 셀 이름·명령 계약 — 그래프(omnigraph), 로봇 칸(cell_runtime), 시퀀서(tools)가 함께 쓴다.

순수 파이썬(Isaac·ROS import 없음): 시스템 ROS 2 python으로 도는 시퀀서도 import한다.
메시지는 모두 std_msgs/String.

    /mount_robot/<side>/cmd    "<wheel>:<step>"          예: "FL:pick"
    /mount_robot/<side>/state  "<wheel>:<step>:done" | "<wheel>:<step>:fail:<reason>" | "<wheel>:<step>:busy"
    /fasten_robot/<side>/...   같은 형식, step = tighten | reload
    /rail/<side>/cmd           "<P+|P0>:move"
    /rail/<side>/state         "<pos>:move:done" | "<pos>:move:fail:<reason>" | "<pos>:move:busy"

wheel_mount_sim/ros2_config.py는 장착 단독 ROS 2 실행용이다(/Parking 한 번: 차 B 도킹, 로봇 P+에서 전륜).
"""

WHEELS = ("FL", "FR", "RL", "RR")
FRONT = ("FL", "FR")
REAR = ("RL", "RR")
SIDE_NAMES = ("left", "right")                # 토픽·칸 이름의 쪽 (left = 차 왼쪽 FL·RL)
SIDE_WHEELS = {"left": ("FL", "RL"), "right": ("FR", "RR")}

# 장착 로봇 단계 (cn7_common.mount.mount_control.MountSide 메서드 순서)
MOUNT_STEPS = ("prepare", "wait_tire", "pick", "stage", "transfer", "align", "insert", "release", "home", "judge")
# stage: 집은 타이어를 세워 허브 축 450 mm 바깥에서 기다린다(차가 들어오는 중에도 됨, 차 통과 외형 밖). 캐리지는 그 바퀴 위치.
MOUNT_AT_HUB = ("transfer", "align", "insert", "release")   # 그 바퀴 작업 위치에서만 받는 단계
FASTEN_STEPS = ("tighten", "reload")

# 장착 캐리지 위치: P+ 전륜 장착, P0 타이어 집기·후륜 장착. 체결 캐리지는 별도로 F(전륜)·R(후륜·재장전)를 쓴다.
RAIL_POSITIONS = ("P+", "P0")

ROBOT_KINDS = ("mount", "fasten")


def mount_step_allowed(last_step, last_wheel, wheel, step):
    """장착 단계 순서 검사: 같은 바퀴에서 바로 앞 단계가 done일 때만 다음 단계를 받는다.

    prepare는 바퀴의 처음(처음이거나 앞 바퀴 judge 뒤, 또는 prepare 다시)에만 받는다. 순서가 틀린 명령
    (예: insert 없이 release)은 MountSide 상태가 없어 설비 오류로 멈췄다(2026-11-29, 다른 셀의 명령이 섞였을 때).
    """
    if step not in MOUNT_STEPS:
        return False
    if step == "prepare":
        return last_step in (None, "judge", "prepare")
    prev = MOUNT_STEPS[MOUNT_STEPS.index(step)-1]
    if step == "transfer":                        # stage(허브 바깥 대기)는 건너뛸 수 있다: pick 뒤 바로 transfer도 받는다
        return last_wheel == wheel and last_step in (prev, "pick")
    return last_wheel == wheel and last_step == prev


def robot_topics(kind, side):
    """장착·체결 로봇 칸의 (cmd, state) 토픽 (앞 / 없음, 그래프 노드 topicName 형식)."""
    return f"{kind}_robot/{side}/cmd", f"{kind}_robot/{side}/state"


def rail_topics(side):
    return f"rail/{side}/cmd", f"rail/{side}/state"


def robot_slots():
    """칸 이름 → (cmd, state) 토픽. 장착·체결 좌우 4칸과 레일 좌우 2칸."""
    slots = {f"{kind}_{side}": robot_topics(kind, side) for kind in ROBOT_KINDS for side in SIDE_NAMES}
    slots.update({f"rail_{side}": rail_topics(side) for side in SIDE_NAMES})
    return slots
