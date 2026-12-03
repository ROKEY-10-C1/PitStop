"""인식 PC(이 노트북 10.10.0.4)의 카메라 노드를 한 번에 띄운다(2026-12-02).

    ros_set
    ros2 launch ~/project/cn7-map/cn7_common/vision_service/cameras.launch.py
    ros2 launch ~/project/cn7-map/cn7_common/vision_service/cameras.launch.py judge:=false   # 손목 비전만

- cn7_vision  : 손목 카메라 비전(체결 D455·장착 D405)  run_vision.sh
- tire_judge  : 배출구 타이어 판별(YOLO)                tire_anomaly/inspection/run_judge.sh
각 스크립트가 venv(<저장소>/venvs/judge)와 ROS 설정을 맡는다. 도메인·RMW는 셸 값(102)을 그대로 쓴다.
collector는 pm2(cell-collector)가 상시 띄우므로 여기서 띄우지 않는다.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def generate_launch_description():
    vision = LaunchConfiguration("vision")
    judge = LaunchConfiguration("judge")
    return LaunchDescription([
        DeclareLaunchArgument("vision", default_value="true", description="손목 카메라 비전 노드"),
        DeclareLaunchArgument("judge", default_value="true", description="타이어 판별 노드"),
        ExecuteProcess(name="cn7_vision", cmd=["bash", os.path.join(REPO, "cn7_common/vision_service/run_vision.sh")],
                       output="screen", condition=IfCondition(vision)),
        ExecuteProcess(name="tire_judge", cmd=["bash", os.path.join(REPO, "tire_anomaly/inspection/run_judge.sh")],
                       output="screen", condition=IfCondition(judge)),
    ])
