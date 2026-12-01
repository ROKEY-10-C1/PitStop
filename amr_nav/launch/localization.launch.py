"""레일 셀 AMR 위치 추정: 라이다 합치기 + Nav2 map_server + AMCL (2026-12-01).

Isaac(CN7_AMR_DRIVE=ros)이 /clock, /odom, TF odom→base_link, /scan_front_left를 낼 때, 시스템 ROS 2 Jazzy 터미널에서:
    ros2 launch amr_nav/launch/localization.launch.py [map:=amr_nav/maps/cell.yaml] [rviz:=true]
결과: TF map→odom (AMCL). mission.py가 map→base_link로 자기 위치를 읽는다.
"""
import math
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BRINGUP = os.path.join(get_package_share_directory('nav2_bringup'), 'launch')
# omnigraph/build_cell_graph.py LIDARS: (프레임, 위치 m, yaw deg). LaserScan frameId가 프레임 이름이다
LIDARS = [('LidarFL', (.92, .32, .20), 45.), ('LidarRR', (-.92, -.32, .20), -135.)]


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    tfs = [Node(package='tf2_ros', executable='static_transform_publisher', name='tf_' + frame.lower(),
                arguments=['--x', str(x), '--y', str(y), '--z', str(z), '--yaw', str(math.radians(yaw)),
                           '--frame-id', 'base_link', '--child-frame-id', frame],
                parameters=[{'use_sim_time': use_sim_time}])
           for frame, (x, y, z), yaw in LIDARS]
    params = LaunchConfiguration('params_file')
    merge = ExecuteProcess(cmd=[sys.executable, os.path.join(HERE, 'scan_merge.py'), '--ros-args',
                                '-p', 'use_sim_time:=true'], output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(HERE, 'maps', 'cell.yaml')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(HERE, 'params', 'nav2_cell.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        *tfs,
        merge,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(BRINGUP, 'localization_launch.py')),
            launch_arguments={'map': LaunchConfiguration('map'), 'params_file': LaunchConfiguration('params_file'),
                              'use_sim_time': use_sim_time, 'autostart': 'true'}.items(),
        ),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', os.path.join(HERE, 'rviz', 'nav2.rviz')],
             parameters=[{'use_sim_time': use_sim_time}], condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
