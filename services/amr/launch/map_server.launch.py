"""AGV 여러 대가 같이 쓰는 지도 하나(2026-12-05): /cell/map_server가 /cell/map을 낸다.

AGV마다 localization.launch.py shared_map:=true로 AMCL만 띄우면 각 AMCL이 /cell/map을 받는다(같은 지도를 AGV 수만큼
올리지 않는다).
    ros2 launch services/amr/launch/map_server.launch.py [map:=services/amr/maps/cell.yaml]
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    params = RewrittenYaml(source_file=LaunchConfiguration('params_file'), root_key='cell', param_rewrites={},
                           convert_types=True)
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(HERE, 'maps', 'cell.yaml')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(HERE, 'params', 'nav2_cell.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='nav2_map_server', executable='map_server', name='map_server', namespace='cell', output='screen',
             parameters=[params, {'yaml_filename': LaunchConfiguration('map'), 'use_sim_time': use_sim_time}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_map',
             namespace='cell', output='screen',
             parameters=[{'use_sim_time': use_sim_time}, {'autostart': True}, {'node_names': ['map_server']}]),
    ])
