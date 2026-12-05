"""레일 셀 AMR 위치 추정: 라이다 합치기 + Nav2 map_server + AMCL (2026-12-01).

Isaac이 /clock, /amr_<k>/odom, /amr_<k>/tf(odom→base_link), /amr_<k>/scan_front_left를 낼 때, 시스템 ROS 2 Jazzy 터미널에서:
    ros2 launch services/amr/launch/localization.launch.py [namespace:=amr_1] [map:=services/amr/maps/cell.yaml]
결과: /amr_<k>/tf에 map→odom (AMCL). mission.py(같은 네임스페이스)가 map→base_link로 자기 위치를 읽는다.
AMR마다 네임스페이스 /amr_<k>로 따로 띄운다(2026-12-02, common/amr_topics.py). TF 트리도 AMR마다 /amr_<k>/tf라
프레임 이름(map·odom·base_link)은 그대로 쓴다. 지도는 네임스페이스마다 /amr_<k>/map(기본), 또는 shared_map:=true면
map_server 없이 AMCL만 띄우고 /cell/map 하나를 같이 받는다(AGV 3대, map_server.launch.py, 2026-12-05).
"""
import math
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushROSNamespace
from nav2_common.launch import RewrittenYaml

SHARED_MAP = '/cell/map'      # shared_map:=true일 때 AMCL들이 받는 지도(map_server.launch.py 하나가 낸다)

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BRINGUP = os.path.join(get_package_share_directory('nav2_bringup'), 'launch')
# isaac/build_cell_graph.py LIDARS: (프레임, 위치 m, yaw deg). LaserScan frameId가 프레임 이름이다
LIDARS = [('LidarFL', (.92, .32, .20), 45.), ('LidarRR', (-.92, -.32, .20), -135.)]


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    ns = LaunchConfiguration('namespace')
    tf_remap = [('/tf', 'tf'), ('/tf_static', 'tf_static')]          # TF 트리는 /amr_<k>/tf
    tfs = [Node(package='tf2_ros', executable='static_transform_publisher', name='tf_' + frame.lower(),
                arguments=['--x', str(x), '--y', str(y), '--z', str(z), '--yaw', str(math.radians(yaw)),
                           '--frame-id', 'base_link', '--child-frame-id', frame],
                parameters=[{'use_sim_time': use_sim_time}], remappings=tf_remap)
           for frame, (x, y, z), yaw in LIDARS]
    params = LaunchConfiguration('params_file')
    shared = LaunchConfiguration('shared_map')
    merge = ExecuteProcess(cmd=[sys.executable, os.path.join(HERE, 'scan_merge.py'), '--ros-args',
                                '-r', ['__ns:=/', ns], '-p', 'use_sim_time:=true'], output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='amr_1'),
        DeclareLaunchArgument('map', default_value=os.path.join(HERE, 'maps', 'cell.yaml')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(HERE, 'params', 'nav2_cell.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        GroupAction([PushROSNamespace(ns), *tfs]),
        merge,
        DeclareLaunchArgument('shared_map', default_value='false'),
        # Jazzy localization_launch.py는 namespace를 params root_key에만 쓰고 노드에는 붙이지 않는다 → 여기서 민다
        GroupAction(condition=UnlessCondition(shared), actions=[PushROSNamespace(ns), IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(BRINGUP, 'localization_launch.py')),
            launch_arguments={'map': LaunchConfiguration('map'), 'params_file': LaunchConfiguration('params_file'),
                              'use_sim_time': use_sim_time, 'autostart': 'true', 'namespace': ns}.items(),
        )]),
        # 지도 공유: AMCL과 그 lifecycle manager만(같은 params·TF 이름), 지도는 /cell/map
        GroupAction(condition=IfCondition(shared), actions=[PushROSNamespace(ns),
            Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
                 parameters=[RewrittenYaml(source_file=params, root_key=ns, param_rewrites={}, convert_types=True),
                             {'use_sim_time': use_sim_time}],
                 remappings=tf_remap + [('map', SHARED_MAP)]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_localization', output='screen',
                 parameters=[{'use_sim_time': use_sim_time}, {'autostart': True}, {'node_names': ['amcl']}]),
        ]),
    ])
