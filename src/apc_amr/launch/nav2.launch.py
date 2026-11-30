"""기본 APC 월드에서 정적 지도, AMCL, Nav2, AMR 작업 관리 실행.

먼저 `ros2 launch apc_simulation sim.launch.py spawn_apples:=false` 로 월드를 실행한다.
수동 Nav2 목표만 시험하려면 `start_task_manager:=false` 를 넘긴다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

from apc_simulation import amr_robot


def generate_launch_description():
    nav2_share = get_package_share_directory('nav2_bringup')
    sim_share = get_package_share_directory('apc_simulation')
    amr_share = get_package_share_directory('apc_amr')

    # 지도 좌표는 월드 좌표와 같으므로 기본 스폰 위치를 AMCL에 그대로 넘긴다.
    amcl_prefix = 'amcl.ros__parameters'
    nav2_params = RewrittenYaml(
        source_file=os.path.join(nav2_share, 'params', 'nav2_params.yaml'),
        param_rewrites={
            f'{amcl_prefix}.set_initial_pose': 'true',
            f'{amcl_prefix}.initial_pose.x': amr_robot.DEFAULT_X,
            f'{amcl_prefix}.initial_pose.y': amr_robot.DEFAULT_Y,
            f'{amcl_prefix}.initial_pose.yaw': amr_robot.DEFAULT_YAW,
            # 픽업 지점 근처의 짧은 이동도 진행으로 판정한다.
            'controller_server.ros__parameters.progress_checker.required_movement_radius':
                '0.15',
        },
        convert_types=True,
    )

    return LaunchDescription([
        DeclareLaunchArgument('start_task_manager', default_value='true',
                              description='AMR 등급 메시지 구독 및 운반 작업 관리 실행'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_share, 'launch', 'bringup_launch.py')),
            launch_arguments={
                'map': os.path.join(sim_share, 'maps', 'apc_world.yaml'),
                'params_file': nav2_params,
                'use_sim_time': 'true',
                'autostart': 'true',
                'use_keepout_zones': 'false',
                'use_speed_zones': 'false',
            }.items(),
        ),
        Node(
            package='apc_amr',
            executable='task_manager_node',
            name='task_manager_node',
            parameters=[
                os.path.join(amr_share, 'config', 'zones.yaml'),
                {'mock': False, 'use_sim_time': True},
            ],
            condition=IfCondition(LaunchConfiguration('start_task_manager')),
            output='screen',
        ),
    ])
