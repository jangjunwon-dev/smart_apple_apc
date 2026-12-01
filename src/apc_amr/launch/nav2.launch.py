"""기본 APC 월드에서 정적 지도, AMCL, Nav2, AMR 작업 관리 실행.

먼저 `ros2 launch apc_simulation sim.launch.py spawn_apples:=false` 로 월드를 실행한다.
수동 Nav2 목표만 시험하려면 `start_task_manager:=false` 를 넘긴다.
배경 월드는 `map:=<apc_simulation>/maps/apc_world_v2_preview.yaml` 로 지도를 바꾼다
(`apc_bringup/apc_all.launch.py amr_mock:=false` 는 월드에 맞는 지도를 자동으로 넘김).

AMCL 값은 apc_simulation/maps/README.md 의 실측 조정값 (최대 오차: 기본 월드 25.7→3.8~10 cm,
배경 월드 39.3→14.6 cm). nav2_bringup 기본값은 스캔을 덜 믿고 오도메트리 잡음을 크게 잡는다.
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
    amcl_tuned = {
        **{f'{amcl_prefix}.alpha{i}': '0.05' for i in range(1, 5)},
        f'{amcl_prefix}.z_hit': '0.9',
        f'{amcl_prefix}.z_rand': '0.1',
        f'{amcl_prefix}.sigma_hit': '0.05',
        f'{amcl_prefix}.max_beams': '180',
        f'{amcl_prefix}.laser_max_range': '3.5',
        f'{amcl_prefix}.update_min_d': '0.1',
        f'{amcl_prefix}.update_min_a': '0.1',
    }
    nav2_params = RewrittenYaml(
        source_file=os.path.join(nav2_share, 'params', 'nav2_params.yaml'),
        param_rewrites={
            f'{amcl_prefix}.set_initial_pose': 'true',
            f'{amcl_prefix}.initial_pose.x': amr_robot.DEFAULT_X,
            f'{amcl_prefix}.initial_pose.y': amr_robot.DEFAULT_Y,
            f'{amcl_prefix}.initial_pose.yaw': amr_robot.DEFAULT_YAW,
            **amcl_tuned,
            # 픽업 지점 근처의 짧은 이동도 진행으로 판정한다.
            'controller_server.ros__parameters.progress_checker.required_movement_radius':
                '0.15',
        },
        convert_types=True,
    )

    return LaunchDescription([
        DeclareLaunchArgument('start_task_manager', default_value='true',
                              description='AMR 등급 메시지 구독 및 운반 작업 관리 실행'),
        DeclareLaunchArgument('map',
                              default_value=os.path.join(sim_share, 'maps', 'apc_world.yaml'),
                              description='Nav2 지도 yaml (월드와 같은 이름의 maps/*.yaml)'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_share, 'launch', 'bringup_launch.py')),
            launch_arguments={
                'map': LaunchConfiguration('map'),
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
