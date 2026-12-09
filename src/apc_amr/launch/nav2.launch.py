"""기본 APC 월드에서 정적 지도, AMCL, Nav2, AMR 작업 관리 실행.

먼저 `ros2 launch apc_simulation sim.launch.py spawn_apples:=false` 로 월드를 실행한다.
수동 Nav2 목표만 시험하려면 `start_task_manager:=false` 를 넘긴다.
배경 월드는 `map:=<apc_simulation>/maps/apc_world_v2_preview.yaml` 로 지도를 바꾼다
(`apc_bringup/apc_all.launch.py amr_mock:=false` 는 월드에 맞는 지도를 자동으로 넘김).

로봇 여러 대: apc_all 이 로봇마다 `namespace:=amr_1 initial_x:=1.5 initial_y:=0.6` 처럼 한 번씩
include 한다 (Nav2 노드·지도·AMCL 이 /amr_1/ 아래, TF 는 /amr_1/tf). 그때는 start_task_manager:=false
— 네임스페이스 task_manager 는 apc_all 이 fleet.yaml 값으로 띄운다.

AMCL 값은 apc_simulation/maps/README.md 의 실측 조정값 (최대 오차: 기본 월드 25.7→3.8~10 cm,
배경 월드 39.3→14.6 cm). nav2_bringup 기본값은 스캔을 덜 믿고 오도메트리 잡음을 크게 잡는다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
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
            f'{amcl_prefix}.initial_pose.x': LaunchConfiguration('initial_x'),
            f'{amcl_prefix}.initial_pose.y': LaunchConfiguration('initial_y'),
            f'{amcl_prefix}.initial_pose.yaw': LaunchConfiguration('initial_yaw'),
            # 로봇 여러 대가 같은 파일에 쓰면 'Failed to rename pose file' 경고 → 로봇별 파일
            f'{amcl_prefix}.saved_pose_filepath': LaunchConfiguration('amcl_saved_pose'),
            # BT 가 Nav2 서버 응답을 기다리는 시간 (기본 20 ms, 실제 시간). 로봇 2대에서 CPU 가 바빠
            # 'Behavior Tree action client timed out waiting'(107) 로 실패 → 100 ms
            'bt_navigator.ros__parameters.default_server_timeout': '100',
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
        DeclareLaunchArgument('keepout_mask',
                              default_value=os.path.join(sim_share, 'maps',
                                                         'apc_world_keepout.yaml'),
                              description='Nav2 keepout 마스크 yaml — 적재 구역 판을 밟지 않게 '
                                          '(gen_nav2_map.py 가 만든 maps/*_keepout.yaml, '
                                          '빈 값이면 keepout 끔)'),
        DeclareLaunchArgument('namespace', default_value='',
                              description='로봇 네임스페이스 (여러 대일 때 amr_1, amr_2 ...)'),
        DeclareLaunchArgument('amcl_saved_pose', default_value='/tmp/amcl_saved_pose',
                              description='AMCL 위치 저장 파일 (로봇마다 다르게)'),
        DeclareLaunchArgument('initial_x', default_value=amr_robot.DEFAULT_X,
                              description='AMCL 시작 x [m] (= 로봇 스폰 위치)'),
        DeclareLaunchArgument('initial_y', default_value=amr_robot.DEFAULT_Y,
                              description='AMCL 시작 y [m]'),
        DeclareLaunchArgument('initial_yaw', default_value=amr_robot.DEFAULT_YAW,
                              description='AMCL 시작 방향 [rad]'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_share, 'launch', 'bringup_launch.py')),
            launch_arguments={
                'namespace': LaunchConfiguration('namespace'),
                'map': LaunchConfiguration('map'),
                'params_file': nav2_params,
                'use_sim_time': 'true',
                'autostart': 'true',
                # 적재 구역 판(zone_*) 위로 경로를 만들지 않음 (마스크가 있을 때만)
                'use_keepout_zones': PythonExpression(
                    ["'", LaunchConfiguration('keepout_mask'), "' != ''"]),
                'keepout_mask': LaunchConfiguration('keepout_mask'),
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
