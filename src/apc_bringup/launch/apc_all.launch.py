"""전체 실행: Gazebo 월드 + 비전 + AMR.

ros2 launch apc_bringup apc_all.launch.py vision_mock:=false amr_mock:=true
ros2 launch apc_bringup apc_all.launch.py vision_mock:=false amr_mock:=false   # Nav2 자동 운반
ros2 launch apc_bringup apc_all.launch.py amr_mock:=false world:=apc_world_v2_preview.sdf
ros2 launch apc_bringup apc_all.launch.py world:=apc_world_v2_preview.sdf headless:=true
ros2 launch apc_bringup apc_all.launch.py apple_model:=sphere   # 단색 구 외형 (기본은 ycb)
ros2 launch apc_bringup apc_all.launch.py amr_x:=1.0 amr_y:=-1.0   # AMR 시작 위치 변경
  - world, headless, spawn_apples, apple_model, spawn_amr, amr_x/amr_y/amr_yaw 는
    apc_simulation/sim.launch.py 로 그대로 넘김
    (기본값도 sim.launch.py 와 같음 → 인자 없이 실행하면 sim.launch.py 단독 실행과 같은 월드·외형)
  - amr_mock:=false → 🅑 apc_amr/launch/nav2.launch.py (지도·AMCL·Nav2) 를 함께 실행하고
    task_manager_node 가 Nav2 로 실제 주행 (픽업 → 구역 하역 → 픽업 복귀 반복)
    + apple_carrier: 적재하면 로봇 위에 사과, 하역하면 구역에 사과 더미 (carry_apples:=false 로 끔)
    지도는 world 와 같은 이름의 apc_simulation/maps/*.yaml 을 자동 선택 (map:=<yaml> 로 직접 지정 가능)
    ※ AMCL 초기 위치는 amr_robot.py 기본값 (1.5, 0, 0) — amr_x/amr_y/amr_yaw 를 바꾸면 위치 추정이 어긋남
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from apc_simulation import amr_robot   # AMR 시작 위치 기본값은 여기 한곳에서 관리
from apc_simulation.nav_maps import map_for_world

# sim.launch.py 로 넘기는 인자: (이름, 기본값, 설명) — 기본값은 sim.launch.py 와 같게 유지
SIM_ARGS = [
    ('world', 'apc_world.sdf', 'worlds/ 안의 월드 파일 이름 또는 절대 경로'),
    ('headless', 'false', 'true 면 GUI 없이 gz sim 서버만 실행'),
    ('spawn_apples', 'true', '사과 주기적 생성/삭제 노드 실행 여부'),
    ('apple_model', 'ycb', '사과 외형: ycb(YCB 3D 스캔 메시) | sphere(단색 구)'),
    ('spawn_amr', 'true', 'AMR 로봇(TurtleBot3 Waffle, 임시) 스폰 + 브리지 실행 여부'),
    ('amr_x', amr_robot.DEFAULT_X, 'AMR 시작 x [m] (월드 좌표)'),
    ('amr_y', amr_robot.DEFAULT_Y, 'AMR 시작 y [m] (월드 좌표)'),
    ('amr_yaw', amr_robot.DEFAULT_YAW, 'AMR 시작 방향 [rad] (0 = +x, zone B 쪽)'),
]


def _is_true(context, name: str) -> bool:
    return LaunchConfiguration(name).perform(context).strip().lower() in ('true', '1', 'yes')


def _nav2(context):
    """amr_mock:=false 면 🅑 nav2.launch.py(지도·AMCL·Nav2)를 월드에 맞는 지도로 실행."""
    if _is_true(context, 'amr_mock'):
        return []
    if not _is_true(context, 'spawn_amr'):
        return [LogInfo(msg='⚠️ spawn_amr:=false 라 Nav2 를 실행하지 않습니다 (주행할 로봇 없음)')]
    map_yaml = LaunchConfiguration('map').perform(context)
    if not map_yaml:
        maps_dir = os.path.join(get_package_share_directory('apc_simulation'), 'maps')
        map_yaml = map_for_world(LaunchConfiguration('world').perform(context), maps_dir)
    amr_xyyaw = [LaunchConfiguration(n).perform(context) for n in ('amr_x', 'amr_y', 'amr_yaw')]
    actions = [LogInfo(msg=f'🧭 Nav2 자동 운반: 지도 {map_yaml}')]
    if amr_xyyaw != [amr_robot.DEFAULT_X, amr_robot.DEFAULT_Y, amr_robot.DEFAULT_YAW]:
        actions.append(LogInfo(msg='⚠️ AMR 시작 위치를 바꿨지만 AMCL 초기 위치는 '
                                   f'({amr_robot.DEFAULT_X}, {amr_robot.DEFAULT_Y}) 입니다 '
                                   '→ RViz 2D Pose Estimate 로 다시 잡아 주세요'))
    nav2_launch = os.path.join(get_package_share_directory('apc_amr'), 'launch', 'nav2.launch.py')
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_launch),
        # task_manager_node 는 아래에서 한 번만 실행 (mock 전환을 한곳에서)
        launch_arguments={'map': map_yaml, 'start_task_manager': 'false'}.items()))
    if _is_true(context, 'carry_apples'):
        # 적재 때 로봇 위에 사과, 하역 때 구역 바닥에 사과 더미 (충돌 없는 시각 연출)
        actions.append(Node(
            package='apc_simulation', executable='apple_carrier', name='apple_carrier',
            parameters=[{'use_sim_time': True,
                         'apple_model': LaunchConfiguration('apple_model').perform(context)}],
            output='screen'))
    return actions


def generate_launch_description():
    sim_launch = os.path.join(
        get_package_share_directory('apc_simulation'), 'launch', 'sim.launch.py')
    zones = os.path.join(get_package_share_directory('apc_amr'), 'config', 'zones.yaml')

    vision_mock = ParameterValue(LaunchConfiguration('vision_mock'), value_type=bool)
    amr_mock = ParameterValue(LaunchConfiguration('amr_mock'), value_type=bool)

    sim_arg_decls = [DeclareLaunchArgument(name, default_value=default, description=desc)
                     for name, default, desc in SIM_ARGS]
    sim_launch_args = {name: LaunchConfiguration(name) for name, _, _ in SIM_ARGS}

    return LaunchDescription([
        DeclareLaunchArgument('vision_mock', default_value='true'),
        DeclareLaunchArgument('amr_mock', default_value='true',
                              description='false 면 Nav2 로 실제 주행 (nav2.launch.py 함께 실행)'),
        DeclareLaunchArgument('carry_apples', default_value='true',
                              description='amr_mock:=false 일 때 로봇 위 사과·구역 사과 더미 연출'),
        DeclareLaunchArgument('map', default_value='',
                              description='Nav2 지도 yaml (비우면 world 이름으로 maps/ 에서 선택)'),
        *sim_arg_decls,
        IncludeLaunchDescription(PythonLaunchDescriptionSource(sim_launch),
                                 launch_arguments=sim_launch_args.items()),
        OpaqueFunction(function=_nav2),
        Node(package='apc_vision', executable='grader_node', name='grader_node',
             parameters=[{'mock': vision_mock, 'use_sim_time': True}], output='screen'),
        Node(package='apc_amr', executable='task_manager_node', name='task_manager_node',
             parameters=[zones, {'mock': amr_mock, 'use_sim_time': True}], output='screen'),
    ])
