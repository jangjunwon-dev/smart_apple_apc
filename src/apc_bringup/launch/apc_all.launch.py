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
ros2 launch apc_bringup apc_all.launch.py amr_mock:=false amr_count:=2   # AMR 2대 (특·상 / 보통·비상품)
  - 로봇마다 /amr_<n>/ 네임스페이스로 Nav2·task_manager·apple_carrier 를 하나씩 실행
    (시작 위치: apc_simulation/amr_fleet.py, 담당 구역·통 앞 위치: apc_amr/config/fleet.yaml)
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

import yaml

from apc_amr.fleet import check_fleet, robot_params, zones_params
from apc_simulation import amr_robot   # AMR 시작 위치 기본값은 여기 한곳에서 관리
from apc_simulation.amr_fleet import fleet
from apc_simulation.nav_maps import map_for_world

# sim.launch.py 로 넘기는 인자: (이름, 기본값, 설명) — 기본값은 sim.launch.py 와 같게 유지
SIM_ARGS = [
    ('world', 'apc_world.sdf', 'worlds/ 안의 월드 파일 이름 또는 절대 경로'),
    ('headless', 'false', 'true 면 GUI 없이 gz sim 서버만 실행'),
    ('spawn_apples', 'true', '사과 주기적 생성/삭제 노드 실행 여부'),
    ('apple_model', 'ycb', '사과 외형: ycb(YCB 3D 스캔 메시) | sphere(단색 구)'),
    ('spawn_amr', 'true', 'AMR 로봇(TurtleBot3 Waffle, 임시) 스폰 + 브리지 실행 여부'),
    ('amr_count', '1', 'AMR 대수 (2 = 로봇별 /amr_<n>/ 네임스페이스, 담당 구역은 apc_amr fleet.yaml)'),
    ('amr_x', amr_robot.DEFAULT_X, 'AMR 시작 x [m] (월드 좌표)'),
    ('amr_y', amr_robot.DEFAULT_Y, 'AMR 시작 y [m] (월드 좌표)'),
    ('amr_yaw', amr_robot.DEFAULT_YAW, 'AMR 시작 방향 [rad] (0 = +x, zone B 쪽)'),
]


def _is_true(context, name: str) -> bool:
    return LaunchConfiguration(name).perform(context).strip().lower() in ('true', '1', 'yes')


TF_REMAPS = [('/tf', 'tf'), ('/tf_static', 'tf_static')]


def _robots(context):
    count = int(LaunchConfiguration('amr_count').perform(context))
    single = tuple(float(LaunchConfiguration(n).perform(context))
                   for n in ('amr_x', 'amr_y', 'amr_yaw'))
    return fleet(count, single)


def _nav2(context):
    """amr_mock:=false 면 🅑 nav2.launch.py(지도·AMCL·Nav2)를 월드에 맞는 지도로 로봇마다 실행."""
    if _is_true(context, 'amr_mock'):
        return []
    if not _is_true(context, 'spawn_amr'):
        return [LogInfo(msg='⚠️ spawn_amr:=false 라 Nav2 를 실행하지 않습니다 (주행할 로봇 없음)')]
    map_yaml = LaunchConfiguration('map').perform(context)
    if not map_yaml:
        maps_dir = os.path.join(get_package_share_directory('apc_simulation'), 'maps')
        map_yaml = map_for_world(LaunchConfiguration('world').perform(context), maps_dir)
    # 같은 이름의 keepout 마스크(maps/<월드>_keepout.yaml)가 있으면 적재 구역 판을 밟지 않게
    keepout = map_yaml[:-len('.yaml')] + '_keepout.yaml' if map_yaml.endswith('.yaml') else ''
    keepout = keepout if keepout and os.path.isfile(keepout) else ''
    robots = _robots(context)
    amr_xyyaw = [LaunchConfiguration(n).perform(context) for n in ('amr_x', 'amr_y', 'amr_yaw')]
    actions = [LogInfo(msg=f'🧭 Nav2 자동 운반: 지도 {map_yaml}, 로봇 {len(robots)}대, '
                           f'keepout {os.path.basename(keepout) if keepout else "없음"}')]
    if amr_xyyaw != [amr_robot.DEFAULT_X, amr_robot.DEFAULT_Y, amr_robot.DEFAULT_YAW]:
        if len(robots) == 1:
            # 1대: AMCL 도 바뀐 시작 위치에서 출발
            actions.append(LogInfo(msg=f'AMR 시작 위치 {amr_xyyaw} 를 AMCL 초기 위치로 사용'))
        else:
            actions.append(LogInfo(msg='⚠️ 로봇 여러 대는 amr_x/amr_y/amr_yaw 를 쓰지 않습니다 '
                                       '(시작 위치: apc_simulation/amr_fleet.py FLEET_POSES)'))
    nav2_launch = os.path.join(get_package_share_directory('apc_amr'), 'launch', 'nav2.launch.py')
    carry = _is_true(context, 'carry_apples')
    fleet_yaml = _fleet_yaml() if len(robots) > 1 else {}
    for r in robots:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch),
            # task_manager_node 는 _task_managers 에서 실행 (mock 전환·로봇별 값을 한곳에서)
            launch_arguments={'map': map_yaml, 'start_task_manager': 'false',
                              'keepout_mask': keepout,
                              'namespace': r.namespace,
                              'initial_x': str(r.x), 'initial_y': str(r.y),
                              'initial_yaw': str(r.yaw),
                              'amcl_saved_pose': (f'/tmp/amcl_saved_pose_{r.name}'
                                                  if r.namespace else '/tmp/amcl_saved_pose'),
                              }.items()))
        if carry:
            # 적재 때 로봇 위에 사과, 하역 때 구역 바닥에 사과 더미 (충돌 없는 시각 연출)
            actions.append(Node(
                package='apc_simulation', executable='apple_carrier', name='apple_carrier',
                namespace=r.namespace or None,
                parameters=[{'use_sim_time': True,
                             'apple_model': LaunchConfiguration('apple_model').perform(context),
                             'robot_id': r.name if len(robots) > 1 else '',
                             'start_xy': [r.x, r.y],
                             **_carrier_fleet_params(fleet_yaml.get(r.name, {}))}],
                remappings=TF_REMAPS,
                output='screen'))
    return actions


def _fleet_yaml() -> dict:
    path = os.path.join(get_package_share_directory('apc_amr'), 'config', 'fleet.yaml')
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)


def _carrier_fleet_params(cfg: dict) -> dict:
    """apple_carrier 에 넘길 로봇별 담당 구역·대기 위치 (fleet.yaml)."""
    out = {}
    if cfg.get('zones'):
        out['zones'] = list(cfg['zones'])
    if cfg.get('pickup_xy'):
        out['pickup_xy'] = [float(v) for v in cfg['pickup_xy']]
    return out


def _task_managers(context):
    """🅑 task_manager_node — 1대면 zones.yaml 그대로, 여러 대면 로봇마다 fleet.yaml 로 덮어씀."""
    amr_share = get_package_share_directory('apc_amr')
    zones = os.path.join(amr_share, 'config', 'zones.yaml')
    amr_mock = _is_true(context, 'amr_mock')
    robots = _robots(context)
    if len(robots) == 1:
        return [Node(package='apc_amr', executable='task_manager_node', name='task_manager_node',
                     parameters=[zones, {'mock': amr_mock, 'use_sim_time': True}],
                     output='screen')]
    with open(zones, encoding='utf-8') as f:
        base = zones_params(yaml.safe_load(f))
    fleet_yaml = _fleet_yaml()
    names = [r.name for r in robots]
    actions = [LogInfo(msg=f'⚠️ fleet.yaml: {p}') for p in check_fleet(fleet_yaml, names)]
    for r in robots:
        params = robot_params(base, fleet_yaml, r.name)
        # 통 앞 줄이 좁아 한 대씩 (apc_amr/bin_row.py, /apc/amr/bin_row)
        # Nav2 가 일시적으로 실패해도 2번까지 다시 시도 (멈춘 로봇이 다른 로봇을 막지 않게)
        params.update({'mock': amr_mock, 'use_sim_time': True, 'bin_row_lock': True,
                       'nav_retries': 2})
        actions.append(Node(package='apc_amr', executable='task_manager_node',
                            name='task_manager_node', namespace=r.namespace or None,
                            parameters=[params], output='screen'))
    return actions


def generate_launch_description():
    sim_launch = os.path.join(
        get_package_share_directory('apc_simulation'), 'launch', 'sim.launch.py')

    vision_mock = ParameterValue(LaunchConfiguration('vision_mock'), value_type=bool)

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
        OpaqueFunction(function=_task_managers),
    ])
