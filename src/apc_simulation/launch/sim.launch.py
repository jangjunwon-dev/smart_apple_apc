"""Gazebo Jetty 에서 apc_world 실행 + 브리지 + 사과 스포너 + 등급 레인 분류(lane_sorter).

ros2 launch apc_simulation sim.launch.py               # 사과 스폰 포함
ros2 launch apc_simulation sim.launch.py spawn_apples:=false
ros2 launch apc_simulation sim.launch.py headless:=true   # Gazebo 창 없이
ros2 launch apc_simulation sim.launch.py world:=apc_world_v2_preview.sdf   # 미리보기 월드
ros2 launch apc_simulation sim.launch.py apple_model:=sphere   # 단색 구 외형 (기본은 ycb)
ros2 launch apc_simulation sim.launch.py spawn_amr:=false      # AMR 로봇 없이
ros2 launch apc_simulation sim.launch.py amr_x:=1.0 amr_y:=-1.0 amr_yaw:=1.57   # AMR 시작 위치
ros2 launch apc_simulation sim.launch.py amr_count:=2      # AMR 2대 (/amr_1/..., /amr_2/...)
  - world: worlds/ 안의 파일 이름 또는 절대 경로 (기본 apc_world.sdf)
  - spawn_amr: AMR(TurtleBot3 Waffle, 임시) 스폰 + /cmd_vel·/odom·/scan·/tf 브리지 (launch/amr.launch.py)
  - amr_x, amr_y, amr_yaw: AMR 시작 위치 [m, rad] (기본 1.5, 0.0, 0.0 — apc_simulation/amr_robot.py)
  - headless: true 면 GUI 없이 서버만 실행 (센서 렌더링은 유지)
  - apple_model: ycb(YCB 013_apple 메시, 기본) / sphere(단색 구) — 스포너 파라미터로 전달
  - models/ 폴더를 GZ_SIM_RESOURCE_PATH 에 추가 → 월드에서 model://<모델이름> 사용 (오프라인 가능)
  ※ 브리지·스포너는 world 이름 'apc_world' 기준 → 다른 월드도 <world name="apc_world"> 유지
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from apc_simulation import amr_robot
from apc_simulation.sort_lanes import gate_topic, lane_belt_topic, LANES

WORLD_NAME = 'apc_world'


def _gz_sim(context):
    """world/headless 인자로 gz sim 실행 인자를 만든다."""
    pkg_sim = get_package_share_directory('apc_simulation')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    world = LaunchConfiguration('world').perform(context)
    if not os.path.isabs(world):
        world = os.path.join(pkg_sim, 'worlds', world)
    headless = LaunchConfiguration('headless').perform(context).lower() in ('true', '1')
    gz_args = '-r ' + ('-s --headless-rendering ' if headless else '') + world
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args}.items(),
    )]


def generate_launch_description():
    pkg_sim = get_package_share_directory('apc_simulation')
    spawner_params = os.path.join(pkg_sim, 'config', 'apple_spawner.yaml')

    belt_gz_topic = '/model/conveyor/link/belt/track_cmd_vel'

    # 로컬 모델(model://...) 검색 경로. gz sim 실행(OpaqueFunction)보다 먼저 와야 함
    model_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.join(pkg_sim, 'models'))
    # AMR 메시(model://turtlebot3_common/...) 경로. 서버가 시작할 때 읽으므로 spawn_amr 와 상관없이 추가
    amr_model_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', amr_robot.amr_model_path())

    amr = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_sim, 'launch', 'amr.launch.py')),
        launch_arguments={name: LaunchConfiguration(name)
                          for name in ('amr_count', 'amr_x', 'amr_y', 'amr_yaw')}.items(),
        condition=IfCondition(LaunchConfiguration('spawn_amr')),
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='apc_gz_bridge',
        arguments=[
            '/apc/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            # 컨베이어 벨트 속도 (ROS → Gazebo TrackController)
            f'{belt_gz_topic}@std_msgs/msg/Float64]gz.msgs.Double',
            # 컨베이어 끝 논리 카메라 (Gazebo → ROS): 떨어진 사과 이름 → 삭제 판정
            # (dynamic_pose/info 는 TFMessage 변환 시 모델 이름이 빠져서 사용 불가)
            '/apc/sim/apple_sink@ros_gz_interfaces/msg/LogicalCameraImage'
            '[gz.msgs.LogicalCameraImage',
            # 엔티티 생성/삭제 서비스 (UserCommands 시스템 제공)
            f'/world/{WORLD_NAME}/create@ros_gz_interfaces/srv/SpawnEntity',
            f'/world/{WORLD_NAME}/remove@ros_gz_interfaces/srv/DeleteEntity',
            # 엔티티 위치 옮기기 (apple_carrier: 로봇 위 사과가 로봇을 따라감)
            f'/world/{WORLD_NAME}/set_pose@ros_gz_interfaces/srv/SetEntityPose',
            # 등급 레인 분류 (lane_sorter): 벨트 위 사과 위치 (Gazebo → ROS)
            '/apc/sim/sorter_view@ros_gz_interfaces/msg/LogicalCameraImage'
            '[gz.msgs.LogicalCameraImage',
            # 레인 게이트 높이 명령 (ROS → Gazebo JointPositionController)
            *[f'{gate_topic(ln)}@std_msgs/msg/Float64]gz.msgs.Double' for ln in LANES],
            # 레인 벨트 속도 (ROS → Gazebo TrackController)
            *[f'{lane_belt_topic(ln)}@std_msgs/msg/Float64]gz.msgs.Double' for ln in LANES],
        ],
        remappings=[
            (belt_gz_topic, '/apc/conveyor/cmd_vel'),
        ],
        output='screen',
    )

    spawner = Node(
        package='apc_simulation',
        executable='apple_spawner_node',
        name='apple_spawner',
        parameters=[spawner_params, {'use_sim_time': True, 'world_name': WORLD_NAME,
                                     'apple_model': LaunchConfiguration('apple_model')}],
        condition=IfCondition(LaunchConfiguration('spawn_apples')),
        output='screen',
    )

    # 등급별 4레인 분류: 판정에 맞춰 레인 게이트를 내려 사과를 등급 레인 벨트 → 통으로
    sorter = Node(
        package='apc_simulation',
        executable='lane_sorter',
        name='lane_sorter',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('spawn_apples')),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('spawn_apples', default_value='true',
                              description='사과 주기적 생성/삭제 노드 실행 여부'),
        DeclareLaunchArgument('world', default_value='apc_world.sdf',
                              description='worlds/ 안의 월드 파일 이름 또는 절대 경로'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='true 면 GUI 없이 gz sim 서버만 실행'),
        DeclareLaunchArgument('apple_model', default_value='ycb',
                              description='사과 외형: ycb(YCB 3D 스캔 메시) | sphere(단색 구)'),
        DeclareLaunchArgument('spawn_amr', default_value='true',
                              description='AMR 로봇 스폰 + 브리지 + robot_state_publisher 실행 여부'),
        DeclareLaunchArgument('amr_count', default_value='1',
                              description='AMR 대수 (2 = 로봇별 /amr_<n>/ 네임스페이스, amr_fleet.py)'),
        DeclareLaunchArgument('amr_x', default_value=amr_robot.DEFAULT_X,
                              description='AMR 시작 x [m] (월드 좌표)'),
        DeclareLaunchArgument('amr_y', default_value=amr_robot.DEFAULT_Y,
                              description='AMR 시작 y [m] (월드 좌표)'),
        DeclareLaunchArgument('amr_yaw', default_value=amr_robot.DEFAULT_YAW,
                              description='AMR 시작 방향 [rad] (0 = +x, zone B 쪽)'),
        model_path,
        amr_model_path,
        OpaqueFunction(function=_gz_sim),
        bridge,
        spawner,
        sorter,
        amr,
    ])
