"""AMR 로봇 스폰 + 브리지 + robot_state_publisher (sim.launch.py 가 spawn_amr:=true 일 때 include).

로봇 종류·모델 파일은 apc_simulation/amr_robot.py, 여러 대 설정은 amr_fleet.py,
토픽 브리지 목록은 config/amr_bridge.yaml 에 있음.
단독 실행(sim.launch.py spawn_amr:=false 로 월드가 이미 떠 있을 때):
  ros2 launch apc_simulation amr.launch.py amr_x:=1.5 amr_y:=0.0 amr_yaw:=0.0
  ros2 launch apc_simulation amr.launch.py amr_count:=2      # 로봇 2대 (amr_fleet.FLEET_POSES 위치)
  - amr_x, amr_y [m], amr_yaw [rad]: 월드(map) 좌표계 시작 위치 (로봇 1대일 때만)
  ※ 메시 경로(GZ_SIM_RESOURCE_PATH)는 gz sim 시작 전에 필요 → sim.launch.py 가 미리 추가함
토픽 (1대): /cmd_vel(TwistStamped) → 로봇, /odom, /scan, /tf(odom→base_footprint), /joint_states
토픽 (N대): 같은 토픽이 로봇마다 /amr_<n>/ 아래 (/amr_1/cmd_vel, /amr_1/tf ...)
Gazebo 토픽은 로봇마다 /model/amr_<n>/... (모델 SDF 를 고쳐서 스폰 — amr_fleet.robot_sdf)
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from apc_simulation import amr_robot
from apc_simulation.amr_fleet import bridge_entries, fleet, robot_sdf

WORLD_NAME = 'apc_world'
# 네임스페이스 안의 노드가 /tf 대신 /<ns>/tf 를 쓰게 (Nav2 bringup 과 같은 방식, 1대면 그대로 /tf)
TF_REMAPS = [('/tf', 'tf'), ('/tf_static', 'tf_static')]


def _robots(context):
    pkg_sim = get_package_share_directory('apc_simulation')
    count = int(LaunchConfiguration('amr_count').perform(context))
    single = tuple(float(LaunchConfiguration(n).perform(context))
                   for n in ('amr_x', 'amr_y', 'amr_yaw'))
    robots = fleet(count, single)

    with open(amr_robot.amr_urdf_path(), encoding='utf-8') as f:
        robot_description = f.read()
    with open(amr_robot.amr_sdf_path(), encoding='utf-8') as f:
        base_sdf = f.read()
    with open(os.path.join(pkg_sim, 'config', 'amr_bridge.yaml'), encoding='utf-8') as f:
        bridge_template = yaml.safe_load(f)

    out_dir = tempfile.mkdtemp(prefix='apc_amr_')
    actions = [LogInfo(msg=f'🤖 AMR {len(robots)}대: ' + ', '.join(
        f'{r.name}({r.x:+.1f}, {r.y:+.1f})' for r in robots))]
    for r in robots:
        sdf_path = os.path.join(out_dir, f'{r.name}.sdf')
        with open(sdf_path, 'w', encoding='utf-8') as f:
            f.write(robot_sdf(base_sdf, r.name))
        bridge_path = os.path.join(out_dir, f'{r.name}_bridge.yaml')
        with open(bridge_path, 'w', encoding='utf-8') as f:
            yaml.safe_dump(bridge_entries(bridge_template, r.name), f, sort_keys=False)

        actions += [
            Node(
                package='ros_gz_sim',
                executable='create',
                name=f'spawner_{r.name}',
                arguments=[
                    '-world', WORLD_NAME,
                    '-name', r.name,
                    '-file', sdf_path,
                    '-x', str(r.x), '-y', str(r.y), '-z', str(amr_robot.SPAWN_Z),
                    '-Y', str(r.yaw),
                ],
                output='screen',
            ),
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                name='amr_gz_bridge',
                namespace=r.namespace or None,
                parameters=[{'config_file': bridge_path, 'use_sim_time': True}],
                output='screen',
            ),
            # base_footprint → base_link → 센서 프레임 (고정 관절은 tf_static, 바퀴는 joint_states 로 tf)
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                name='robot_state_publisher',
                namespace=r.namespace or None,
                parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
                remappings=TF_REMAPS,
                output='screen',
            ),
        ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('amr_count', default_value='1',
                              description='AMR 대수 (1 = 예전과 같음, 2 = 로봇별 /amr_<n>/ 네임스페이스)'),
        DeclareLaunchArgument('amr_x', default_value=amr_robot.DEFAULT_X,
                              description='AMR 시작 x [m] (월드 좌표, 1대일 때만)'),
        DeclareLaunchArgument('amr_y', default_value=amr_robot.DEFAULT_Y,
                              description='AMR 시작 y [m] (월드 좌표, 1대일 때만)'),
        DeclareLaunchArgument('amr_yaw', default_value=amr_robot.DEFAULT_YAW,
                              description='AMR 시작 방향 [rad] (0 = +x, zone B 쪽, 1대일 때만)'),
        OpaqueFunction(function=_robots),
    ])
