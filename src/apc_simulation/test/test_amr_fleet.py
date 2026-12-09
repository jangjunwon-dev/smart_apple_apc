"""AMR 여러 대 설정 테스트 (ROS 없이 실행)."""
import os
import xml.dom.minidom

import pytest

from apc_simulation.amr_fleet import (
    bridge_entries, fleet, FLEET_POSES, gz_topic, ns_topic, robot_sdf,
)

# TurtleBot3 Waffle model.sdf 에서 토픽·카메라 부분만 옮긴 것 (turtlebot3_simulations main/jazzy 동일)
SAMPLE_SDF = """<?xml version="1.0"?>
<sdf version="1.8"><model name="turtlebot3_waffle">
  <link name="imu_link"><sensor name="tb3_imu" type="imu"><topic>imu</topic></sensor></link>
  <link name="base_scan"><sensor name="hls_lfcd_lds" type="gpu_lidar">
    <topic>scan</topic><gz_frame_id>base_scan</gz_frame_id></sensor></link>
  <link name="camera_rgb_frame">
      <sensor name="camera" type="camera">
        <topic>camera/image_raw</topic>
        <camera name="intel_realsense_r200">
          <camera_info_topic>camera/camera_info</camera_info_topic>
        </camera>
      </sensor>
  </link>
  <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
    <topic>cmd_vel</topic>
    <odom_topic>odom</odom_topic>
    <frame_id>odom</frame_id>
    <child_frame_id>base_footprint</child_frame_id>
    <tf_topic>/tf</tf_topic>
  </plugin>
  <plugin filename="gz-sim-joint-state-publisher-system"
          name="gz::sim::systems::JointStatePublisher">
    <topic>joint_states</topic>
  </plugin>
</model></sdf>
"""


def test_single_robot_keeps_old_names():
    (r,) = fleet(1, (2.0, -1.0, 1.57))
    assert (r.name, r.namespace, r.x, r.y, r.yaw) == ('amr_1', '', 2.0, -1.0, 1.57)
    assert ns_topic(r.namespace, 'cmd_vel') == '/cmd_vel'


def test_two_robots_namespaced_and_apart():
    a, b = fleet(2)
    assert (a.name, a.namespace) == ('amr_1', 'amr_1')
    assert (b.name, b.namespace) == ('amr_2', 'amr_2')
    assert ns_topic(b.namespace, '/cmd_vel') == '/amr_2/cmd_vel'
    # 로봇(반경 약 0.22 m) 둘이 겹치지 않게
    assert ((a.x - b.x) ** 2 + (a.y - b.y) ** 2) ** 0.5 > 0.8


def test_fleet_count_limits():
    with pytest.raises(ValueError):
        fleet(0)
    with pytest.raises(ValueError):
        fleet(len(FLEET_POSES) + 1)


def test_robot_sdf_topics_are_per_robot():
    out = robot_sdf(SAMPLE_SDF, 'amr_2')
    for tag, topic in [('topic', 'cmd_vel'), ('odom_topic', 'odom'), ('tf_topic', 'tf'),
                       ('topic', 'joint_states'), ('topic', 'scan'), ('topic', 'imu')]:
        assert f'<{tag}>{gz_topic("amr_2", topic)}</{tag}>' in out
    # 프레임 이름은 그대로 (TF 는 로봇마다 다른 토픽이라 같은 이름이어도 됨)
    assert '<frame_id>odom</frame_id>' in out
    assert '<child_frame_id>base_footprint</child_frame_id>' in out
    assert 'type="camera"' not in out                 # 쓰지 않는 카메라 제거
    xml.dom.minidom.parseString(out)                  # 여전히 올바른 XML


def test_robot_sdf_keeps_camera_when_asked():
    assert 'type="camera"' in robot_sdf(SAMPLE_SDF, 'amr_1', drop_camera=False)


def test_robot_sdf_missing_tag_is_error():
    with pytest.raises(ValueError, match='cmd_vel'):
        robot_sdf(SAMPLE_SDF.replace('<topic>cmd_vel</topic>', ''), 'amr_1')


def test_real_turtlebot_sdf_if_installed():
    try:
        from apc_simulation import amr_robot
        path = amr_robot.amr_sdf_path()
    except Exception:                                 # turtlebot3_gazebo / ament 없음
        pytest.skip('turtlebot3_gazebo 미설치')
    if not os.path.isfile(path):
        pytest.skip('turtlebot3_gazebo 미설치')
    with open(path, encoding='utf-8') as f:
        out = robot_sdf(f.read(), 'amr_1')
    assert '/model/amr_1/cmd_vel' in out


def test_bridge_entries_prefix_gz_only():
    template = [{'ros_topic_name': 'cmd_vel', 'gz_topic_name': 'cmd_vel',
                 'ros_type_name': 'geometry_msgs/msg/TwistStamped',
                 'gz_type_name': 'gz.msgs.Twist', 'direction': 'ROS_TO_GZ'},
                {'ros_topic_name': 'tf', 'gz_topic_name': '/tf',
                 'ros_type_name': 'tf2_msgs/msg/TFMessage',
                 'gz_type_name': 'gz.msgs.Pose_V', 'direction': 'GZ_TO_ROS'}]
    out = bridge_entries(template, 'amr_1')
    assert [e['gz_topic_name'] for e in out] == ['/model/amr_1/cmd_vel', '/model/amr_1/tf']
    assert [e['ros_topic_name'] for e in out] == ['cmd_vel', 'tf']   # 네임스페이스가 붙도록 상대
    assert template[0]['gz_topic_name'] == 'cmd_vel'                 # 원본은 그대로


def test_bridge_template_matches_sdf_topics():
    """config/amr_bridge.yaml 의 gz 토픽이 robot_sdf 가 바꾸는 토픽과 같아야 브리지가 이어짐."""
    import yaml
    pkg = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    with open(os.path.join(pkg, 'config', 'amr_bridge.yaml'), encoding='utf-8') as f:
        template = yaml.safe_load(f)
    sdf = robot_sdf(SAMPLE_SDF, 'amr_1')
    for e in bridge_entries(template, 'amr_1'):
        assert f'>{e["gz_topic_name"]}<' in sdf, e
