"""AMR 여러 대 설정 (ROS 의존 없음 — amr.launch.py, apc_all.launch.py 가 사용).

로봇 1대(amr_count:=1, 기본)는 예전과 같이 네임스페이스 없이 /cmd_vel, /odom, /scan, /tf.
로봇 N대는 로봇마다 네임스페이스 /amr_<n>/ 를 쓴다 (/amr_1/cmd_vel, /amr_1/tf, /amr_1/navigate_to_pose ...).
TF 도 로봇마다 따로(/amr_<n>/tf) 라서 프레임 이름(map, odom, base_footprint)은 그대로다.

Gazebo 쪽은 TurtleBot3 모델 SDF 의 토픽(cmd_vel, odom, tf, scan ...)이 고정이라 같은 모델을 두 번 띄우면
두 로봇이 같은 토픽을 공유한다 → robot_sdf() 가 로봇마다 /model/<이름>/... 으로 바꾼 SDF 를 만든다.
로봇 카메라(1920×1080, 30 Hz)는 이 프로젝트에서 쓰지 않아 렌더링 부담만 크므로 같이 뺀다.
"""
from __future__ import annotations

from dataclasses import dataclass
import re


@dataclass(frozen=True)
class AmrSpec:
    name: str          # gz 모델 이름 = AmrStatus.robot_id = apc_amr fleet.yaml 키
    namespace: str     # ROS 네임스페이스 ('' = 없음, 로봇 1대)
    x: float           # 시작 위치 (월드 = map 좌표, m / rad)
    y: float
    yaw: float


# 로봇 2대 이상일 때 시작 위치. 대기 위치(apc_amr fleet.yaml pickup_xy) 와 맞춰 둘 것
# (1.5, ±0.6): 기존 1대 시작 위치(1.5, 0) 양옆, 두 지도(apc_world, 배경 월드) 모두 빈 곳
FLEET_POSES = [
    ('amr_1', 1.5, 0.6, 0.0),
    ('amr_2', 1.5, -0.6, 0.0),
]


def fleet(count: int, single_pose: tuple[float, float, float] = (1.5, 0.0, 0.0)) -> list[AmrSpec]:
    """로봇 count 대의 설정. 1대면 네임스페이스 없이 single_pose 에서 시작."""
    if count < 1:
        raise ValueError(f'amr_count 는 1 이상이어야 합니다: {count}')
    if count == 1:
        return [AmrSpec('amr_1', '', *single_pose)]
    if count > len(FLEET_POSES):
        raise ValueError(f'amr_count 최대 {len(FLEET_POSES)}대 (amr_fleet.FLEET_POSES 에 '
                         f'시작 위치를 추가하세요): {count}')
    return [AmrSpec(name, name, x, y, yaw) for name, x, y, yaw in FLEET_POSES[:count]]


def gz_topic(robot: str, topic: str) -> str:
    """로봇 전용 Gazebo 토픽 이름."""
    return f'/model/{robot}/{topic.lstrip("/")}'


# TurtleBot3 Waffle model.sdf 의 고정 토픽 → 로봇 전용 토픽 (태그, 원래 값 정규식, 토픽)
_TOPIC_TAGS = [
    ('topic', 'cmd_vel', 'cmd_vel'),            # DiffDrive 속도 명령
    ('odom_topic', 'odom', 'odom'),             # DiffDrive 오도메트리
    ('tf_topic', '/?tf', 'tf'),                 # DiffDrive odom → base_footprint
    ('topic', 'joint_states', 'joint_states'),  # JointStatePublisher
    ('topic', 'scan', 'scan'),                  # gpu_lidar
]
_OPTIONAL_TOPIC_TAGS = [
    ('topic', 'imu', 'imu'),                    # IMU (브리지 안 함, 겹치지 않게만)
]
_CAMERA_RE = re.compile(r'\s*<sensor name="camera" type="camera">.*?</sensor>', re.S)


def robot_sdf(sdf: str, robot: str, drop_camera: bool = True) -> str:
    """TurtleBot3 SDF 의 토픽을 /model/<robot>/... 로 바꾸고 (선택) 카메라 센서를 뺀다.

    필요한 토픽 태그가 하나라도 없으면 ValueError (모델 파일이 바뀐 것 → 조용히 겹치지 않게).
    """
    missing = []
    for tags, required in ((_TOPIC_TAGS, True), (_OPTIONAL_TOPIC_TAGS, False)):
        for tag, old, topic in tags:
            pattern = re.compile(rf'<{tag}>\s*{old}\s*</{tag}>')
            sdf, n = pattern.subn(f'<{tag}>{gz_topic(robot, topic)}</{tag}>', sdf)
            if n == 0 and required:
                missing.append(f'<{tag}>{old}</{tag}>')
    if missing:
        raise ValueError('AMR SDF 에서 토픽 태그를 못 찾음 (TurtleBot3 모델이 바뀌었나요?): '
                         + ', '.join(missing))
    if drop_camera:
        sdf = _CAMERA_RE.sub('', sdf)
    return sdf


def bridge_entries(template: list[dict], robot: str) -> list[dict]:
    """config/amr_bridge.yaml 항목의 gz 토픽을 로봇 전용으로. ROS 토픽은 상대 이름 그대로
    (브리지 노드를 로봇 네임스페이스에서 실행 → /amr_1/cmd_vel, 1대면 /cmd_vel)."""
    out = []
    for entry in template:
        e = dict(entry)
        e['gz_topic_name'] = gz_topic(robot, e['gz_topic_name'])
        e['ros_topic_name'] = e['ros_topic_name'].lstrip('/')
        out.append(e)
    return out


def ns_topic(namespace: str, topic: str) -> str:
    """네임스페이스 안의 절대 토픽 이름 ('' 이면 /topic)."""
    topic = topic.lstrip('/')
    return f'/{namespace}/{topic}' if namespace else f'/{topic}'
