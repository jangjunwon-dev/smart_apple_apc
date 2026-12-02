"""AMR 사과 운반 연출 노드 — 적재하면 로봇 위에 사과, 하역하면 구역에 사과 더미.

실행: apc_all.launch.py amr_mock:=false (run_apc.sh --auto) 에서 자동 실행 (carry_apples:=false 로 끔)
단독: ros2 run apc_simulation apple_carrier

- /apc/apple_grade 의 지름으로 사과 크기를 기억
- /apc/amr_status
    LOADING(1)   → 그 등급 레인 통에서 사과 1개를 빼고(/apc/sim/bin_take → 스포너가 삭제)
                   로봇 위에 쟁반 + 사과(amr_load_<id>) 생성, 이후 rate Hz 로 로봇 위치를 따라감
    UNLOADING(3) → amr_load 삭제, 구역 더미 자리(pile_<구역>_<n>)에 사과 생성 (구역당 12자리, 넘치면 오래된 것 교체)
- 로봇 위치: TF map → base_footprint (Nav2 AMCL 추정, 지도 좌표 = 월드 좌표)
  map 이 없으면 odom → base_footprint + 시작 위치(amr_robot.py)
- 모든 모델은 충돌 없음 → 주행·라이다·지도에 영향 없음. 실제 사과(apple_*)는 기존대로 컨베이어 끝에서 수거
"""
from __future__ import annotations

from collections import defaultdict
import math
import os
import signal

from apc_interfaces.msg import AmrStatus, AppleGrade
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import DeleteEntity, SetEntityPose, SpawnEntity
from std_msgs.msg import Int32
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

from apc_simulation import amr_robot
from apc_simulation.apple_carry import (
    load_pose, load_sdf, PILE_COLS, PILE_ROWS, pile_apple_sdf, pile_slot, radius_from_diameter,
)

LOADING = AmrStatus.STATE_LOADING
UNLOADING = AmrStatus.STATE_UNLOADING


def _yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _default_zones_file() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('apc_amr'), 'config', 'zones.yaml')
    except Exception:          # apc_amr 미설치 (단독 시험)
        return ''


class AppleCarrierNode(Node):
    def __init__(self) -> None:
        super().__init__('apple_carrier')
        self.declare_parameter('world_name', 'apc_world')
        self.declare_parameter('apple_model', 'ycb')
        self.declare_parameter('zones_file', _default_zones_file())
        self.declare_parameter('rate', 10.0)                 # Hz, 로봇 따라가기
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')

        world = self.get_parameter('world_name').value
        self.apple_model = str(self.get_parameter('apple_model').value)
        self.zones, self.pickup = self._load_zones(str(self.get_parameter('zones_file').value))

        self.spawn_cli = self.create_client(SpawnEntity, f'/world/{world}/create')
        self.remove_cli = self.create_client(DeleteEntity, f'/world/{world}/remove')
        self.pose_cli = self.create_client(SetEntityPose, f'/world/{world}/set_pose')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.radius: dict[int, float] = {}                   # apple_id → 반지름 (최근 200개)
        self.grade: dict[int, int] = {}                      # apple_id → 등급
        self.take_pub = self.create_publisher(Int32, '/apc/sim/bin_take', 10)
        self.load_name: str | None = None                    # 로봇 위 모델 이름
        self.load_apple = 0
        self.pose_pending = False
        self.pile_count: dict[str, int] = defaultdict(int)
        self.pile_names: dict[str, str] = {}                 # 자리 키 → 모델 이름 (교체용)
        self.last_state = None
        self.warned_tf = False

        self.create_subscription(AppleGrade, '/apc/apple_grade', self._on_grade, 10)
        self.create_subscription(AmrStatus, '/apc/amr_status', self._on_status, 10)
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self._follow)
        self.get_logger().info(f'사과 운반 연출 시작 (구역 {sorted(self.zones)}, 픽업 {self.pickup})')

    # ---------- 설정 ----------
    def _load_zones(self, path: str):
        zones = {'ZONE_A': (4.0, 2.0), 'ZONE_B': (4.0, 0.0), 'ZONE_C': (4.0, -2.0),
                 'ZONE_R': (0.0, -3.0)}
        pickup = (1.0, 0.0)
        if not path or not os.path.isfile(path):
            self.get_logger().warning(f'zones.yaml 을 못 찾아 기본 좌표 사용: {path!r}')
            return zones, pickup
        with open(path, encoding='utf-8') as f:
            params = yaml.safe_load(f)['task_manager_node']['ros__parameters']
        for key, value in params.items():
            if key.startswith('zone_') and key.endswith('_xy'):
                zones[key[len('zone_'):-len('_xy')]] = (float(value[0]), float(value[1]))
        if 'pickup_xy' in params:
            pickup = (float(params['pickup_xy'][0]), float(params['pickup_xy'][1]))
        return zones, pickup

    # ---------- 구독 ----------
    def _on_grade(self, msg: AppleGrade) -> None:
        self.radius[msg.apple_id] = radius_from_diameter(msg.diameter_mm)
        self.grade[msg.apple_id] = msg.grade
        if len(self.radius) > 200:
            old = next(iter(self.radius))
            self.radius.pop(old)
            self.grade.pop(old, None)

    def _on_status(self, msg: AmrStatus) -> None:
        state, apple = msg.state, msg.current_apple_id
        changed = (state, apple) != self.last_state
        self.last_state = (state, apple)
        if not changed or not apple:
            return
        if state == LOADING:
            self._start_load(apple)
        elif state == UNLOADING:
            self._unload(apple, msg.target_zone)

    # ---------- 적재 ----------
    def _start_load(self, apple: int) -> None:
        if self.load_name:                                    # 하역을 놓친 이전 사과 정리
            self._remove(self.load_name)
        if apple in self.grade:                               # 레인 통에서 1개 꺼냄 (비었으면 무시)
            self.take_pub.publish(Int32(data=int(self.grade[apple])))
        pose = self._robot_pose()
        x, y, yaw = load_pose(*pose) if pose else (*self.pickup, 0.0)
        self.load_name = f'amr_load_{apple}'
        self.load_apple = apple
        r = self.radius.get(apple, radius_from_diameter(0))
        self._spawn(self.load_name, load_sdf(self.load_name, r, self.apple_model), x, y, yaw)
        self.get_logger().info(f'적재 연출: 사과 #{apple} 를 로봇 위에')

    def _follow(self) -> None:
        if not self.load_name or self.pose_pending or not self.pose_cli.service_is_ready():
            return
        pose = self._robot_pose()
        if pose is None:
            return
        x, y, yaw = load_pose(*pose)
        req = SetEntityPose.Request()
        req.entity.name = self.load_name
        req.entity.type = Entity.MODEL
        req.pose.position.x, req.pose.position.y = x, y
        req.pose.orientation.z, req.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.pose_pending = True
        self.pose_cli.call_async(req).add_done_callback(self._on_pose_done)

    def _on_pose_done(self, _future) -> None:
        self.pose_pending = False

    # ---------- 하역 ----------
    def _unload(self, apple: int, zone: str) -> None:
        if self.load_name:
            self._remove(self.load_name)
            self.load_name = None
        if zone not in self.zones:
            self.get_logger().warning(f'알 수 없는 구역 {zone!r} — 더미 연출 건너뜀')
            return
        n = self.pile_count[zone]
        self.pile_count[zone] += 1
        slot_key = f'{zone}_{n % (PILE_COLS * PILE_ROWS)}'
        old = self.pile_names.pop(slot_key, None)
        if old:                                               # 자리가 다 차면 오래된 사과 교체
            self._remove(old)
        x, y, _ = pile_slot(self.zones[zone], self.pickup, n)
        name = f'pile_{zone.removeprefix("ZONE_")}_{n:03d}'
        self.pile_names[slot_key] = name
        r = self.radius.get(apple, radius_from_diameter(0))
        self._spawn(name, pile_apple_sdf(name, r, self.apple_model, n * 2.4), x, y, 0.0)
        self.get_logger().info(f'하역 연출: 사과 #{apple} → {zone} 더미 {n + 1}번째')

    # ---------- 공통 ----------
    def _robot_pose(self) -> tuple[float, float, float] | None:
        base = self.get_parameter('base_frame').value
        for frame, offset in ((self.get_parameter('map_frame').value, (0.0, 0.0)),
                              (self.get_parameter('odom_frame').value,
                               (float(amr_robot.DEFAULT_X), float(amr_robot.DEFAULT_Y)))):
            try:
                t = self.tf_buffer.lookup_transform(frame, base, Time())
            except TransformException:
                continue
            tr = t.transform.translation
            return tr.x + offset[0], tr.y + offset[1], _yaw_from_quat(t.transform.rotation)
        if not self.warned_tf:
            self.get_logger().warning('로봇 위치(TF map/odom → base_footprint)를 아직 못 받음')
            self.warned_tf = True
        return None

    def _spawn(self, name: str, sdf: str, x: float, y: float, yaw: float) -> None:
        if not self.spawn_cli.service_is_ready():
            self.get_logger().warning('create 서비스 미준비 — 연출 건너뜀')
            return
        req = SpawnEntity.Request()
        req.entity_factory.name = name
        req.entity_factory.sdf = sdf
        req.entity_factory.pose.position.x = x
        req.entity_factory.pose.position.y = y
        req.entity_factory.pose.orientation.z = math.sin(yaw / 2)
        req.entity_factory.pose.orientation.w = math.cos(yaw / 2)
        req.entity_factory.relative_to = 'world'
        self.spawn_cli.call_async(req)

    def _remove(self, name: str) -> None:
        if not self.remove_cli.service_is_ready():
            return
        req = DeleteEntity.Request()
        req.entity.name = name
        req.entity.type = Entity.MODEL
        self.remove_cli.call_async(req)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AppleCarrierNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
