"""AMR 사과 운반 연출 노드 — 적재하면 로봇 위에 사과, 하역하면 구역에 사과 더미.

실행: apc_all.launch.py amr_mock:=false (run_apc.sh --auto) 에서 자동 실행 (carry_apples:=false 로 끔)
단독: ros2 run apc_simulation apple_carrier

- /apc/apple_grade 의 지름으로 사과 크기를 기억
- /apc/amr_status
    LOADING(1)   → AMR 이 실은 묶음(그 구역 대기 판정 중 앞에서부터 current_apple_id 까지, apple_carry.batch_ids)
                   의 사과만 그 등급 통에서 꺼내고(/apc/sim/bin_take "등급;id,id,..." → 스포너가 삭제하고
                   /apc/sim/bin_taken 으로 크기 알림) 로봇 위에 쟁반 + 같은 수·크기의 사과(amr_load_<id>) 생성,
                   이후 rate Hz 로 로봇 위치를 따라감. 통에 하나도 없으면 판정 사과 1개
    UNLOADING(3) → amr_load 삭제, 실었던 사과 수만큼 구역 더미 자리(pile_<구역>_<n>)에 생성
                   (구역당 12자리, 넘치면 오래된 것 교체)
- 로봇 위치: TF map → base_footprint (Nav2 AMCL 추정, 지도 좌표 = 월드 좌표)
  map 이 없으면 odom → base_footprint + 시작 위치(amr_robot.py)
- 로봇 여러 대 (apc_all amr_count:=2): 로봇마다 하나씩 /amr_<n>/ 네임스페이스로 실행,
  robot_id 가 같은 AmrStatus 만 처리, TF 는 /amr_<n>/tf (launch 에서 remap)
- 모든 모델은 충돌 없음 → 주행·라이다·지도에 영향 없음. 실제 사과(apple_*)는 기존대로 컨베이어 끝에서 수거
"""
from __future__ import annotations

from collections import defaultdict
import math
import os
import signal

from apc_interfaces.msg import AmrStatus, AppleGrade
import rclpy
from rclpy.exceptions import ParameterUninitializedException
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import DeleteEntity, SetEntityPose, SpawnEntity
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

from apc_simulation import amr_robot
from apc_simulation.apple_carry import (
    batch_ids, load_pose, load_sdf, PILE_COLS, PILE_ROWS, pile_apple_sdf, pile_slot,
    radius_from_diameter, ZONE_BY_GRADE,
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
        self.declare_parameter('batch_max', 0)                # 0 = zones.yaml 의 batch_max (없으면 1)
        self.declare_parameter('robot_id', '')                # '' = 모든 AmrStatus (로봇 1대)
        # 로봇 여러 대: 이 로봇이 맡는 구역·대기 위치 (apc_all 이 apc_amr fleet.yaml 값으로 넘김)
        self.declare_parameter('zones', Parameter.Type.STRING_ARRAY)     # 없으면 zones.yaml 전부
        self.declare_parameter('pickup_xy', Parameter.Type.DOUBLE_ARRAY)  # 없으면 zones.yaml
        self.declare_parameter('start_xy', [float(amr_robot.DEFAULT_X),
                                            float(amr_robot.DEFAULT_Y)])   # odom 대체용 시작 위치

        world = self.get_parameter('world_name').value
        self.apple_model = str(self.get_parameter('apple_model').value)
        self.zones, self.pickup, zones_batch = self._load_zones(
            str(self.get_parameter('zones_file').value))
        self.batch_max = int(self.get_parameter('batch_max').value) or zones_batch
        mine = self._optional('zones')
        if mine:
            self.zones = {z: xy for z, xy in self.zones.items() if z in set(mine)}
        pickup = self._optional('pickup_xy')
        if pickup and len(pickup) == 2:
            self.pickup = (float(pickup[0]), float(pickup[1]))
        self.robot_id = str(self.get_parameter('robot_id').value)
        self.start_xy = tuple(float(v) for v in self.get_parameter('start_xy').value)

        self.spawn_cli = self.create_client(SpawnEntity, f'/world/{world}/create')
        self.remove_cli = self.create_client(DeleteEntity, f'/world/{world}/remove')
        self.pose_cli = self.create_client(SetEntityPose, f'/world/{world}/set_pose')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.radius: dict[int, float] = {}                   # apple_id → 반지름 (최근 200개)
        self.grade: dict[int, int] = {}                      # apple_id → 등급
        self.pending: dict[str, list[int]] = defaultdict(list)   # 구역 → 아직 안 실은 판정 id
        self.status_zone = ''                                # AmrStatus.target_zone (최근)
        self.take_pub = self.create_publisher(String, '/apc/sim/bin_take', 10)
        self.create_subscription(String, '/apc/sim/bin_taken', self._on_taken, 10)
        self.pending_load = None                             # (apple, 등급, 요청 시각) 통 응답 대기
        self.load_radii: list[float] = []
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
        who = f'{self.robot_id} ' if self.robot_id else ''
        self.get_logger().info(
            f'{who}사과 운반 연출 시작 (구역 {sorted(self.zones)}, 픽업 {self.pickup})')

    # ---------- 설정 ----------
    def _load_zones(self, path: str):
        zones = {'ZONE_A': (4.0, 2.0), 'ZONE_B': (4.0, 0.0), 'ZONE_C': (4.0, -2.0),
                 'ZONE_R': (0.0, -3.0)}
        pickup = (1.0, 0.0)
        if not path or not os.path.isfile(path):
            self.get_logger().warning(f'zones.yaml 을 못 찾아 기본 좌표 사용: {path!r}')
            return zones, pickup, 1
        with open(path, encoding='utf-8') as f:
            params = yaml.safe_load(f)['task_manager_node']['ros__parameters']
        for key, value in params.items():
            if key.startswith('zone_') and key.endswith('_xy'):
                zones[key[len('zone_'):-len('_xy')]] = (float(value[0]), float(value[1]))
        if 'pickup_xy' in params:
            pickup = (float(params['pickup_xy'][0]), float(params['pickup_xy'][1]))
        batch = int(params.get('batch_max') or params.get('batch_size') or 1)
        return zones, pickup, batch

    # ---------- 구독 ----------
    def _on_grade(self, msg: AppleGrade) -> None:
        self.radius[msg.apple_id] = radius_from_diameter(msg.diameter_mm)
        self.grade[msg.apple_id] = msg.grade
        zone = msg.zone_id or ZONE_BY_GRADE.get(msg.grade, 'ZONE_R')
        self.pending[zone].append(msg.apple_id)
        if len(self.pending[zone]) > 200:
            del self.pending[zone][:-200]
        if len(self.radius) > 200:
            old = next(iter(self.radius))
            self.radius.pop(old)
            self.grade.pop(old, None)

    def _optional(self, name: str):
        try:
            return self.get_parameter(name).value
        except ParameterUninitializedException:
            return None

    def _on_status(self, msg: AmrStatus) -> None:
        if self.robot_id and msg.robot_id != self.robot_id:   # 다른 로봇 상태
            return
        state, apple = msg.state, msg.current_apple_id
        self.status_zone = msg.target_zone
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
            self.load_name = None
        if apple in self.grade:                               # 묶음 사과만 그 등급 통에서 꺼내 달라고
            grade = int(self.grade[apple])
            zone = self.status_zone or ZONE_BY_GRADE.get(grade, 'ZONE_R')
            ids = batch_ids(self.pending[zone], apple, max(1, self.batch_max))
            self.pending[zone] = [i for i in self.pending[zone] if i not in ids]
            self.pending_load = (apple, grade, self._now())
            self.take_pub.publish(
                String(data=f'{grade};' + ','.join(str(i) for i in ids)))
        else:                                                 # 등급 모름 → 판정 사과 1개만
            self._spawn_load(apple, [])

    def _on_taken(self, msg: String) -> None:
        """'등급;r1,r2,...' — 통에서 꺼낸 사과 크기. 기다리던 적재면 그 수·크기로 로봇 위에 표시."""
        if not self.pending_load:
            return
        apple, grade, _ = self.pending_load
        head, _, tail = msg.data.partition(';')
        if head.strip() != str(grade):
            return
        radii = [float(v) for v in tail.split(',') if v.strip()]
        self.pending_load = None
        self._spawn_load(apple, radii)

    def _spawn_load(self, apple: int, radii: list[float]) -> None:
        if not radii:                                         # 통이 비었거나 응답 없음
            radii = [self.radius.get(apple, radius_from_diameter(0))]
        self.load_radii = radii
        pose = self._robot_pose()
        x, y, yaw = load_pose(*pose) if pose else (*self.pickup, 0.0)
        self.load_name = f'amr_load_{apple}'
        self.load_apple = apple
        self._spawn(self.load_name, load_sdf(self.load_name, radii, self.apple_model), x, y, yaw)
        self.get_logger().info(f'적재 연출: 사과 {len(radii)}개를 로봇 위에 (사과 #{apple})')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _follow(self) -> None:
        if self.pending_load and self._now() - self.pending_load[2] > 1.5:   # 스포너 응답 없음
            apple = self.pending_load[0]
            self.pending_load = None
            self._spawn_load(apple, [])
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
        if self.pending_load:                                 # 응답 전에 하역 → 판정 사과 1개로
            self.pending_load = None
            self.load_radii = []
        radii = self.load_radii or [self.radius.get(apple, radius_from_diameter(0))]
        self.load_radii = []
        if self.load_name:
            self._remove(self.load_name)
            self.load_name = None
        if zone not in self.zones:
            self.get_logger().warning(f'알 수 없는 구역 {zone!r} — 더미 연출 건너뜀')
            return
        for r in radii:
            n = self.pile_count[zone]
            self.pile_count[zone] += 1
            slot_key = f'{zone}_{n % (PILE_COLS * PILE_ROWS)}'
            old = self.pile_names.pop(slot_key, None)
            if old:                                           # 자리가 다 차면 오래된 사과 교체
                self._remove(old)
            x, y, _ = pile_slot(self.zones[zone], self.pickup, n)
            name = f'pile_{zone.removeprefix("ZONE_")}_{n:03d}'
            self.pile_names[slot_key] = name
            self._spawn(name, pile_apple_sdf(name, r, self.apple_model, n * 2.4), x, y, 0.0)
        self.get_logger().info(
            f'하역 연출: 사과 {len(radii)}개 → {zone} 더미 (누적 {self.pile_count[zone]}개)')

    # ---------- 공통 ----------
    def _robot_pose(self) -> tuple[float, float, float] | None:
        base = self.get_parameter('base_frame').value
        for frame, offset in ((self.get_parameter('map_frame').value, (0.0, 0.0)),
                              (self.get_parameter('odom_frame').value, self.start_xy)):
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
