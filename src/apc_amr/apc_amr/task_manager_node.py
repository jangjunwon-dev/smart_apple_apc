"""🅑 AMR 운반 작업 관리 노드.

/apc/apple_grade 를 받아 픽업, 등급별 적재 구역 이동, 하역, 픽업 복귀를 반복한다.

일괄 운반 (zones.yaml batch_size > 1):
- 같은 구역(등급) 사과가 batch_size 개 모이거나 가장 오래된 사과가 batch_timeout_sec 를 넘기면
  그 등급 통 앞(pickup_<구역>_xy/yaw)으로 가서 최대 batch_max 개를 한 번에 싣고 구역에 하역
- 하역 뒤 바로 출발할 묶음이 있으면 그 통으로 곧장 가고, 없으면 대기 위치(pickup_xy)로 복귀
- AmrStatus.current_apple_id 는 묶음의 마지막 사과, queue_length 는 아직 안 실은 작업 수
- batch_size=1(기본) 이고 구역별 픽업 좌표가 없으면 예전과 같이 1개씩 FIFO

여러 대 (apc_all amr_count:=2, config/fleet.yaml):
- zones 파라미터에 든 구역 판정만 받는다 (나머지는 다른 로봇 몫)
- bin_row_lock:=true 면 통 앞 줄을 한 대씩 쓴다 (bin_row.py, /apc/amr/bin_row). 사용권을 못 얻으면
  대기 위치(또는 하역한 구역)에서 기다리고, 통에서 bin_row_release_m 만큼 멀어지면 돌려준다
- Nav2 액션·서비스 이름이 상대 이름이라 /amr_1/task_manager_node 는 /amr_1/navigate_to_pose 를 쓴다
  (네임스페이스 없이 실행하면 예전과 같은 /navigate_to_pose)

- mock:=true  → Nav2 없이 이동 시간을 흉내 내며 상태만 발행
- mock:=false → Nav2 NavigateToPose 액션으로 실제 주행

토픽/메시지 규약: docs/03_architecture.md
"""
from collections import deque
from enum import Enum
from math import cos, isfinite, sin
from time import monotonic

import rclpy
from action_msgs.msg import GoalStatus
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.exceptions import ParameterUninitializedException
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.task import Future

from apc_interfaces.msg import AmrStatus, AppleGrade
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import String

from apc_amr.batching import pick_batch
from apc_amr.bin_row import BinRowLock, HOLD, WANT

DEFAULT_ZONE_BY_GRADE = {
    AppleGrade.GRADE_SPECIAL: 'ZONE_A',
    AppleGrade.GRADE_GOOD: 'ZONE_B',
    AppleGrade.GRADE_NORMAL: 'ZONE_C',
    AppleGrade.GRADE_REJECT: 'ZONE_R',
}
NAV_STATE_QUERY_TIMEOUT_SEC = 2.0


HOME = 'home'                 # 대기 위치(pickup_xy) — 구역별 픽업 좌표가 없으면 픽업 위치이기도 함


class Travel(Enum):
    TO_PICKUP = '픽업 위치 이동'
    TO_ZONE = '적재 구역 이동'
    RETURN_TO_PICKUP = '픽업 위치 복귀'


class TaskManagerNode(Node):

    def __init__(self):
        super().__init__('task_manager_node')
        self.declare_parameter('mock', True)
        self.declare_parameter('robot_id', 'amr_1')
        self.declare_parameter('mock_travel_sec', 5.0)
        self.declare_parameter('pickup_xy', Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('pickup_yaw', 0.0)
        self.declare_parameter('loading_sec', 1.0)
        self.declare_parameter('unloading_sec', 1.0)
        # 일괄 운반 (1 = 1개씩, 예전 동작)
        self.declare_parameter('batch_size', 1)
        self.declare_parameter('batch_max', 0)                # 0 = batch_size 와 같음
        self.declare_parameter('batch_timeout_sec', 60.0)
        # 이 로봇이 맡는 구역 (여러 대일 때 fleet.yaml 에서 나눔, 기본은 전부)
        self.declare_parameter('zones', list(DEFAULT_ZONE_BY_GRADE.values()))
        # 통 앞 줄 한 대씩 (여러 대일 때 apc_all 이 켬). 통에서 이만큼(m) 멀어지면 사용권 반환
        self.declare_parameter('bin_row_lock', False)
        self.declare_parameter('bin_row_release_m', 2.0)
        # Nav2 주행이 실패하면 이 횟수만큼 nav_retry_sec 뒤 같은 목표를 다시 보냄 (그래도 실패면 ERROR)
        # 기본 0 = 예전처럼 첫 실패에 ERROR. 로봇 2대(apc_all)는 2 — Nav2 가 바빠
        # 'timed out waiting'(107) 으로 한 번 실패하는 일이 있었음
        self.declare_parameter('nav_retries', 0)
        self.declare_parameter('nav_retry_sec', 2.0)
        # zones.yaml 에서 덮어씀: zone_<ID>_xy: [x, y], pickup_<ID>_xy/yaw: 그 등급 통 앞 (선택)
        for zone in DEFAULT_ZONE_BY_GRADE.values():
            self.declare_parameter(f'zone_{zone}_xy', Parameter.Type.DOUBLE_ARRAY)
            self.declare_parameter(f'pickup_{zone}_xy', Parameter.Type.DOUBLE_ARRAY)
            self.declare_parameter(f'pickup_{zone}_yaw', float('nan'))
            # 하역 때 설 위치 (구역 판 옆). 없으면 예전처럼 구역 중심(zone_<구역>_xy)으로 들어감
            self.declare_parameter(f'unload_{zone}_xy', Parameter.Type.DOUBLE_ARRAY)
            self.declare_parameter(f'unload_{zone}_yaw', float('nan'))

        self.mock = self.get_parameter('mock').value
        self.robot_id = self.get_parameter('robot_id').value
        self.zones = set(self.get_parameter('zones').value)
        self.queue = deque()
        self.arrived: dict[int, float] = {}   # apple_id → 작업이 들어온 시각 (s)
        self.state = AmrStatus.STATE_IDLE
        self.current = None          # (apple_id, zone_id) — 묶음이면 마지막 사과
        self.load: list[int] = []    # 지금 싣고 있는(실을) 사과 id 들
        self.location = None         # HOME / 구역 id(그 통 앞) / None(이동 중·모름)
        self.travel = None
        self.deadline = self.get_clock().now()
        self.nav_retry_count = 0
        self.nav_retry_at = None       # 다시 보낼 시각 (재시도 대기 중일 때)
        if not self.mock:
            from nav2_msgs.action import NavigateToPose

            self.nav_goal_type = NavigateToPose.Goal
            # 상대 이름: 네임스페이스(/amr_1) 안에서 실행하면 그 로봇의 Nav2 로 간다
            self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
            self.nav_state_client = self.create_client(GetState, 'bt_navigator/get_state')
            self.nav_state_probe = None

        self.sub = self.create_subscription(AppleGrade, '/apc/apple_grade', self._on_grade, 10)
        self.row = None                # BinRowLock (bin_row_lock:=true 일 때)
        self.row_from = None           # 사용권을 쥐고 떠난 통 앞 좌표 (반환 거리 계산용)
        self.row_waiting_logged = False
        if self.get_parameter('bin_row_lock').value:
            self.row = BinRowLock(self.robot_id)
            self.row_pub = self.create_publisher(String, '/apc/amr/bin_row', 10)
            self.create_subscription(String, '/apc/amr/bin_row', self._on_bin_row, 10)
            if not self.mock:
                # 상대 이름: /amr_1/amcl_pose
                self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose',
                                         self._on_pose, 10)
        self.pub = self.create_publisher(AmrStatus, '/apc/amr_status', 10)
        self.timer = self.create_timer(0.5, self._step)
        self.status_timer = self.create_timer(1.0, self._publish_status)

        mode = 'MOCK' if self.mock else 'NAV2'
        self.get_logger().info(
            f'[{mode}] {self.robot_id} 작업 관리 시작 (담당 구역 {sorted(self.zones)})')

    # ------------------------------------------------------------------
    @property
    def at_pickup(self) -> bool:
        """대기 위치(pickup_xy)에 있는지."""
        return self.location == HOME

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_grade(self, msg: AppleGrade):
        zone = msg.zone_id or DEFAULT_ZONE_BY_GRADE.get(msg.grade, 'ZONE_R')
        if zone not in self.zones:           # 다른 로봇 담당
            return
        self.queue.append((msg.apple_id, zone))
        self.arrived[msg.apple_id] = self._now_sec()
        self.get_logger().info(f'작업 추가: apple#{msg.apple_id} → {zone} (대기 {len(self.queue)})')

    # ---- 통 앞 줄 한 대씩 -------------------------------------------------
    def _on_bin_row(self, msg: String) -> None:
        self.row.on_peer(msg.data, self._now_sec())

    def _on_pose(self, msg: PoseWithCovarianceStamped) -> None:
        if self.row is None or self.row.state != HOLD or self.row_from is None:
            return
        if self.travel is not Travel.TO_ZONE:
            return
        p = msg.pose.pose.position
        dx, dy = p.x - self.row_from[0], p.y - self.row_from[1]
        if (dx * dx + dy * dy) ** 0.5 >= self.get_parameter('bin_row_release_m').value:
            self._release_row('통에서 멀어짐')

    def _release_row(self, why: str) -> None:
        if self.row is not None and self.row.state == HOLD:
            self.get_logger().info(f'통 앞 줄 사용권 반환 ({why})')
        if self.row is not None:
            self.row.release()
        self.row_from = None

    def _row_ok(self, zone: str) -> bool:
        """그 구역 통으로 가도 되는지 (사용권이 필요 없거나 얻었으면 True)."""
        if self.row is None or self._pickup_key(zone) == HOME:
            return True
        now = self._now_sec()
        if self.row.try_acquire(now):
            waited = ' (기다린 뒤)' if self.row_waiting_logged else ''
            self.get_logger().info(f'통 앞 줄 사용권 얻음{waited} → {zone} 통으로 출발')
            self.row_waiting_logged = False
            xy = self.get_parameter(f'pickup_{zone}_xy').value
            self.row_from = (xy[0], xy[1])
            return True
        holder = self.row.holder(now)
        if holder and not self.row_waiting_logged:
            self.get_logger().info(f'통 앞 줄을 {holder} 가 쓰는 중 → 기다림')
            self.row_waiting_logged = True
        return False

    def _pickup_key(self, zone: str) -> str:
        """그 구역 사과를 싣는 곳: 구역별 픽업 좌표가 있으면 구역 id, 없으면 HOME."""
        try:
            xy = self.get_parameter(f'pickup_{zone}_xy').value
        except ParameterUninitializedException:      # zones.yaml 에 없음 (선택 파라미터)
            return HOME
        return zone if xy is not None and len(xy) == 2 else HOME

    def _next_batch(self) -> tuple[str, list[int]] | None:
        size = int(self.get_parameter('batch_size').value)
        max_n = int(self.get_parameter('batch_max').value) or size
        return pick_batch(self.queue, self.arrived, self._now_sec(), batch_size=size,
                          timeout_sec=float(self.get_parameter('batch_timeout_sec').value),
                          max_n=max_n)

    def _take_batch(self, zone: str, ids: list[int]) -> None:
        taken = set(ids)
        self.queue = deque(t for t in self.queue if t[0] not in taken)
        for apple_id in ids:
            self.arrived.pop(apple_id, None)
        self.load = list(ids)
        self.current = (ids[-1], zone)
        if len(ids) > 1:
            self.get_logger().info(
                f'일괄 운반: {zone} 사과 {len(ids)}개 {ids} (남은 대기 {len(self.queue)})')

    def _start_batch(self, zone: str, ids: list[int]) -> None:
        self._take_batch(zone, ids)
        if self.location == self._pickup_key(zone):
            self._start_loading()
        else:
            self._start_travel(Travel.TO_PICKUP)

    def _step(self) -> None:
        if self.nav_retry_at is not None and self.get_clock().now() >= self.nav_retry_at:
            self.nav_retry_at = None
            self._send_nav_goal()
        if self.row is not None:
            self.row_pub.publish(String(data=self.row.message))
            if self.state == AmrStatus.STATE_IDLE:
                self._step_idle_with_row()
                return
        if self.state == AmrStatus.STATE_IDLE and self.queue:
            batch = self._next_batch()
            if batch is None:
                return
            if not self.mock and not self._nav_is_ready():
                return
            self._start_batch(*batch)
            return

        if self.get_clock().now() < self.deadline:
            return
        if self.state == AmrStatus.STATE_MOVING and self.mock:
            self._finish_travel()
        elif self.state == AmrStatus.STATE_LOADING:
            if self.mock or self._nav_is_ready():
                self._start_travel(Travel.TO_ZONE)
        elif self.state == AmrStatus.STATE_UNLOADING:
            if self.mock or self._nav_is_ready():
                apple_id, zone_id = self.current
                extra = f' 외 {len(self.load) - 1}개' if len(self.load) > 1 else ''
                self.get_logger().info(f'하역 완료: apple#{apple_id}{extra} @ {zone_id}')
                self.current = None
                self.load = []
                if self.row is not None:
                    # 여러 대: 다음 묶음·사용권은 IDLE 에서 (사용권이 없으면 이 구역에서 기다림)
                    self.location = None
                    self._set_state(AmrStatus.STATE_IDLE)
                    return
                # 바로 실을 묶음이 다른 통에 있으면 대기 위치를 거치지 않고 곧장 그 통으로
                batch = self._next_batch()
                if batch is not None and self._pickup_key(batch[0]) != HOME:
                    self._take_batch(*batch)
                    self._start_travel(Travel.TO_PICKUP)
                else:
                    self._start_travel(Travel.RETURN_TO_PICKUP)

    def _step_idle_with_row(self) -> None:
        """여러 대: 실을 묶음이 있으면 통 앞 줄 사용권을 얻고 출발, 없으면 대기 위치로."""
        batch = self._next_batch() if self.queue else None
        if batch is None:
            if self.row.state == WANT:            # 기다리던 묶음이 없어짐 → 양보
                self.row.release()
            if self.location != HOME and (self.mock or self._nav_is_ready()):
                self._start_travel(Travel.RETURN_TO_PICKUP)   # 하역한 구역에서 대기 위치로
            return
        if not self.mock and not self._nav_is_ready():
            return
        if self.location != self._pickup_key(batch[0]) and not self._row_ok(batch[0]):
            return                                  # 사용권 대기 (지금 있는 곳에서)
        self._start_batch(*batch)

    def _start_loading(self) -> None:
        self._set_deadline('loading_sec', max(1, len(self.load)))
        self._set_state(AmrStatus.STATE_LOADING)

    def _set_deadline(self, parameter_name: str, count: int = 1) -> None:
        """parameter_name 초 × count (싣기·내리기는 사과 개수만큼)."""
        duration_sec = self.get_parameter(parameter_name).value * count
        self.deadline = self.get_clock().now() + Duration(seconds=duration_sec)

    def _start_travel(self, travel: Travel) -> None:
        self.travel = travel
        self.location = None
        self.nav_retry_count = 0
        self.nav_retry_at = None
        if self.mock:
            self._set_deadline('mock_travel_sec')
        self._set_state(AmrStatus.STATE_MOVING)
        if not self.mock:
            self._send_nav_goal()

    def _finish_travel(self) -> None:
        travel = self.travel
        self.travel = None
        if travel is Travel.TO_ZONE:
            self._release_row('적재 구역 도착')
            self._set_deadline('unloading_sec', max(1, len(self.load)))
            self._set_state(AmrStatus.STATE_UNLOADING)
        elif travel is Travel.TO_PICKUP:
            self.location = self._pickup_key(self.current[1])
            self._start_loading()
        else:
            self.location = HOME
            self._set_state(AmrStatus.STATE_IDLE)

    def _nav_is_ready(self) -> bool:
        # 액션 서버는 bt_navigator가 비활성 상태일 때도 발견될 수 있다.
        if self.nav_state_probe is None:
            if self.nav_client.server_is_ready() and self.nav_state_client.service_is_ready():
                try:
                    future = self.nav_state_client.call_async(GetState.Request())
                except RuntimeError as exc:
                    self.get_logger().warning(f'Nav2 활성 상태 요청 실패: {exc}')
                else:
                    self.nav_state_probe = (future, monotonic() + NAV_STATE_QUERY_TIMEOUT_SEC)
            return False

        future, deadline = self.nav_state_probe
        if future.done():
            self.nav_state_probe = None
            try:
                state = future.result().current_state
            except Exception as exc:
                self.get_logger().warning(f'Nav2 활성 상태 응답 확인 실패: {exc}')
                return False
            return state.id == State.PRIMARY_STATE_ACTIVE and self.nav_client.server_is_ready()

        if monotonic() >= deadline:
            self.nav_state_client.remove_pending_request(future)
            self.nav_state_probe = None
        return False

    def _has_xy(self, name: str) -> bool:
        try:
            xy = self.get_parameter(name).value
        except ParameterUninitializedException:
            return False
        return xy is not None and len(xy) == 2 and all(isfinite(v) for v in xy)

    def _send_nav_goal(self) -> None:
        yaw = 0.0
        coordinate_parameter = 'pickup_xy'
        if self.travel is Travel.TO_ZONE:
            zone = self.current[1]
            coordinate_parameter = f'zone_{zone}_xy'
            if self._has_xy(f'unload_{zone}_xy'):
                # 구역 판(keepout) 옆에 서서 내림 — 로봇이 구역 판을 밟지 않게
                coordinate_parameter = f'unload_{zone}_xy'
                unload_yaw = self.get_parameter(f'unload_{zone}_yaw').value
                if isfinite(unload_yaw):
                    yaw = unload_yaw
        else:
            yaw = self.get_parameter('pickup_yaw').value
            if self.travel is Travel.TO_PICKUP and self._pickup_key(self.current[1]) != HOME:
                zone = self.current[1]
                coordinate_parameter = f'pickup_{zone}_xy'
                zone_yaw = self.get_parameter(f'pickup_{zone}_yaw').value
                if isfinite(zone_yaw):
                    yaw = zone_yaw
        xy = self.get_parameter_or(coordinate_parameter).value
        if xy is None or len(xy) != 2 or not all(isfinite(value) for value in xy):
            self._nav_error(f'zones.yaml에 유효한 {coordinate_parameter} 좌표가 없습니다',
                            retry=False)
            return
        goal = self.nav_goal_type()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = xy
        if not isfinite(yaw):
            self._nav_error('zones.yaml에 유효한 pickup_yaw 값이 없습니다', retry=False)
            return
        goal.pose.pose.orientation.z = sin(yaw / 2)
        goal.pose.pose.orientation.w = cos(yaw / 2)
        try:
            goal_future = self.nav_client.send_goal_async(goal)
        except Exception as exc:
            self._nav_error(f'Nav2 목표 전송 실패: {exc}')
            return
        goal_future.add_done_callback(self._on_nav_goal_response)

    def _on_nav_goal_response(self, future: Future) -> None:
        try:
            goal_handle = future.result()
            if not goal_handle.accepted:
                self._nav_error('Nav2 목표 거절')
                return
            result_future = goal_handle.get_result_async()
        except Exception as exc:
            self._nav_error(f'Nav2 목표 응답 처리 실패: {exc}')
            return
        result_future.add_done_callback(self._on_nav_result)

    def _on_nav_result(self, future: Future) -> None:
        try:
            response = future.result()
        except Exception as exc:
            self._nav_error(f'Nav2 결과 수신 실패: {exc}')
            return

        result = response.result
        if response.status != GoalStatus.STATUS_SUCCEEDED or result.error_code != result.NONE:
            self._nav_error(
                f'Nav2 주행 실패 (status={response.status}, '
                f'error_code={result.error_code}): {result.error_msg}'
            )
            return

        self.get_logger().info(f'Nav2 주행 성공: {self.travel.value}')
        self._finish_travel()

    def _nav_error(self, reason: str, retry: bool = True) -> None:
        task = f' (apple#{self.current[0]} → {self.current[1]})' if self.current else ''
        what = self.travel.value if self.travel else '주행'
        limit = int(self.get_parameter('nav_retries').value)
        if retry and self.travel is not None and self.nav_retry_count < limit:
            self.nav_retry_count += 1
            sec = float(self.get_parameter('nav_retry_sec').value)
            self.get_logger().warning(
                f'{what}{task}: {reason} → {sec:.0f}초 뒤 다시 시도 ({self.nav_retry_count}/{limit})')
            self.nav_retry_at = self.get_clock().now() + Duration(seconds=sec)
            return
        self.get_logger().error(f'{what}{task}: {reason}')
        # 운반 중인 작업과 대기 큐를 보존하고 다음 출발을 막는다.
        self._set_state(AmrStatus.STATE_ERROR)
        # 멈춘 로봇이 통 앞 줄 사용권을 쥐고 있으면 다른 로봇까지 영구히 멈춤 (12-08 검증 1회차)
        self._release_row('오류로 정지')

    # ------------------------------------------------------------------
    def _set_state(self, state: int):
        self.state = state
        self._publish_status()

    def _publish_status(self):
        msg = AmrStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.robot_id = self.robot_id
        msg.state = self.state
        msg.current_apple_id = self.current[0] if self.current else 0
        msg.target_zone = self.current[1] if self.current else ''
        msg.queue_length = len(self.queue)
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TaskManagerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        # 종료 신호가 wait set 생성과 겹치면 rclpy가 RuntimeError를 낼 수 있다.
        if rclpy.ok():
            raise
    finally:
        if not node.mock:
            node.nav_client.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
