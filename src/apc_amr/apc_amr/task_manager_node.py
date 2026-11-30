"""🅑 AMR 운반 작업 관리 노드.

/apc/apple_grade 를 받아 등급별 적재 구역(zones.yaml)을 배정하고 운반 작업 큐를 관리한다.

- mock:=true  → Nav2 없이 이동 시간을 흉내 내며 상태만 발행
- mock:=false → Nav2 NavigateToPose 액션으로 실제 주행

토픽/메시지 규약: docs/03_architecture.md
"""
from collections import deque
from math import isfinite
from time import monotonic

import rclpy
from action_msgs.msg import GoalStatus
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.task import Future

from apc_interfaces.msg import AmrStatus, AppleGrade

DEFAULT_ZONE_BY_GRADE = {
    AppleGrade.GRADE_SPECIAL: 'ZONE_A',
    AppleGrade.GRADE_GOOD: 'ZONE_B',
    AppleGrade.GRADE_NORMAL: 'ZONE_C',
    AppleGrade.GRADE_REJECT: 'ZONE_R',
}
NAV_STATE_QUERY_TIMEOUT_SEC = 2.0


class TaskManagerNode(Node):

    def __init__(self):
        super().__init__('task_manager_node')
        self.declare_parameter('mock', True)
        self.declare_parameter('robot_id', 'amr_1')
        self.declare_parameter('mock_travel_sec', 5.0)
        # zones.yaml 에서 덮어씀: zone_<ID>_xy: [x, y]
        for zone in DEFAULT_ZONE_BY_GRADE.values():
            self.declare_parameter(f'zone_{zone}_xy', Parameter.Type.DOUBLE_ARRAY)

        self.mock = self.get_parameter('mock').value
        self.robot_id = self.get_parameter('robot_id').value
        self.queue = deque()
        self.state = AmrStatus.STATE_IDLE
        self.current = None          # (apple_id, zone_id)
        self.remaining_sec = 0.0
        if not self.mock:
            from nav2_msgs.action import NavigateToPose

            self.nav_goal_type = NavigateToPose.Goal
            self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
            self.nav_state_client = self.create_client(GetState, '/bt_navigator/get_state')
            self.nav_state_probe = None

        self.sub = self.create_subscription(AppleGrade, '/apc/apple_grade', self._on_grade, 10)
        self.pub = self.create_publisher(AmrStatus, '/apc/amr_status', 10)
        self.tick = 0.5
        self.timer = self.create_timer(self.tick, self._step)
        self.status_timer = self.create_timer(1.0, self._publish_status)

        mode = 'MOCK' if self.mock else 'NAV2'
        self.get_logger().info(f'[{mode}] {self.robot_id} 작업 관리 시작')

    # ------------------------------------------------------------------
    def _on_grade(self, msg: AppleGrade):
        zone = msg.zone_id or DEFAULT_ZONE_BY_GRADE.get(msg.grade, 'ZONE_R')
        self.queue.append((msg.apple_id, zone))
        self.get_logger().info(f'작업 추가: apple#{msg.apple_id} → {zone} (대기 {len(self.queue)})')

    def _step(self):
        if self.state == AmrStatus.STATE_IDLE and self.queue:
            if not self.mock and not self._nav_is_ready():
                return
            self.current = self.queue.popleft()
            self._set_state(AmrStatus.STATE_MOVING)
            if self.mock:
                self.remaining_sec = float(self.get_parameter('mock_travel_sec').value)
            else:
                self._send_nav_goal(self.current[1])
            return

        if self.mock and self.state == AmrStatus.STATE_MOVING:
            self.remaining_sec -= self.tick
            if self.remaining_sec <= 0.0:
                self._set_state(AmrStatus.STATE_UNLOADING)
        elif self.state == AmrStatus.STATE_UNLOADING:
            self.get_logger().info(f'하역 완료: apple#{self.current[0]} @ {self.current[1]}')
            self.current = None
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

    def _send_nav_goal(self, zone_id: str) -> None:
        xy = self.get_parameter_or(f'zone_{zone_id}_xy').value
        if xy is None or len(xy) != 2 or not all(isfinite(value) for value in xy):
            self._nav_error('zones.yaml에 유효한 구역 좌표가 없습니다')
            return
        goal = self.nav_goal_type()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = xy
        goal.pose.pose.orientation.w = 1.0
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

        self.get_logger().info(f'Nav2 주행 성공: apple#{self.current[0]} → {self.current[1]}')
        self._set_state(AmrStatus.STATE_UNLOADING)

    def _nav_error(self, reason: str) -> None:
        apple_id, zone_id = self.current
        self.get_logger().error(f'apple#{apple_id} → {zone_id}: {reason}')
        # 실패 작업과 대기 큐를 보존하고 다음 작업 출발을 막는다.
        self._set_state(AmrStatus.STATE_ERROR)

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
