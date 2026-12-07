"""판정 결과·AMR 상태를 한국어로 보여 주는 모니터 노드.

실행 (시뮬 실행 중, 새 터미널):
  ros2 run apc_simulation grade_monitor
  ros2 run apc_simulation grade_monitor --ros-args -p show_amr:=false   # 판정만

출력 예:
  [판정] 사과 #91   특     지름  89.3 mm  신뢰도  76%  → 구역 A   (시뮬 68.8초)
  [분류] 사과 #91 → 특 레인
  [AMR] amr_1  이동 중  사과 #91 → 구역 A  대기 작업 0개
  [운반 완료] 사과 #91 → 구역 A  (누적 4개)
  [누적] 총 12개: 특 3 / 상 4 / 보통 3 / 비상품 2      (사과 5개마다)

`ros2 topic echo /apc/apple_grade` 와 같은 내용을 사람이 읽기 쉽게 바꾼 것 (토픽은 구독만 함).
"""
import signal

from apc_interfaces.msg import AmrStatus, AppleGrade
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from apc_simulation.monitor_format import (
    DeliveryTracker, format_amr, format_grade, format_sorted, GradeTally, taken_count,
    taken_grade,
)

# 등급 → 구역 (task_manager 기본값과 같음): 통에서 꺼낸 개수를 그 구역을 싣는 로봇에 붙임
ZONE_BY_GRADE = {0: 'ZONE_A', 1: 'ZONE_B', 2: 'ZONE_C', 3: 'ZONE_R'}


class GradeMonitorNode(Node):
    def __init__(self) -> None:
        super().__init__('grade_monitor')
        self.declare_parameter('show_amr', True)
        self.declare_parameter('summary_every', 5)      # 사과 N개마다 누적 요약 (0 = 안 함)
        self.summary_every = int(self.get_parameter('summary_every').value)
        self.tally = GradeTally()
        self.last_amr: dict[str, str] = {}                 # 로봇 → 마지막 출력 줄
        self.delivery = DeliveryTracker()
        self.create_subscription(AppleGrade, '/apc/apple_grade', self._on_grade, 10)
        self.create_subscription(String, '/apc/sim/sorted', self._on_sorted, 10)
        self.create_subscription(String, '/apc/sim/bin_taken', self._on_taken, 10)
        self.load_count: dict[str, int] = {}               # 구역 → 최근 적재 개수 (일괄 운반)
        self.last_state: dict[str, int] = {}               # 로봇 → 마지막 상태
        if bool(self.get_parameter('show_amr').value):
            self.create_subscription(AmrStatus, '/apc/amr_status', self._on_amr, 10)
        print('사과 판정 결과를 기다리는 중... (Ctrl+C 로 종료)', flush=True)

    def _on_taken(self, msg: String) -> None:
        n = taken_count(msg.data)
        zone = ZONE_BY_GRADE.get(taken_grade(msg.data), '')
        self.load_count[zone] = max(1, n)
        if n > 1:
            print(f'[적재] 등급 통에서 사과 {n}개를 한 번에 실음', flush=True)

    def _on_sorted(self, msg: String) -> None:
        line = format_sorted(msg.data)
        if line:
            print(line, flush=True)

    def _on_grade(self, msg: AppleGrade) -> None:
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        print(format_grade(msg.apple_id, msg.grade, msg.diameter_mm, msg.confidence,
                           msg.defect_ratio, msg.zone_id, stamp), flush=True)
        self.tally.add(msg.grade)
        total = sum(self.tally.counts.values())
        if self.summary_every > 0 and total % self.summary_every == 0:
            print(self.tally.summary(), flush=True)

    def _on_amr(self, msg: AmrStatus) -> None:
        robot = msg.robot_id
        line = format_amr(robot, msg.state, msg.current_apple_id, msg.target_zone,
                          msg.queue_length)
        if msg.state == 1 and self.last_state.get(robot) != 1:   # 새 적재 → 개수는 bin_taken 으로
            self.load_count[msg.target_zone] = 1
        self.last_state[robot] = msg.state
        done = self.delivery.update(msg.state, msg.current_apple_id, msg.target_zone,
                                    self.load_count.get(msg.target_zone, 1), robot)
        if done:
            print(done, flush=True)
        if line != self.last_amr.get(robot):               # 1 Hz 반복 발행은 바뀔 때만 출력
            print(line, flush=True)
            self.last_amr[robot] = line


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GradeMonitorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ctrl+C 는 터미널과 `ros2 run` 이 한 번씩 보내서 두 번 들어옴 → 정리 중엔 무시
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        print(node.tally.summary(), flush=True)
        if node.delivery.delivered:
            print(f'[누적] 운반 완료 {node.delivery.delivered}개', flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
