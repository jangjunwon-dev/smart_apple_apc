"""등급별 4레인 분류 노드 — 판정에 맞춰 레인 게이트를 내려 사과를 등급별 레인 벨트로 보낸다.

실행: sim.launch.py (spawn_apples:=true) 에서 자동 실행. 단독: ros2 run apc_simulation lane_sorter
- /apc/sim/sorter_view (LogicalCameraImage): 벨트 위 사과 위치 (월드 x = 카메라 x + 상대 x, y 그대로)
- /apc/apple_grade: 판정 → 판정 창 안의 등급 없는 사과에 붙임 (계산은 sort_lanes.SortPlanner)
- 사과가 게이트에 닿기 close_margin 앞에서 /apc/sorter/gate_<레인>/cmd 에 GATE_LIFT(내림),
  사과가 벨트를 벗어나면 0.0(들림)
- 레인 벨트 속도(lane_speed, 기본 0.15 m/s)를 1초마다 발행 → 사과가 레일 따라 천천히 통으로
- /apc/sim/sorted (std_msgs/String "사과이름,등급,apple_id"): 벨트를 벗어나 레인에 들어간 것이
  확인된 사과만, 레인 벨트를 다 내려가 통에 떨어질 시간(bin_arrival_delay)이 지난 뒤 발행
  (게이트 앞에서 멈췄다가 못 들어가면 '분류 실패' 경고) → 스포너가 통 관리,
  apple_carrier 가 AMR 적재 때 통에서 꺼냄, grade_monitor 가 [분류] 출력
- mock:=true 면 Gazebo 없이 계산·로그만 (명령은 그대로 발행)
"""
from __future__ import annotations

import signal

from apc_interfaces.msg import AppleGrade
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from ros_gz_interfaces.msg import LogicalCameraImage
from std_msgs.msg import Float64, String

from apc_simulation.sort_lanes import (
    apples_from_view, bin_arrival_delay, GATE_LIFT, gate_topic, GRADE_NAMES, LANE_SPEED,
    lane_belt_topic, LANES, SORTER_CAM, SortPlanner,
)


class LaneSorterNode(Node):
    def __init__(self) -> None:
        super().__init__('lane_sorter')
        self.declare_parameter('mock', False)
        self.declare_parameter('close_margin', 0.15)   # m, 게이트에 닿기 이만큼 앞에서 내림
        self.declare_parameter('max_hold', 4.0)        # s, 내린 게이트를 최대 이만큼 뒤 올림
        self.declare_parameter('lane_speed', LANE_SPEED)   # m/s, 레인 벨트 (천천히)
        self.declare_parameter('rate', 20.0)           # Hz
        p = self.get_parameter
        self.planner = SortPlanner(close_margin=float(p('close_margin').value),
                                   max_hold=float(p('max_hold').value))
        self.mock = bool(p('mock').value)

        self.gates = {ln.name: self.create_publisher(Float64, gate_topic(ln), 10)
                      for ln in LANES}
        self.lane_belts = [self.create_publisher(Float64, lane_belt_topic(ln), 10)
                           for ln in LANES]
        self.sorted_pub = self.create_publisher(String, '/apc/sim/sorted', 10)
        self.apples: dict[str, float] = {}
        self.view_time = None
        self.diverted = 0
        self.to_bin: list[tuple[float, str]] = []      # (통 도착 예정 시각, sorted 메시지)
        self.failed = 0
        self.create_subscription(LogicalCameraImage, '/apc/sim/sorter_view', self._on_view, 10)
        self.create_subscription(AppleGrade, '/apc/apple_grade', self._on_grade, 10)
        self.create_timer(1.0 / float(p('rate').value), self._tick)
        self.create_timer(1.0, self._every_second)
        self.started = False
        self.get_logger().info(
            '등급 레인 분류 시작: ' + ', '.join(f'{GRADE_NAMES[ln.grade]}(x {ln.x})' for ln in LANES)
            + f' (게이트 {self.planner.close_margin} m 앞에서 내림, mock={self.mock})')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _every_second(self) -> None:
        """레인 벨트 속도 반복 발행 + 시작 직후 게이트 모두 들기(구독 연결 뒤에도 닿도록 몇 번)."""
        speed = float(self.get_parameter('lane_speed').value)
        for pub in self.lane_belts:
            pub.publish(Float64(data=speed))
        if not self.started:
            for name, pub in self.gates.items():
                if name not in self.planner.closed:
                    pub.publish(Float64(data=0.0))
            self.started = self._now() > 3.0

    def _on_view(self, msg: LogicalCameraImage) -> None:
        self.apples = apples_from_view(
            SORTER_CAM[0], [(m.name, m.pose.position.x, m.pose.position.y) for m in msg.model])
        self.view_time = self._now()

    def _on_grade(self, msg: AppleGrade) -> None:
        self.planner.on_grade(self._now(), msg.grade, msg.apple_id)

    def _tick(self) -> None:
        now = self._now()
        while self.to_bin and self.to_bin[0][0] <= now:      # 통에 떨어진 사과 알림
            self.sorted_pub.publish(String(data=self.to_bin.pop(0)[1]))
        if self.view_time is None and not self.mock:
            return
        apples = self.apples if (self.view_time and now - self.view_time < 0.5) else {}
        for ev in self.planner.update(now, apples):
            kind = ev[0]
            if kind == 'divert':
                _, lane, name, grade, apple_id = ev
                self.gates[lane].publish(Float64(data=GATE_LIFT))
                self.get_logger().info(
                    f'[게이트] {GRADE_NAMES[grade]} 레인 내림 ← {name} (사과 #{apple_id})')
            elif kind == 'sorted':
                _, lane, name, grade, apple_id = ev
                self.gates[lane].publish(Float64(data=0.0))
                delay = bin_arrival_delay(float(self.get_parameter('lane_speed').value))
                self.to_bin.append((now + delay, f'{name},{grade},{apple_id}'))
                self.diverted += 1
                self.get_logger().info(
                    f'[분류] {name} (사과 #{apple_id}) → {GRADE_NAMES[grade]} 레인 '
                    f'(약 {delay:.0f}초 뒤 통 도착, 누적 {self.diverted}개, 실패 {self.failed}개)')
            elif kind == 'failed':
                _, lane, name, grade, apple_id = ev
                self.gates[lane].publish(Float64(data=0.0))
                self.failed += 1
                self.get_logger().warning(
                    f'분류 실패: {name} (사과 #{apple_id}) 가 {GRADE_NAMES[grade]} 레인으로 '
                    f'안 들어감 → 게이트 올림 (누적 실패 {self.failed}개)')
            elif kind == 'drop':
                self.get_logger().info(
                    f'판정(사과 #{ev[2]}, {GRADE_NAMES[ev[1]]})에 맞는 사과를 벨트에서 못 찾음 '
                    '→ 분류 안 함 (mock 비전이거나 판정이 늦음)')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LaneSorterNode()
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
