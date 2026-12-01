"""등급별 4레인 분류 노드 — 판정에 맞춰 레인 밀대를 밀어 사과를 등급별 통으로 보낸다.

실행: sim.launch.py (spawn_apples:=true) 에서 자동 실행. 단독: ros2 run apc_simulation lane_sorter
- /apc/sim/sorter_view (LogicalCameraImage): 벨트 위 사과 위치 (월드 x = 카메라 x + 상대 x)
- /apc/apple_grade: 판정 → 판정 창 안의 등급 없는 사과에 붙임 (계산은 sort_lanes.SortPlanner)
- 사과가 레인 중심 - lead 에 오면 /apc/sorter/pusher_<레인>/cmd 에 stroke → hold 초 뒤 0.0
- /apc/sim/sorted (std_msgs/String "사과이름,등급,apple_id"): 민 사과 → 스포너가 통 관리,
  apple_carrier 가 AMR 적재 때 통에서 꺼냄, grade_monitor 가 [분류] 출력
- mock:=true 면 Gazebo 없이 계산·로그만 (밀대 명령은 그대로 발행)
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
    apples_from_view, GRADE_NAMES, LANES, lane_topic, SORTER_CAM, SortPlanner, STROKE,
)


class LaneSorterNode(Node):
    def __init__(self) -> None:
        super().__init__('lane_sorter')
        self.declare_parameter('mock', False)
        self.declare_parameter('lead', 0.08)        # m, 레인 중심보다 이만큼 앞에서 밀기
        self.declare_parameter('hold', 0.7)         # s, 밀고 있는 시간
        self.declare_parameter('stroke', STROKE)    # m
        self.declare_parameter('rate', 20.0)        # Hz
        p = self.get_parameter
        self.planner = SortPlanner(lead=float(p('lead').value), hold=float(p('hold').value))
        self.stroke = float(p('stroke').value)
        self.mock = bool(p('mock').value)

        self.pushers = {ln.name: self.create_publisher(Float64, lane_topic(ln), 10)
                        for ln in LANES}
        self.sorted_pub = self.create_publisher(String, '/apc/sim/sorted', 10)
        self.apples: dict[str, float] = {}
        self.view_time = None
        self.pushed = 0
        self.create_subscription(LogicalCameraImage, '/apc/sim/sorter_view', self._on_view, 10)
        self.create_subscription(AppleGrade, '/apc/apple_grade', self._on_grade, 10)
        self.create_timer(1.0 / float(p('rate').value), self._tick)
        self.create_timer(1.0, self._retract_all_once)
        self.retracted = False
        self.get_logger().info(
            '등급 레인 분류 시작: ' + ', '.join(f'{GRADE_NAMES[ln.grade]}(x {ln.x})' for ln in LANES)
            + f' (lead {self.planner.lead} m, hold {self.planner.hold} s, mock={self.mock})')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _retract_all_once(self) -> None:
        """시작할 때 밀대를 모두 원위치(0.0)로 — 구독 연결 뒤 한 번 더 보내도록 1초 타이머."""
        if self.retracted:
            return
        for pub in self.pushers.values():
            pub.publish(Float64(data=0.0))
        self.retracted = self._now() > 2.0

    def _on_view(self, msg: LogicalCameraImage) -> None:
        self.apples = apples_from_view(
            SORTER_CAM[0], [(m.name, m.pose.position.x) for m in msg.model])
        self.view_time = self._now()

    def _on_grade(self, msg: AppleGrade) -> None:
        self.planner.on_grade(self._now(), msg.grade, msg.apple_id)

    def _tick(self) -> None:
        now = self._now()
        if self.view_time is None and not self.mock:
            return
        apples = self.apples if (self.view_time and now - self.view_time < 0.5) else {}
        for ev in self.planner.update(now, apples):
            kind = ev[0]
            if kind == 'push':
                _, lane, name, grade, apple_id = ev
                self.pushers[lane].publish(Float64(data=self.stroke))
                self.sorted_pub.publish(String(data=f'{name},{grade},{apple_id}'))
                self.pushed += 1
                self.get_logger().info(
                    f'[분류] {name} (사과 #{apple_id}) → {GRADE_NAMES[grade]} 레인 '
                    f'(누적 {self.pushed}개)')
            elif kind == 'retract':
                self.pushers[ev[1]].publish(Float64(data=0.0))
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
