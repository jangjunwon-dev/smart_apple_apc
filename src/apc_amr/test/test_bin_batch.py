"""등급 통 앞 일괄 운반 테스트 (mock 모드, zones.yaml 과 같은 파라미터)."""
import pytest
import rclpy
from apc_interfaces.msg import AmrStatus, AppleGrade

from apc_amr.task_manager_node import HOME, TaskManagerNode, Travel

PARAMS = [
    'batch_size:=3', 'batch_max:=6', 'batch_timeout_sec:=60.0',
    'pickup_xy:=[1.0, 0.0]',
    'pickup_ZONE_A_xy:=[-1.40, -2.05]', 'pickup_ZONE_A_yaw:=1.5708',
    'pickup_ZONE_B_xy:=[-1.15, -2.05]', 'pickup_ZONE_B_yaw:=1.5708',
]


@pytest.fixture
def manager():
    args = ['--ros-args']
    for p in PARAMS:
        args += ['-p', p]
    rclpy.init(args=args)
    node = TaskManagerNode()
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def tick_after_deadline(manager):
    manager.deadline = manager.get_clock().now()
    manager._step()


def grade(manager, apple_id, g):
    manager._on_grade(AppleGrade(apple_id=apple_id, grade=g))


def test_waits_for_three_then_loads_all_at_bin(manager):
    grade(manager, 1, AppleGrade.GRADE_GOOD)
    grade(manager, 2, AppleGrade.GRADE_SPECIAL)
    grade(manager, 3, AppleGrade.GRADE_GOOD)
    manager._step()
    assert manager.state == AmrStatus.STATE_IDLE            # 상 2개뿐 → 대기
    grade(manager, 4, AppleGrade.GRADE_GOOD)
    manager._step()
    assert manager.travel is Travel.TO_PICKUP               # 상 통 앞으로
    assert manager.load == [1, 3, 4]
    assert manager.current == (4, 'ZONE_B')
    assert list(manager.queue) == [(2, 'ZONE_A')]

    tick_after_deadline(manager)
    assert manager.state == AmrStatus.STATE_LOADING
    assert manager.location == 'ZONE_B'
    tick_after_deadline(manager)
    assert manager.travel is Travel.TO_ZONE
    tick_after_deadline(manager)
    assert manager.state == AmrStatus.STATE_UNLOADING
    tick_after_deadline(manager)
    # 특 1개는 아직 안 모임 → 대기 위치로 복귀
    assert manager.travel is Travel.RETURN_TO_PICKUP
    assert manager.load == [] and manager.current is None
    tick_after_deadline(manager)
    assert manager.state == AmrStatus.STATE_IDLE and manager.location == HOME


def test_timeout_sends_lonely_apple(manager):
    grade(manager, 7, AppleGrade.GRADE_SPECIAL)
    manager._step()
    assert manager.state == AmrStatus.STATE_IDLE
    manager.arrived[7] -= 61.0                               # 61초 기다림
    manager._step()
    assert manager.travel is Travel.TO_PICKUP
    assert manager.load == [7] and manager.current == (7, 'ZONE_A')


def test_goes_straight_to_next_bin_after_unloading(manager):
    for i in (1, 2, 3):
        grade(manager, i, AppleGrade.GRADE_GOOD)
    manager._step()
    tick_after_deadline(manager)                              # 상 통 앞 도착 → 싣기
    for i in (4, 5, 6):
        grade(manager, i, AppleGrade.GRADE_SPECIAL)            # 그동안 특 3개
    tick_after_deadline(manager)                              # → 구역 B
    tick_after_deadline(manager)                              # 하역 시작
    tick_after_deadline(manager)                              # 하역 끝
    assert manager.travel is Travel.TO_PICKUP                 # 대기 위치 안 거치고 특 통으로
    assert manager.load == [4, 5, 6] and manager.current == (6, 'ZONE_A')
    assert not manager.queue


def test_status_reports_last_apple_and_waiting(manager):
    for i in (1, 2, 3, 4):
        grade(manager, i, AppleGrade.GRADE_GOOD)
    grade(manager, 5, AppleGrade.GRADE_SPECIAL)
    manager._step()
    msgs = []
    manager.pub.publish = msgs.append
    manager._publish_status()
    assert msgs[-1].current_apple_id == 4 and msgs[-1].target_zone == 'ZONE_B'
    assert msgs[-1].queue_length == 1                         # 특 1개만 대기
