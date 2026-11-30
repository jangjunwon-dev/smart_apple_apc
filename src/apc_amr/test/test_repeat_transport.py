import pytest
import rclpy
from apc_interfaces.msg import AmrStatus, AppleGrade

from apc_amr.task_manager_node import TaskManagerNode, Travel


@pytest.fixture
def manager():
    rclpy.init()
    node = TaskManagerNode()
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def tick_after_deadline(manager):
    manager.deadline = manager.get_clock().now()
    manager._step()


def test_two_tasks_return_to_pickup_in_fifo_order(manager):
    manager._on_grade(AppleGrade(apple_id=1, grade=AppleGrade.GRADE_GOOD))
    manager._on_grade(AppleGrade(apple_id=2, grade=AppleGrade.GRADE_SPECIAL))

    manager._step()
    assert manager.travel is Travel.TO_PICKUP
    assert manager.current == (1, 'ZONE_B')
    tick_after_deadline(manager)
    assert manager.state == AmrStatus.STATE_LOADING
    manager._step()
    assert manager.state == AmrStatus.STATE_LOADING
    tick_after_deadline(manager)
    assert manager.travel is Travel.TO_ZONE
    tick_after_deadline(manager)
    assert manager.state == AmrStatus.STATE_UNLOADING
    manager._step()
    assert manager.state == AmrStatus.STATE_UNLOADING

    tick_after_deadline(manager)
    assert manager.travel is Travel.RETURN_TO_PICKUP
    assert manager.current is None
    assert list(manager.queue) == [(2, 'ZONE_A')]
    manager._step()
    assert manager.travel is Travel.RETURN_TO_PICKUP

    tick_after_deadline(manager)
    manager._step()
    assert manager.state == AmrStatus.STATE_LOADING
    assert manager.current == (2, 'ZONE_A')
    tick_after_deadline(manager)
    assert manager.travel is Travel.TO_ZONE
    tick_after_deadline(manager)
    assert manager.state == AmrStatus.STATE_UNLOADING
    tick_after_deadline(manager)
    assert manager.travel is Travel.RETURN_TO_PICKUP
    assert not manager.queue

    tick_after_deadline(manager)
    manager._step()
    assert manager.state == AmrStatus.STATE_IDLE
    assert manager.at_pickup
    assert manager.current is None


def test_return_failure_leaves_waiting_task_queued(manager):
    manager._on_grade(AppleGrade(apple_id=2, grade=AppleGrade.GRADE_SPECIAL))
    manager._start_travel(Travel.RETURN_TO_PICKUP)
    manager._nav_error('시험용 복귀 실패')
    tick_after_deadline(manager)

    assert manager.state == AmrStatus.STATE_ERROR
    assert not manager.at_pickup
    assert manager.current is None
    assert list(manager.queue) == [(2, 'ZONE_A')]
