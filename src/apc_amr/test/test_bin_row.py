"""통 앞 줄 한 대씩 — BinRowLock(ROS 없음) + task_manager mock 노드."""
import pytest

from apc_amr.bin_row import (
    BinRowLock, decode, encode, FREE, HOLD, PEER_TIMEOUT_SEC, WANT, WANT_SETTLE_SEC,
)

S = WANT_SETTLE_SEC


def test_encode_decode():
    assert decode(encode('amr_2', HOLD)) == ('amr_2', HOLD)
    assert decode('amr_2;nope') is None
    assert decode(';hold') is None


def test_alone_acquires_after_settle():
    lock = BinRowLock('amr_1')
    assert lock.try_acquire(0.0) is False and lock.state == WANT
    assert lock.try_acquire(S * 0.5) is False
    assert lock.try_acquire(S) is True and lock.state == HOLD
    assert lock.try_acquire(S + 5) is True          # 쥐고 있는 동안은 계속 True
    lock.release()
    assert lock.state == FREE


def test_waits_while_other_holds_then_goes():
    lock = BinRowLock('amr_1')
    lock.on_peer('amr_2;hold', 0.0)
    lock.try_acquire(0.0)
    lock.on_peer('amr_2;hold', S)
    assert lock.try_acquire(S) is False
    assert lock.holder(S) == 'amr_2'
    lock.on_peer('amr_2;free', S + 1)
    assert lock.try_acquire(S + 1) is True


def test_both_want_lower_name_wins():
    a, b = BinRowLock('amr_1'), BinRowLock('amr_2')
    a.try_acquire(0.0)
    b.try_acquire(0.0)
    a.on_peer(b.message, 0.5)
    b.on_peer(a.message, 0.5)
    assert a.try_acquire(S) is True                  # amr_1 이 먼저
    b.on_peer(a.message, S)
    assert b.try_acquire(S) is False                 # amr_2 는 amr_1 hold 를 보고 기다림
    a.release()
    b.on_peer(a.message, S + 2)
    assert b.try_acquire(S + 2) is True


def test_silent_peer_is_ignored():
    lock = BinRowLock('amr_2')
    lock.on_peer('amr_1;hold', 0.0)
    lock.try_acquire(0.0)
    assert lock.try_acquire(S) is False
    assert lock.try_acquire(PEER_TIMEOUT_SEC + 0.1) is True   # 꺼진 로봇 때문에 멈추지 않음


def test_own_messages_ignored():
    lock = BinRowLock('amr_1')
    lock.on_peer('amr_1;hold', 0.0)
    assert lock.peers == {}


# ---- task_manager (mock) ---------------------------------------------------
@pytest.fixture
def manager():
    rclpy = pytest.importorskip('rclpy')
    from apc_amr.task_manager_node import TaskManagerNode
    rclpy.init(args=['--ros-args',
                     '-p', 'robot_id:=amr_2', '-p', 'bin_row_lock:=true',
                     '-p', 'zones:=[ZONE_C, ZONE_R]',
                     '-p', 'pickup_xy:=[1.0, -0.6]',
                     '-p', 'pickup_ZONE_C_xy:=[-0.70, -2.05]',
                     '-p', 'zone_ZONE_C_xy:=[4.0, -2.0]',
                     '-p', 'batch_size:=1', '-p', 'nav_retries:=2'])
    node = TaskManagerNode()
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def test_task_manager_waits_for_bin_row(manager):
    from apc_interfaces.msg import AmrStatus, AppleGrade
    from std_msgs.msg import String

    manager.location = 'home'
    manager._on_bin_row(String(data='amr_1;hold'))
    manager._on_grade(AppleGrade(apple_id=7, grade=AppleGrade.GRADE_NORMAL))
    manager._step()                                   # want 시작
    manager.row.want_since -= 10                      # 기다린 셈
    manager._on_bin_row(String(data='amr_1;hold'))
    manager._step()
    assert manager.state == AmrStatus.STATE_IDLE      # amr_1 이 쓰는 중 → 출발 안 함
    assert list(manager.queue) == [(7, 'ZONE_C')]

    manager._on_bin_row(String(data='amr_1;free'))
    manager._step()
    assert manager.state == AmrStatus.STATE_MOVING    # 사용권 얻고 통 앞으로
    assert manager.row.state == 'hold'
    assert manager.row_from == (-0.70, -2.05)


def test_task_manager_releases_at_zone(manager):
    from apc_interfaces.msg import AppleGrade

    manager.location = 'home'
    manager._on_grade(AppleGrade(apple_id=8, grade=AppleGrade.GRADE_NORMAL))
    manager._step()
    manager.row.want_since -= 10
    manager._step()
    assert manager.row.state == 'hold'
    manager._finish_travel()                          # 통 앞 도착 → 싣기
    manager.deadline = manager.get_clock().now()
    manager._step()                                   # 적재 구역으로 출발
    assert manager.row.state == 'hold'
    manager._finish_travel()                          # 적재 구역 도착 → 반환
    assert manager.row.state == 'free'


def test_task_manager_retries_then_releases_row_on_error(manager):
    """Nav2 실패: nav_retries(2) 번까지는 다시 시도, 그래도 실패면 ERROR + 사용권 반환 (교착 방지)."""
    from apc_interfaces.msg import AmrStatus, AppleGrade

    from apc_amr.task_manager_node import Travel

    manager.location = 'home'
    manager._on_grade(AppleGrade(apple_id=9, grade=AppleGrade.GRADE_NORMAL))
    manager._step()
    manager.row.want_since -= 10
    manager._step()
    assert manager.row.state == 'hold'
    manager.travel = Travel.TO_ZONE
    manager.state = AmrStatus.STATE_MOVING

    manager._nav_error('timed out waiting')
    assert manager.state == AmrStatus.STATE_MOVING and manager.nav_retry_at is not None
    manager._nav_error('timed out waiting')
    assert manager.nav_retry_count == 2 and manager.row.state == 'hold'
    manager._nav_error('timed out waiting')
    assert manager.state == AmrStatus.STATE_ERROR
    assert manager.row.state == 'free'                # 다른 로봇이 영원히 기다리지 않게
    assert manager.row.message == 'amr_2;free'


def test_task_manager_bad_config_does_not_retry(manager):
    from apc_interfaces.msg import AmrStatus

    from apc_amr.task_manager_node import Travel

    manager.travel = Travel.TO_PICKUP
    manager._nav_error('좌표 없음', retry=False)
    assert manager.state == AmrStatus.STATE_ERROR and manager.nav_retry_at is None
