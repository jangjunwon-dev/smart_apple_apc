"""batching(일괄 운반 고르기) 테스트 — ROS 없이 실행."""
from apc_amr.batching import pick_batch


def test_single_mode_is_fifo():
    q = [(1, 'ZONE_B'), (2, 'ZONE_A'), (3, 'ZONE_B')]
    assert pick_batch(q, {}, 0.0) == ('ZONE_B', [1])


def test_waits_until_batch_size():
    q = [(1, 'ZONE_B'), (2, 'ZONE_A'), (3, 'ZONE_B')]
    t = {1: 0.0, 2: 1.0, 3: 2.0}
    assert pick_batch(q, t, 5.0, batch_size=3, max_n=6) is None
    q.append((4, 'ZONE_B'))
    t[4] = 6.0
    assert pick_batch(q, t, 6.0, batch_size=3, max_n=6) == ('ZONE_B', [1, 3, 4])


def test_timeout_sends_small_batch_oldest_first():
    q = [(1, 'ZONE_R'), (2, 'ZONE_A'), (3, 'ZONE_A')]
    t = {1: 0.0, 2: 10.0, 3: 20.0}
    assert pick_batch(q, t, 59.0, batch_size=3, timeout_sec=60.0, max_n=6) is None
    assert pick_batch(q, t, 60.0, batch_size=3, timeout_sec=60.0, max_n=6) == ('ZONE_R', [1])


def test_full_zone_beats_older_waiting_zone_until_its_timeout():
    q = [(1, 'ZONE_R'), (2, 'ZONE_C'), (3, 'ZONE_C'), (4, 'ZONE_C')]
    t = {1: 0.0, 2: 1.0, 3: 2.0, 4: 3.0}
    assert pick_batch(q, t, 10.0, batch_size=3, timeout_sec=60.0, max_n=6) == ('ZONE_C', [2, 3, 4])
    # R 이 시간 초과면 먼저 들어온 R 이 우선
    assert pick_batch(q, t, 61.0, batch_size=3, timeout_sec=60.0, max_n=6) == ('ZONE_R', [1])


def test_max_n_caps_load():
    q = [(i, 'ZONE_B') for i in range(1, 9)]
    assert pick_batch(q, {}, 0.0, batch_size=3, max_n=6) == ('ZONE_B', [1, 2, 3, 4, 5, 6])


def test_empty_queue():
    assert pick_batch([], {}, 0.0, batch_size=3) is None
