"""sort_lanes(등급별 4레인 분류 계산) 테스트 (ROS 없이 실행)."""
import math

import pytest

from apc_simulation.sort_lanes import (
    apples_from_view, BELT_HALF, bin_arrival_delay, contact_x, gate_span, GATE_LIFT, GRADE_WINDOW,
    LANE_BY_GRADE, LaneBins, APPLE_R_MAX, gate_block_time, LANES, OFF_BELT_Y, SORTER_CAM,
    SORTER_CAM_FAR, SortPlanner,
)

BELT = 0.3        # m/s
CAMERA_X = -2.0   # 판정 카메라
APPLE_MAX_H = 0.1


def test_lane_layout():
    xs = [lane.x for lane in LANES]
    assert xs == sorted(xs)                                   # 특 → 상 → 보통 → 비상품 순서
    assert [lane.grade for lane in LANES] == [0, 1, 2, 3]
    assert GRADE_WINDOW[0] < CAMERA_X < GRADE_WINDOW[1]
    assert SORTER_CAM[0] < GRADE_WINDOW[0]                    # 논리 카메라가 창 전체를 봄
    assert SORTER_CAM[0] + SORTER_CAM_FAR > max(xs) + 0.1
    for a, b in zip(LANES, LANES[1:]):
        assert b.x - a.x >= 0.2                               # 레인(폭 0.2 m) 겹침 없음
    assert GATE_LIFT > APPLE_MAX_H + 0.02                     # 들린 게이트 밑으로 사과 통과


def test_gate_geometry():
    for lane in LANES:
        x0, x1 = gate_span(lane)
        assert lane.x - 0.1 < x1 < lane.x + 0.1                # -y 끝이 자기 레일 틈 안
        assert x1 - x0 == pytest.approx(2 * BELT_HALF)        # 45°
        assert x0 < contact_x(lane) < x1
    # 첫 게이트에 닿기(내리기) 전에 판정 창이 끝남
    assert contact_x(LANES[0]) - 0.15 > GRADE_WINDOW[1] - 0.05


def test_apples_from_view_filters_and_offsets():
    v = apples_from_view(-2.3, [('apple_0001', 0.3, 0.0), ('conveyor', 0.5, 0.0),
                                ('apple_0002', 1.2, -0.4)])
    assert set(v) == {'apple_0001', 'apple_0002'}
    assert v['apple_0001'] == pytest.approx((-2.0, 0.0))
    assert v['apple_0002'] == pytest.approx((-1.1, -0.4))


def _run(planner, grades, t_end=34.0, spawn_period=4.0, dt=0.05):
    """사과를 x=-3.35 에서 4초마다 흘림. 게이트가 내려간 레인에 닿으면 사과가 게이트를 따라
    -y 로 빠져(초당 0.25 m) 2.5초 뒤 시야 밖. 판정은 카메라 지난 직후 도착."""
    diverted, t, log = {}, 0.0, []
    gate_down: dict[str, str] = {}
    leaving: dict[str, tuple[float, float]] = {}            # 사과 → (빠지기 시작한 시각, x)
    while t < t_end:
        apples = {}
        for i in range(int(t // spawn_period) + 1):
            name = f'apple_{i + 1:04d}'
            x = -3.35 + BELT * (t - i * spawn_period)
            if name in leaving:
                t0, x0 = leaving[name]
                if t - t0 <= 2.5:
                    apples[name] = (x0, -0.25 * (t - t0))
                continue
            for lane in LANES:                               # 내려간 게이트에 닿으면 빠짐
                if gate_down.get(lane.name) == name and x >= contact_x(lane):
                    leaving[name] = (t, x)
            if -2.28 <= x <= -0.45 and name not in leaving:
                apples[name] = (x, 0.0)
            t_grade = i * spawn_period + (CAMERA_X + 0.06 + 3.35) / BELT
            if i < len(grades) and grades[i] is not None and t_grade <= t < t_grade + dt:
                planner.on_grade(t, grades[i], 100 + i)
        for ev in planner.update(t, apples):
            log.append((t, ev))
            if ev[0] == 'divert':
                gate_down[ev[1]] = ev[2]
                diverted[ev[2]] = (ev[1], apples[ev[2]][0])
            elif ev[0] in ('sorted', 'failed'):
                gate_down.pop(ev[1], None)
        t = round(t + dt, 4)
    return diverted, log, leaving


def test_each_apple_diverted_into_its_lane():
    planner = SortPlanner()
    diverted, log, leaving = _run(planner, [1, 3, 0, 2, None, 1])
    assert {n: lane for n, (lane, _) in diverted.items()} == {
        'apple_0001': 'good', 'apple_0002': 'reject', 'apple_0003': 'special',
        'apple_0004': 'normal', 'apple_0006': 'good'}          # 5번은 판정 없음 → 통과
    assert set(leaving) == set(diverted)                      # 게이트가 제때 내려와 다 빠짐
    for name, (lane, x) in diverted.items():
        cx = contact_x(next(ln for ln in LANES if ln.name == lane))
        assert cx - 0.15 <= x < cx - 0.1                      # 닿기 0.15 m 앞에서 내림
    downs = [e for _, e in log if e[0] == 'divert']
    ups = [e for _, e in log if e[0] in ('sorted', 'failed')]
    assert len(ups) == len(downs)                             # 내린 게이트는 다 올림
    assert all(e[0] == 'sorted' for e in ups)                 # 다 레인으로 들어감
    assert downs[0][4] == 100                                 # 판정 id 가 그대로 따라감
    assert [e[2] for e in ups] == [e[2] for e in downs]
    # 게이트는 사과가 벨트를 벗어난 뒤(4초 안에) 올라감
    t_down = {}
    for t, e in log:
        if e[0] == 'divert':
            t_down[e[1]] = t
        elif e[0] == 'sorted':
            assert 0.5 < t - t_down[e[1]] < 4.0


def test_gate_released_after_max_hold_if_apple_stuck():
    p = SortPlanner(max_hold=2.0)
    p.on_grade(0.0, 0, 1)
    p.update(0.0, {'apple_0001': (-1.9, 0.0)})
    t, ev = 0.0, []
    while t < 3.0:
        ev += p.update(t, {'apple_0001': (-1.70, 0.0)})       # 게이트 앞에서 멈춤
        t += 0.1
    assert ('divert', 'special', 'apple_0001', 0, 1) in ev
    assert ('failed', 'special', 'apple_0001', 0, 1) in ev   # 못 들어감 → 실패, 게이트 올림
    assert not any(e[0] == 'sorted' for e in ev)


def test_grade_without_apple_is_dropped_after_ttl():
    p = SortPlanner(grade_ttl=1.0)
    p.on_grade(0.0, 2, 7)
    assert p.update(0.5, {}) == []
    assert p.update(1.2, {}) == [('drop', 2, 7)]
    assert p.dropped == 1


def test_grade_not_given_to_apple_outside_window_or_already_graded():
    p = SortPlanner()
    p.on_grade(0.0, 0, 1)
    assert p.update(0.0, {'apple_0001': (-1.5, 0.0), 'apple_0002': (-2.5, 0.0)}) == []
    p.update(0.1, {'apple_0003': (-1.9, 0.0)})
    p.on_grade(0.2, 3, 2)
    assert p.update(0.2, {'apple_0003': (-1.85, 0.0)}) == []  # 이미 등급 있음 → 대기
    assert p.assigned['apple_0003'].grade == 0


def test_off_belt_threshold_beyond_rail():
    assert OFF_BELT_Y < -BELT_HALF
    assert math.isclose(gate_span(LANES[0])[1] - contact_x(LANES[0]), BELT_HALF)


def test_lane_bins_capacity_take_discard():
    bins = LaneBins(capacity=2)
    assert bins.add(1, 'a') == [] and bins.add(1, 'b') == []
    assert bins.add(1, 'c') == ['a']                          # 넘치면 가장 오래된 것
    assert 'b' in bins and 'a' not in bins
    assert bins.take(1) == 'b' and bins.take(0) is None
    bins.discard('c')
    assert bins.bins[1] == []
    assert set(LANE_BY_GRADE) == set(bins.bins)


def test_gate_released_as_failed_when_apple_vanishes_on_belt():
    p = SortPlanner()
    p.on_grade(0.0, 1, 9)
    p.update(0.0, {'apple_0002': (-1.9, 0.0)})
    p.update(1.0, {'apple_0002': (-1.45, 0.0)})              # 상 게이트 앞 → 내림
    assert 'good' in p.closed
    assert p.update(1.3, {}) == []                            # 잠깐 안 보임은 기다림
    assert p.update(1.7, {}) == [('failed', 'good', 'apple_0002', 1, 9)]


def test_bin_arrival_delay():
    assert bin_arrival_delay(0.15) == pytest.approx(1.0 / 0.15 + 1.0)   # 레인 1 m ÷ 0.15 m/s + 여유
    assert bin_arrival_delay(0.0) < 200                                  # 0 이어도 무한대 아님


def test_late_grade_still_clears_gate():
    """판정 창 끝에서 판정이 와도, 가장 작은 사과(지름 60 mm)까지 특 게이트가 사과에 닿기 전에 막음."""
    first = LANES[0]
    gap = contact_x(first) - GRADE_WINDOW[1] - APPLE_R_MAX      # 사과 앞면 ~ 게이트까지 (y=0)
    block = gate_block_time(apple_top_gap=0.06) + 0.05          # 내림 + lane_sorter 20 Hz 한 박자
    assert gap > BELT * block * 1.2, f'여유 {gap:.3f} m < 이동 {BELT * block:.3f} m (+20%)'
    # #48 트랙 만료(0.55 s) 판정 위치(-1.745) + 지연 2 cm 가 창 안
    assert -1.745 + 0.02 <= GRADE_WINDOW[1]


def test_grade_arriving_late_diverts_immediately():
    """#48 트랙 만료 0.55 s: 시야 끝 -1.91 에서 16.5 cm 더 간 -1.745 에서 판정이 와도 분류."""
    p = SortPlanner()
    p.on_grade(0.0, 0, 70)
    ev = p.update(0.0, {'apple_0007': (-1.745, 0.0)})
    assert ev == [('assign', 'apple_0007', 0, 70)]              # 아직 내릴 위치(-1.72) 전
    ev = p.update(0.1, {'apple_0007': (-1.715, 0.0)})
    assert ('divert', 'special', 'apple_0007', 0, 70) in ev
    q = SortPlanner()
    q.on_grade(0.0, 0, 71)                                      # 창 끝에서 판정 → 그 자리에서 바로 내림
    ev = q.update(0.0, {'apple_0008': (-1.705, 0.0)})
    assert ev == [('assign', 'apple_0008', 0, 71), ('divert', 'special', 'apple_0008', 0, 71)]
