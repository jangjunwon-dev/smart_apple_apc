"""sort_lanes(등급별 4레인 분류 계산) 테스트 (ROS 없이 실행)."""
import pytest

from apc_simulation.sort_lanes import (
    apples_from_view, GRADE_WINDOW, LANE_BY_GRADE, LaneBins, LANES, SORTER_CAM,
    SORTER_CAM_FAR, SortPlanner,
)

BELT = 0.3        # m/s
CAMERA_X = -2.0   # 판정 카메라


def test_lane_layout():
    xs = [lane.x for lane in LANES]
    assert xs == sorted(xs)                                   # 특 → 상 → 보통 → 비상품 순서
    assert [lane.grade for lane in LANES] == [0, 1, 2, 3]
    assert min(xs) - 0.1 > GRADE_WINDOW[1]                    # 판정 창이 첫 레인 앞에서 끝남
    assert GRADE_WINDOW[0] < CAMERA_X < GRADE_WINDOW[1]
    assert SORTER_CAM[0] < GRADE_WINDOW[0]                    # 논리 카메라가 창 전체를 봄
    assert SORTER_CAM[0] + SORTER_CAM_FAR > max(xs) + 0.1
    for a, b in zip(LANES, LANES[1:]):
        assert b.x - a.x >= 0.2                               # 레인(폭 0.2 m) 겹침 없음


def test_apples_from_view_filters_and_offsets():
    v = apples_from_view(-2.3, [('apple_0001', 0.3), ('conveyor', 0.5), ('apple_0002', 1.2)])
    assert v == pytest.approx({'apple_0001': -2.0, 'apple_0002': -1.1})


def _run(planner, grades, t_end=30.0, spawn_period=4.0, dt=0.05):
    """사과를 x=-3.35 에서 4초마다 흘리며 판정 시각에 등급을 넣고, 민 레인을 기록."""
    pushed, t, log = {}, 0.0, []
    while t < t_end:
        apples = {}
        for i in range(int(t // spawn_period) + 1):
            x = -3.35 + BELT * (t - i * spawn_period)
            name = f'apple_{i + 1:04d}'
            if name in pushed:            # 밀린 사과는 레인으로 빠짐
                continue
            if -2.28 <= x <= -0.45:
                apples[name] = x
            # 카메라 지난 직후(약 0.2 s 뒤) 판정 도착
            t_grade = i * spawn_period + (CAMERA_X + 0.06 + 3.35) / BELT
            if i < len(grades) and grades[i] is not None and t_grade <= t < t_grade + dt:
                planner.on_grade(t, grades[i], 100 + i)
        for ev in planner.update(t, apples):
            log.append(ev)
            if ev[0] == 'push':
                pushed[ev[2]] = (ev[1], apples[ev[2]])
        t = round(t + dt, 4)
    return pushed, log


def test_each_apple_pushed_at_its_lane():
    planner = SortPlanner()
    pushed, log = _run(planner, [1, 3, 0, 2, None, 1])
    assert {n: lane for n, (lane, _) in pushed.items()} == {
        'apple_0001': 'good', 'apple_0002': 'reject', 'apple_0003': 'special',
        'apple_0004': 'normal', 'apple_0006': 'good'}          # 5번은 판정 없음 → 안 밂
    for name, (lane, x) in pushed.items():
        lane_x = next(ln.x for ln in LANES if ln.name == lane)
        assert lane_x - 0.08 <= x <= lane_x - 0.08 + 0.02      # 레인 중심 0.08 m 앞에서 밂
    pushes = [e for e in log if e[0] == 'push']
    retracts = [e for e in log if e[0] == 'retract']
    assert len(retracts) == len(pushes)                        # 민 밀대는 다 당김
    assert pushes[0][4] == 100                                 # 판정 id 가 그대로 따라감


def test_grade_without_apple_is_dropped_after_ttl():
    p = SortPlanner(grade_ttl=1.0)
    p.on_grade(0.0, 2, 7)
    assert p.update(0.5, {}) == []
    assert p.update(1.2, {}) == [('drop', 2, 7)]
    assert p.dropped == 1


def test_grade_not_given_to_apple_outside_window_or_already_graded():
    p = SortPlanner()
    p.on_grade(0.0, 0, 1)
    assert p.update(0.0, {'apple_0001': -1.5, 'apple_0002': -2.5}) == []   # 창 밖
    p.update(0.1, {'apple_0003': -1.9})
    p.on_grade(0.2, 3, 2)
    assert p.update(0.2, {'apple_0003': -1.85}) == []        # 이미 등급 있음 → 대기
    assert p.assigned['apple_0003'].grade == 0


def test_lane_bins_capacity_take_discard():
    bins = LaneBins(capacity=2)
    assert bins.add(1, 'a') == [] and bins.add(1, 'b') == []
    assert bins.add(1, 'c') == ['a']                          # 넘치면 가장 오래된 것
    assert 'b' in bins and 'a' not in bins
    assert bins.take(1) == 'b' and bins.take(0) is None
    bins.discard('c')
    assert bins.bins[1] == []
    assert set(LANE_BY_GRADE) == set(bins.bins)
