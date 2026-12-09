"""monitor_format 테스트 (ROS 없이 실행)."""
from apc_simulation.monitor_format import (
    DeliveryTracker, format_amr, format_grade, format_sorted, grade_name, GradeTally, taken_count,
)


def test_grade_names():
    assert [grade_name(g) for g in range(4)] == ['특', '상', '보통', '비상품']
    assert grade_name(9) == '알 수 없음(9)'


def test_format_grade_default_zone():
    line = format_grade(91, 0, 89.33, 0.759, 0.0, '', 68.759)
    assert line.startswith('[판정] 사과 #91')
    assert '특' in line and '지름  89.3 mm' in line and '신뢰도  76%' in line
    assert '→ 구역 A' in line and '(시뮬 68.8초)' in line
    assert '결함' not in line


def test_format_grade_zone_from_msg_and_defect():
    line = format_grade(5, 3, 72.0, 0.5, 0.12, 'ZONE_R', 0.0)
    assert '비상품' in line and '결함 12%' in line and '→ 구역 R' in line
    assert '시뮬' not in line                      # stamp 0 이면 시각 생략


def test_format_grade_unknown_diameter():
    assert '지름  모름' in format_grade(1, 1, 0.0, 0.9, 0.0, '', 1.0)


def test_format_amr():
    assert format_amr('amr_1', 2, 91, 'ZONE_A', 0) == \
        '[AMR] amr_1  이동 중  사과 #91 → 구역 A  대기 작업 0개'
    assert format_amr('amr_1', 0, 0, '', 2) == '[AMR] amr_1  대기  대기 작업 2개'


def test_tally():
    t = GradeTally()
    for g in [0, 0, 1, 2, 3, 3, 7]:
        t.add(g)
    assert t.summary() == '[누적] 총 6개: 특 2 / 상 1 / 보통 1 / 비상품 2'


def test_format_amr_return_to_pickup():
    assert format_amr('amr_1', 2, 0, '', 1) == '[AMR] amr_1  이동 중 → 픽업 위치  대기 작업 1개'


def test_delivery_tracker_counts_each_unload_once():
    d = DeliveryTracker()
    seq = [(1, 7, 'ZONE_B'), (2, 7, 'ZONE_B'), (3, 7, 'ZONE_B'), (3, 7, 'ZONE_B'),
           (2, 0, ''),                                   # 하역 끝 → 픽업 복귀
           (1, 8, 'ZONE_A'), (2, 8, 'ZONE_A'), (3, 8, 'ZONE_A'),
           (3, 9, 'ZONE_R'),                             # 다른 사과로 바로 바뀌어도 완료 처리
           (0, 0, '')]
    out = [d.update(*s) for s in seq]
    done = [line for line in out if line]
    assert done == ['[운반 완료] 사과 #7 → 구역 B  (누적 1개)',
                    '[운반 완료] 사과 #8 → 구역 A  (누적 2개)',
                    '[운반 완료] 사과 #9 → 구역 R  (누적 3개)']
    assert d.delivered == 3


def test_delivery_tracker_error_after_unload_counts():
    d = DeliveryTracker()
    d.update(3, 5, 'ZONE_C')
    assert d.update(4, 0, '') == '[운반 완료] 사과 #5 → 구역 C  (누적 1개)'


def test_format_sorted():
    assert format_sorted('apple_0012,1,91') == '[분류] 사과 #91 → 상 레인'
    assert format_sorted('broken') is None


def test_delivery_tracker_batch_counts_apples():
    d = DeliveryTracker()
    d.update(1, 12, 'ZONE_B', 3)
    d.update(2, 12, 'ZONE_B', 3)
    assert d.update(3, 12, 'ZONE_B', 3) is None
    assert d.update(3, 12, 'ZONE_B', 3) is None
    assert d.update(2, 0, '', 3) == '[운반 완료] 사과 3개 (#12 외) → 구역 B  (누적 3개)'
    d.update(3, 20, 'ZONE_A', 1)
    assert d.update(0, 0, '') == '[운반 완료] 사과 #20 → 구역 A  (누적 4개)'


def test_taken_count():
    assert taken_count('1;0.041,0.045,0.039') == 3
    assert taken_count('2;') == 0


def test_delivery_tracker_two_robots():
    # 두 로봇이 동시에 하역해도 각자 끝을 찾고, 누적은 합계, 줄에 로봇 이름
    d = DeliveryTracker()
    assert d.update(3, 10, 'ZONE_A', 3, robot='amr_1') is None
    assert d.update(3, 20, 'ZONE_C', 2, robot='amr_2') is None
    assert d.update(3, 10, 'ZONE_A', 3, robot='amr_1') is None      # amr_1 아직 내리는 중
    assert d.update(2, 0, '', robot='amr_2') == \
        '[운반 완료] 사과 2개 (#20 외) → 구역 C (amr_2)  (누적 2개)'
    assert d.update(2, 0, '', robot='amr_1') == \
        '[운반 완료] 사과 3개 (#10 외) → 구역 A (amr_1)  (누적 5개)'


def test_delivery_tracker_one_robot_no_name():
    d = DeliveryTracker()
    d.update(3, 5, 'ZONE_C', robot='amr_1')
    assert d.update(2, 0, '', robot='amr_1') == '[운반 완료] 사과 #5 → 구역 C  (누적 1개)'


def test_taken_grade():
    from apc_simulation.monitor_format import taken_grade
    assert taken_grade('2;0.041') == 2
    assert taken_grade('x;') is None
