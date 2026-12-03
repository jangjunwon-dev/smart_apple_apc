"""apple_carry(운반 연출 계산) 테스트 (ROS 없이 실행)."""
import math
import xml.etree.ElementTree as ET

import pytest

from apc_simulation.apple_carry import (
    load_pose, load_sdf, PILE_COLS, PILE_ROWS, pile_apple_sdf, pile_slot,
    radius_from_diameter, TRAY_Z,
)

PICKUP = (1.0, 0.0)
ZONES = {'A': (4.0, 2.0), 'B': (4.0, 0.0), 'C': (4.0, -2.0), 'R': (0.0, -3.0)}
LIDAR_TOP = 0.155            # TurtleBot3 Waffle LDS 하우징 윗면 (대략)
LIDAR_PLANE = 0.13


def test_radius_from_diameter():
    assert radius_from_diameter(80.0) == pytest.approx(0.04)
    assert radius_from_diameter(0.0) == 0.04             # 모름 → 기본값
    assert radius_from_diameter(float('nan')) == 0.04
    assert radius_from_diameter(300.0) == 0.05            # 큰 값은 자름
    assert radius_from_diameter(20.0) == 0.03


def test_load_pose_behind_robot_center():
    x, y, yaw = load_pose(1.0, 0.0, math.pi)              # -x 를 보고 있으면 뒤쪽은 +x
    assert x == pytest.approx(1.03) and y == pytest.approx(0.0) and yaw == math.pi


@pytest.mark.parametrize('zone', ZONES)
def test_pile_slots_inside_zone_and_away_from_center(zone):
    zx, zy = ZONES[zone]
    slots = [pile_slot((zx, zy), PICKUP, i) for i in range(PILE_COLS * PILE_ROWS)]
    for x, y, _ in slots:
        assert abs(x - zx) <= 0.45 and abs(y - zy) <= 0.45, f'{zone}: ({x:.2f}, {y:.2f}) 구역 밖'
        assert math.hypot(x - zx, y - zy) >= 0.2           # 로봇이 서는 중심은 비움
    # 자리가 서로 겹치지 않음 (지름 0.1 m 사과)
    for i, a in enumerate(slots):
        for b in slots[i + 1:]:
            assert math.hypot(a[0] - b[0], a[1] - b[1]) >= 0.1


def test_pile_slot_far_side_from_pickup_and_wraps():
    x, _, yaw = pile_slot(ZONES['B'], PICKUP, 0)
    assert x > 4.0 and yaw == pytest.approx(0.0)          # 픽업(-x 쪽)의 반대편
    assert pile_slot(ZONES['B'], PICKUP, 12) == pile_slot(ZONES['B'], PICKUP, 0)


@pytest.mark.parametrize('model', ['ycb', 'sphere'])
def test_sdf_has_no_collision_and_heights_clear_lidar(model):
    load = ET.fromstring(load_sdf('amr_load_7', 0.045, model))
    pile = ET.fromstring(pile_apple_sdf('pile_B_007', 0.049, model))
    for root in (load, pile):
        assert root.find('.//collision') is None          # 시각 연출 전용
    assert load.find('.//static').text == 'false'
    assert load.find('.//gravity').text == 'false'
    assert pile.find('.//static').text == 'true'
    assert TRAY_Z > LIDAR_TOP                              # 쟁반이 라이다를 가리지 않음
    z_apple = float(pile.find(".//visual[@name='apple']/pose").text.split()[2])
    assert z_apple + 0.049 < LIDAR_PLANE                   # 더미 사과 윗면 < 라이다 평면


def test_unknown_model_rejected():
    with pytest.raises(ValueError):
        load_sdf('x', 0.04, 'cube')


def test_load_sdf_many_apples_on_tray():
    from apc_simulation.apple_carry import LOAD_SLOTS, TRAY_SIZE
    root = ET.fromstring(load_sdf('amr_load_9', [0.04, 0.045, 0.049, 0.035, 0.04, 0.042, 0.04]))
    apples = [v for v in root.iter('visual') if v.get('name').startswith('apple_')]
    assert len(apples) == len(LOAD_SLOTS) == 6                # 7개 줘도 6개까지만
    poses = [list(map(float, v.find('pose').text.split())) for v in apples]
    for x, y, *_ in poses:
        assert abs(x) + 0.049 <= TRAY_SIZE[0] / 2 + 0.01
        assert abs(y) + 0.049 <= TRAY_SIZE[1] / 2 + 0.01
    assert max(p[2] for p in poses[4:]) > max(p[2] for p in poses[:4])   # 2층이 위
    one = ET.fromstring(load_sdf('amr_load_1', 0.04))
    (only,) = [v for v in one.iter('visual') if v.get('name').startswith('apple_')]
    assert only.find('pose').text.split()[:2] == ['0.0000', '0.0000']   # 1개면 가운데


def test_batch_ids_matches_amr_batch():
    from apc_simulation.apple_carry import batch_ids
    assert batch_ids([12, 20, 83, 98, 168], 98) == [12, 20, 83, 98]   # 뒤에 들어온 168 은 다음 묶음
    assert batch_ids([3], 3) == [3]
    assert batch_ids([1, 2, 3, 4, 5, 6, 7], 7, max_n=6) == [2, 3, 4, 5, 6, 7]
    assert batch_ids([5, 6], 9) == [9]                                   # 목록에 없으면 그 사과만
