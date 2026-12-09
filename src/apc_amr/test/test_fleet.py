"""AMR 여러 대 설정 테스트 — fleet.yaml 병합(ROS 없음) + 담당 구역 필터(mock 노드)."""
from pathlib import Path

import pytest
import yaml

from apc_amr.fleet import ALL_ZONES, check_fleet, robot_params, zones_params

CONFIG = Path(__file__).resolve().parents[1] / 'config'


def _load(name):
    with open(CONFIG / name, encoding='utf-8') as f:
        return yaml.safe_load(f)


def test_robot_params_override_and_robot_id():
    base = zones_params(_load('zones.yaml'))
    params = robot_params(base, _load('fleet.yaml'), 'amr_2')
    assert params['robot_id'] == 'amr_2'
    assert params['zones'] == ['ZONE_C', 'ZONE_R']
    assert params['pickup_ZONE_C_xy'] == [-0.70, -2.05]
    assert params['batch_size'] == base['batch_size']          # 안 덮은 값은 zones.yaml 그대로
    assert params['zone_ZONE_C_xy'] == base['zone_ZONE_C_xy']
    assert all(isinstance(v, float) for v in params['pickup_xy'])
    assert base['robot_id'] == 'amr_1'                         # 원본은 그대로


def test_robot_params_unknown_robot():
    with pytest.raises(KeyError):
        robot_params({}, {}, 'amr_9')


def test_committed_fleet_covers_each_zone_once():
    assert check_fleet(_load('fleet.yaml'), ['amr_1', 'amr_2']) == []


def test_check_fleet_reports_gaps_and_overlaps():
    fleet = {'a': {'zones': ['ZONE_A', 'ZONE_B']}, 'b': {'zones': ['ZONE_B']}}
    problems = check_fleet(fleet, ['a', 'b'])
    assert any('ZONE_B' in p and '같이' in p for p in problems)
    assert any('ZONE_C' in p for p in problems) and any('ZONE_R' in p for p in problems)
    assert check_fleet({}, ['solo']) == []                     # zones 없으면 전부 맡음
    assert sorted(ALL_ZONES) == ['ZONE_A', 'ZONE_B', 'ZONE_C', 'ZONE_R']


def test_bin_stops_far_enough_apart():
    """두 로봇 통 앞 정차 위치가 로봇 폭(약 0.28 m) + 오차 여유보다 멀어야 함."""
    fleet = _load('fleet.yaml')
    xs = {robot: {tuple(v) for k, v in cfg.items() if k.startswith('pickup_ZONE')}
          for robot, cfg in fleet.items()}
    for p in xs['amr_1']:
        for q in xs['amr_2']:
            assert ((p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2) ** 0.5 >= 0.6


def test_task_manager_ignores_other_robots_zones():
    rclpy = pytest.importorskip('rclpy')
    from apc_interfaces.msg import AppleGrade

    from apc_amr.task_manager_node import TaskManagerNode
    rclpy.init(args=['--ros-args', '-p', 'zones:=[ZONE_C, ZONE_R]', '-p', 'robot_id:=amr_2'])
    node = TaskManagerNode()
    try:
        for apple_id, g in [(1, AppleGrade.GRADE_SPECIAL), (2, AppleGrade.GRADE_NORMAL),
                            (3, AppleGrade.GRADE_GOOD), (4, AppleGrade.GRADE_REJECT)]:
            node._on_grade(AppleGrade(apple_id=apple_id, grade=g))
        assert list(node.queue) == [(2, 'ZONE_C'), (4, 'ZONE_R')]
        assert set(node.arrived) == {2, 4}
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
