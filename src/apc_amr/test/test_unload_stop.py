"""하역 위치 — 구역 판 옆(unload_<구역>_xy)에 서서 내림 (판을 밟지 않게)."""
from pathlib import Path

import pytest
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'


def test_zones_yaml_has_unload_stop_beside_each_pad():
    with open(CONFIG / 'zones.yaml', encoding='utf-8') as f:
        p = yaml.safe_load(f)['task_manager_node']['ros__parameters']
    for zone in ('A', 'B', 'C', 'R'):
        cx, cy = p[f'zone_ZONE_{zone}_xy']
        ux, uy = p[f'unload_ZONE_{zone}_xy']
        d = ((ux - cx) ** 2 + (uy - cy) ** 2) ** 0.5
        # 판 반쪽(0.5) + keepout 여유(0.10) + 로봇 반경(0.22) 바깥, 너무 멀지 않게
        assert 0.75 < d < 1.0, (zone, d)


def test_task_manager_reads_optional_unload_stop():
    rclpy = pytest.importorskip('rclpy')
    from apc_amr.task_manager_node import TaskManagerNode
    rclpy.init(args=['--ros-args', '-p', 'unload_ZONE_C_xy:=[3.15, -2.0]'])
    node = TaskManagerNode()
    try:
        assert node._has_xy('unload_ZONE_C_xy')
        assert not node._has_xy('unload_ZONE_A_xy')     # 없으면 예전처럼 구역 중심
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
