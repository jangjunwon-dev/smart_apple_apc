"""nav_maps(월드 → 지도 고르기) 테스트 (ROS 없이 실행)."""
import os

import pytest

from apc_simulation.nav_maps import map_for_world

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MAPS = os.path.join(PKG, 'maps')
WORLDS = os.path.join(PKG, 'worlds')


@pytest.mark.parametrize('world, expected', [
    ('apc_world.sdf', 'apc_world.yaml'),
    ('apc_world_v2_preview.sdf', 'apc_world_v2_preview.yaml'),
    (os.path.join(WORLDS, 'apc_world.sdf'), 'apc_world.yaml'),     # 절대 경로
])
def test_map_for_world(world, expected):
    path = map_for_world(world, MAPS)
    assert os.path.basename(path) == expected
    assert os.path.isfile(path)


def test_missing_map_message_lists_existing_maps():
    with pytest.raises(FileNotFoundError) as e:
        map_for_world('apc_world_4lane_test.sdf', MAPS)
    msg = str(e.value)
    assert 'apc_world_4lane_test.sdf' in msg and 'apc_world.yaml' in msg
    assert 'gen_nav2_map.py' in msg
