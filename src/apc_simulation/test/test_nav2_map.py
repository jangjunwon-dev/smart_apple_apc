"""world_map(월드 → Nav2 지도) 테스트 (ROS 없이 실행)."""
import os
import tempfile

import numpy as np
import pytest

from apc_simulation.world_map import (
    build_grid, convex_hull, Grid, pose_matrix, Shapes, WorldReader, write_map,
)

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORLDS = os.path.join(PKG, 'worlds')
MODELS = os.path.join(PKG, 'models')
MAPS = os.path.join(PKG, 'maps')

# 로봇 시작 위치(amr_robot.py), 픽업 위치·구역 중심(apc_amr/config/zones.yaml)은 비어 있어야 함
START = (1.5, 0.0)
PICKUP = (1.0, 0.0)
# 등급 통 앞 픽업 (apc_amr/config/zones.yaml pickup_<구역>_xy) — 로봇 반경 약 0.21 m + 여유
BIN_PICKUPS = [(-1.40, -2.05), (-1.15, -2.05), (-0.90, -2.05), (-0.65, -2.05)]
BIN_PICKUP_CLEARANCE = 0.4
ZONES = [(4.0, 2.0), (4.0, 0.0), (4.0, -2.0), (0.0, -3.0)]


def test_pose_matrix_yaw():
    m = pose_matrix('1 2 3 0 0 1.5707963')
    np.testing.assert_allclose(m @ [1, 0, 0, 1], [1, 3, 3, 1], atol=1e-6)


def test_convex_hull_square_ccw():
    h = convex_hull(np.array([[0, 0], [1, 0], [1, 1], [0, 1], [0.5, 0.5]]))
    assert len(h) == 4


def test_thin_wall_is_not_missed():
    """격자(5 cm)보다 얇은 2 cm 벽도 점유로 칠해짐."""
    from apc_simulation.world_map import box_corners
    s = Shapes(solids=[box_corners(pose_matrix('0 0 0.5 0 0 0'), (2.0, 0.02, 1.0))])
    g = build_grid(s, res=0.05, bounds=(-2, -1, 2, 1), border=False)
    assert g.is_occupied(0.0, 0.0) and g.is_occupied(0.9, 0.0)
    assert not g.is_occupied(0.0, 0.2)


def test_height_band_excludes_floor_plate_and_ceiling():
    from apc_simulation.world_map import box_corners
    s = Shapes(solids=[box_corners(pose_matrix('0 0 0.005 0 0 0'), (1, 1, 0.01)),   # 바닥 표시판
                       box_corners(pose_matrix('1 0 2.0 0 0 0'), (0.5, 0.5, 0.1))])   # 천장
    g = build_grid(s, res=0.05, bounds=(-1, -1, 2, 1), border=False)
    assert not g.occ.any()


@pytest.fixture(scope='module', params=['apc_world.sdf', 'apc_world_v2_preview.sdf'])
def world_grid(request):
    shapes = WorldReader([MODELS]).read_world(os.path.join(WORLDS, request.param))
    return request.param, build_grid(shapes)


def test_start_and_zones_are_free(world_grid):
    name, g = world_grid
    for x, y in [START, PICKUP, *ZONES]:
        assert not g.is_occupied(x, y), f'{name}: ({x}, {y}) 가 막혀 있음'
    # 로봇(반경 약 0.22 m)이 시작 위치에서 들어갈 자리
    for dx in (-0.25, 0.25):
        for dy in (-0.25, 0.25):
            assert not g.is_occupied(START[0] + dx, START[1] + dy)


def test_bin_pickups_have_room_for_robot(world_grid):
    """등급 통 앞 픽업 자리: 로봇 중심에서 BIN_PICKUP_CLEARANCE 안에 장애물이 없어야 함."""
    name, g = world_grid
    r = BIN_PICKUP_CLEARANCE
    for x, y in BIN_PICKUPS:
        for i in range(-8, 9):
            for j in range(-8, 9):
                dx, dy = r * i / 8, r * j / 8
                if dx * dx + dy * dy <= r * r:
                    assert not g.is_occupied(x + dx, y + dy), \
                        f'{name}: 픽업 ({x}, {y}) 근처 ({x + dx:.2f}, {y + dy:.2f}) 막힘'


def test_fleet_positions_are_free(world_grid):
    """로봇 여러 대(amr_count:=2): 시작 위치(amr_fleet.py), 대기·통 앞 위치(apc_amr fleet.yaml)."""
    import yaml

    from apc_simulation.amr_fleet import FLEET_POSES
    name, g = world_grid
    fleet_yaml = os.path.join(os.path.dirname(PKG), 'apc_amr', 'config', 'fleet.yaml')
    with open(fleet_yaml, encoding='utf-8') as f:
        robots = yaml.safe_load(f)
    points = [(x, y) for _, x, y, _ in FLEET_POSES]
    for cfg in robots.values():
        points += [tuple(v) for k, v in cfg.items() if k.endswith('_xy')]
    for x, y in points:
        for dx in (-0.25, 0.0, 0.25):
            for dy in (-0.25, 0.0, 0.25):
                assert not g.is_occupied(x + dx, y + dy), \
                    f'{name}: ({x}, {y}) 근처 ({x + dx:.2f}, {y + dy:.2f}) 막힘'


def test_conveyor_is_obstacle(world_grid):
    name, g = world_grid
    assert g.is_occupied(-2.0, 0.0), f'{name}: 컨베이어가 지도에 없음'


def test_committed_maps_are_up_to_date(world_grid):
    """월드를 바꾸고 지도를 다시 만들지 않은 경우를 잡음 → python3 scripts/gen_nav2_map.py"""
    name, g = world_grid
    stem = os.path.splitext(name)[0]
    with tempfile.TemporaryDirectory() as d:
        write_map(g, os.path.join(d, stem))
        new = open(os.path.join(d, stem + '.pgm'), 'rb').read().split(b'\n', 3)[3]
    old = open(os.path.join(MAPS, stem + '.pgm'), 'rb').read().split(b'\n', 3)[3]
    assert new == old, f'maps/{stem}.pgm 이 월드와 다름 — python3 scripts/gen_nav2_map.py 실행 후 커밋'


def test_yaml_origin_matches_grid(world_grid):
    name, g = world_grid
    text = open(os.path.join(MAPS, os.path.splitext(name)[0] + '.yaml'), encoding='utf-8').read()
    assert f'origin: [{g.xmin:.3f}, {g.ymin:.3f}, 0.0]' in text
    assert 'resolution: 0.05' in text and 'mode: trinary' in text


def test_grid_image_top_row_is_ymax():
    g = Grid(0.0, 0.0, 1.0, 2, 2)
    g.occ[1, 0] = True                     # y 가 큰 쪽(위) 왼쪽 칸
    assert g.image()[0, 0] == 0 and g.image()[1, 0] == 254


# ---- keepout 마스크 (적재 구역 판을 밟지 않게) ------------------------------
@pytest.fixture(scope='module')
def keepout_masks(world_grid):
    from apc_simulation.keepout import fill_keepout, zone_pads
    name, g = world_grid
    with open(os.path.join(PKG, 'worlds', name), encoding='utf-8') as f:
        pads = zone_pads(f.read())
    mask = Grid(g.xmin, g.ymin, g.res, g.width, g.height)
    fill_keepout(mask, pads)
    return name, g, mask, pads


from apc_simulation.keepout import KEEPOUT_MARGIN, ROBOT_RADIUS  # noqa: E402


def _zones_yaml():
    import yaml
    path = os.path.join(os.path.dirname(PKG), 'apc_amr', 'config', 'zones.yaml')
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)['task_manager_node']['ros__parameters']


def test_keepout_covers_every_zone_pad(keepout_masks):
    name, _, mask, pads = keepout_masks
    assert sorted(p.name for p in pads) == ['zone_A', 'zone_B', 'zone_C', 'zone_R']
    for p in pads:
        for dx, dy in ((0, 0), (0.45, 0.45), (-0.45, 0.45), (0.55, 0), (0, -0.55)):
            assert mask.is_occupied(p.x + dx, p.y + dy), \
                f'{name}: {p.name} ({dx}, {dy}) 이 keepout 밖'


def test_unload_stops_outside_keepout_and_free(keepout_masks):
    """하역 위치는 판 옆: keepout 밖 + 지도에서 비어 있음 + 로봇 몸(0.22 m)이 판에 안 닿음."""
    name, g, mask, pads = keepout_masks
    params = _zones_yaml()
    for zone in ('A', 'B', 'C', 'R'):
        x, y = params[f'unload_ZONE_{zone}_xy']
        assert not mask.is_occupied(x, y), f'{name}: unload_ZONE_{zone} 가 keepout 안'
        assert not g.is_occupied(x, y), f'{name}: unload_ZONE_{zone} 가 지도에서 막힘'
        pad = next(p for p in pads if p.name == f'zone_{zone}')
        assert not pad.contains(x, y, margin=0.22), f'{name}: zone_{zone} 하역 때 로봇이 판을 밟음'
        # Nav2 는 로봇 몸 전체가 keepout 에 안 닿아야 감 → 하역 위치 중심이 keepout 에서 반경 이상
        assert not pad.contains(x, y, margin=KEEPOUT_MARGIN + ROBOT_RADIUS), \
            f'{name}: unload_ZONE_{zone} 에 로봇 몸이 keepout 에 닿아 도착 못 함'
        assert pad.contains(x, y, margin=0.45), f'{name}: zone_{zone} 하역 위치가 판에서 너무 멂'


def test_robot_stops_are_outside_keepout(keepout_masks):
    import yaml

    from apc_simulation.amr_fleet import FLEET_POSES
    name, _, mask, _ = keepout_masks
    params = _zones_yaml()
    points = [tuple(params['pickup_xy'])]
    points += [tuple(v) for k, v in params.items()
               if k.startswith('pickup_ZONE') and k.endswith('_xy')]
    points += [(x, y) for _, x, y, _ in FLEET_POSES]
    with open(os.path.join(os.path.dirname(PKG), 'apc_amr', 'config', 'fleet.yaml'),
              encoding='utf-8') as f:
        for cfg in yaml.safe_load(f).values():
            points += [tuple(v) for k, v in cfg.items() if k.endswith('_xy')]
    for x, y in points:
        assert not mask.is_occupied(x, y), f'{name}: ({x}, {y}) 가 keepout 안'


def test_bin_row_corridor_stays_open(keepout_masks):
    """통 앞 줄(y -2.05, 통 앞 x -1.6 ~ 출구 0.5)을 로봇이 몸 전체로 지나갈 수 있어야 함.

    12-09 검증: R 판 keepout(여유 0.25)이 y -2.27 까지 올라와 통로가 닫혀 두 로봇 교착.
    """
    name, _, _, pads = keepout_masks
    spare = 0.08                                   # 정차·주행 오차 여유
    for i in range(0, 43):
        x = -1.6 + 0.05 * i
        for p in pads:
            assert not p.contains(x, -2.05, margin=KEEPOUT_MARGIN + ROBOT_RADIUS + spare), \
                f'{name}: 통 앞 줄 ({x:.2f}, -2.05) 이 {p.name} keepout 에 막힘'


def test_committed_keepout_masks_are_up_to_date(keepout_masks):
    """→ python3 scripts/gen_nav2_map.py 후 maps/*_keepout.* 커밋"""
    name, g, mask, _ = keepout_masks
    stem = os.path.splitext(name)[0] + '_keepout'
    with tempfile.TemporaryDirectory() as d:
        write_map(mask, os.path.join(d, stem))
        new = open(os.path.join(d, stem + '.pgm'), 'rb').read().split(b'\n', 3)[3]
    old = open(os.path.join(MAPS, stem + '.pgm'), 'rb').read().split(b'\n', 3)[3]
    assert new == old, f'maps/{stem}.pgm 이 월드와 다름 — python3 scripts/gen_nav2_map.py'
    text = open(os.path.join(MAPS, stem + '.yaml'), encoding='utf-8').read()
    assert f'origin: [{g.xmin:.3f}, {g.ymin:.3f}, 0.0]' in text     # 지도와 같은 원점
