"""월드 파일 → Nav2 지도(yaml) 고르기 — ROS 의존 없음 (pytest 대상).

maps/ 의 지도는 scripts/gen_nav2_map.py 가 월드마다 같은 이름으로 만든다.
  apc_world.sdf            → maps/apc_world.yaml
  apc_world_v2_preview.sdf → maps/apc_world_v2_preview.yaml
"""
from __future__ import annotations

import os


def map_for_world(world: str, maps_dir: str) -> str:
    """월드 파일 이름(또는 경로)에 맞는 지도 yaml 경로. 없으면 FileNotFoundError."""
    stem = os.path.splitext(os.path.basename(world))[0]
    path = os.path.join(maps_dir, f'{stem}.yaml')
    if not os.path.isfile(path):
        have = sorted(f for f in os.listdir(maps_dir) if f.endswith('.yaml')) \
            if os.path.isdir(maps_dir) else []
        raise FileNotFoundError(
            f'월드 {os.path.basename(world)} 에 맞는 Nav2 지도가 없습니다: {path}\n'
            f'  있는 지도: {", ".join(have) or "없음"}\n'
            f'  만들기: python3 scripts/gen_nav2_map.py {os.path.basename(world)} '
            f'또는 map:=<지도.yaml> 로 직접 지정')
    return path
