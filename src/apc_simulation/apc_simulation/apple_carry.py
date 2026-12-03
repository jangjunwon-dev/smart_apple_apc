"""AMR 사과 운반 연출 계산 — ROS 의존 없음 (pytest 대상).

실제 사과는 컨베이어 끝에서 수거되고(apple_spawner), AMR 은 판정 결과만 받아 주행한다.
화면에서 운반이 보이도록 apple_carrier_node 가
  - 적재(LOADING) 때 로봇 위에 쟁반 + 통에서 꺼낸 사과들(최대 6개, load 모델)을 만들고 로봇을 따라 움직이고
  - 하역(UNLOADING) 때 load 를 지우고 구역 바닥 더미 자리에 사과들을 놓는다.
충돌(collision)은 없다 → 로봇 주행·물리에 영향 없음 (시각 연출 전용).

높이 주의: TurtleBot3 Waffle 라이다(gpu_lidar)는 바닥에서 약 0.13 m 평면을 보고 visual 도 맞는다.
  - 로봇 위 쟁반은 라이다 하우징(약 0.155 m)보다 위 → 라이다 평면을 가리지 않음
  - 구역 더미는 한 층만 (사과 지름 ≤ 0.1 m < 0.13 m) → 지도에 없는 장애물로 보이지 않음
"""
from __future__ import annotations

import math

from apc_simulation.apple_factory import APPLE_MODELS, YCB_MESH_URI

APPLE_RGB = (0.78, 0.08, 0.05)
TRAY_RGB = (0.55, 0.36, 0.2)          # 나무 쟁반 색
TRAY_SIZE = (0.2, 0.2, 0.01)          # m
TRAY_Z = 0.17                         # 쟁반 아랫면 높이 (라이다 하우징 위)
TRAY_OFFSET_X = -0.03                 # 로봇 중심에서 뒤쪽으로 (라이다 위쪽 가림 방지)
ZONE_TOP_Z = 0.01                     # 구역 표시판 윗면

PILE_COLS = 4                         # 더미: 진행 방향에 수직으로 4개
PILE_ROWS = 3                         # 진행 방향으로 3줄 → 구역당 12자리
PILE_SPACING = 0.11                   # m, 사과 지름 최대 약 0.098
PILE_START = 0.22                     # m, 구역 중심에서 첫 줄까지 (로봇이 서는 중심은 비움)

# 쟁반 위 사과 자리 (쟁반 중심 기준 x, y, 층): 1층 2×2, 2층 2개 — 일괄 운반 최대 6개
LOAD_SLOTS = ((0.05, 0.05, 0), (0.05, -0.05, 0), (-0.05, 0.05, 0), (-0.05, -0.05, 0),
              (0.0, 0.045, 1), (0.0, -0.045, 1))
LAYER_DZ = 0.085                      # 2층 높이 (사과 지름보다 약간 작게 → 1층 사과 사이에 얹힘)

DEFAULT_RADIUS = 0.04
RADIUS_RANGE = (0.03, 0.05)


def radius_from_diameter(diameter_mm: float) -> float:
    """판정 지름(mm) → 연출용 반지름(m). 모르면(0 이하) 기본값, 범위 밖이면 자름."""
    if not diameter_mm or diameter_mm <= 0 or math.isnan(diameter_mm):
        return DEFAULT_RADIUS
    lo, hi = RADIUS_RANGE
    return min(hi, max(lo, diameter_mm / 2000.0))


def load_pose(robot_x: float, robot_y: float, robot_yaw: float) -> tuple[float, float, float]:
    """로봇 위치·방향 → 쟁반(load 모델 원점) 위치 (x, y, yaw). 모델 원점 z 는 0."""
    x = robot_x + TRAY_OFFSET_X * math.cos(robot_yaw)
    y = robot_y + TRAY_OFFSET_X * math.sin(robot_yaw)
    return x, y, robot_yaw


def pile_slot(zone_xy: tuple[float, float], pickup_xy: tuple[float, float],
              index: int) -> tuple[float, float, float]:
    """구역 더미의 index 번째 자리 (x, y, yaw). 12자리를 넘으면 처음 자리부터 다시.

    더미는 픽업 위치 반대쪽(로봇이 들어오는 방향의 안쪽)에 놓아 로봇이 서는 중심을 비운다.
    """
    zx, zy = zone_xy
    dx, dy = zx - pickup_xy[0], zy - pickup_xy[1]
    # 구역은 축에 나란한 1 m 정사각형 → 진행 방향을 큰 축 하나로 맞춰 더미가 구역 밖으로 안 나가게
    if abs(dx) >= abs(dy):
        ux, uy = (1.0 if dx >= 0 else -1.0), 0.0
    else:
        ux, uy = 0.0, (1.0 if dy >= 0 else -1.0)
    vx, vy = -uy, ux                         # 진행 방향에 수직
    i = index % (PILE_COLS * PILE_ROWS)
    row, col = divmod(i, PILE_COLS)
    along = PILE_START + row * PILE_SPACING
    across = (col - (PILE_COLS - 1) / 2.0) * PILE_SPACING
    return (zx + ux * along + vx * across, zy + uy * along + vy * across,
            math.atan2(uy, ux))


def _apple_visual(radius: float, apple_model: str, z_bottom: float, yaw: float = 0.0,
                  xy: tuple[float, float] = (0.0, 0.0), name: str = 'apple') -> str:
    """바닥이 z_bottom 에 닿는 사과 visual (ycb 메시는 바닥 -r 로 정규화됨)."""
    if apple_model not in APPLE_MODELS:
        raise ValueError(f'알 수 없는 apple_model: {apple_model!r} (가능: {APPLE_MODELS})')
    z = z_bottom + radius
    pose = f'{xy[0]:.4f} {xy[1]:.4f} {z:.4f} 0 0 {yaw:.4f}'
    if apple_model == 'sphere':
        rgb = ' '.join(f'{c:.3f}' for c in APPLE_RGB)
        return f"""<visual name="{name}">
        <pose>{pose}</pose>
        <geometry><sphere><radius>{radius:.4f}</radius></sphere></geometry>
        <material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material>
      </visual>"""
    return f"""<visual name="{name}">
        <pose>{pose}</pose>
        <geometry>
          <mesh><uri>{YCB_MESH_URI}</uri>
            <scale>{radius:.4f} {radius:.4f} {radius:.4f}</scale></mesh>
        </geometry>
      </visual>"""


def _model(name: str, static: bool, visuals: str) -> str:
    # 충돌 없음. static 이 아니면 중력을 꺼서 set_pose 로 옮긴 자리에 그대로 떠 있게 함
    physics = '' if static else """<gravity>false</gravity>
      <inertial><mass>0.1</mass>
        <inertia><ixx>1e-4</ixx><iyy>1e-4</iyy><izz>1e-4</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>"""
    return f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <model name="{name}">
    <static>{'true' if static else 'false'}</static>
    <link name="link">
      {physics}
      {visuals}
    </link>
  </model>
</sdf>
"""


def load_sdf(name: str, radii, apple_model: str = 'ycb') -> str:
    """로봇 위 쟁반 + 사과들 (로봇을 따라 움직이는 모델). radii: 반지름 하나 또는 목록(최대 6개 표시)."""
    if isinstance(radii, (int, float)):
        radii = [radii]
    radii = list(radii)[:len(LOAD_SLOTS)] or [DEFAULT_RADIUS]
    sx, sy, sz = TRAY_SIZE
    rgb = ' '.join(f'{c:.3f}' for c in TRAY_RGB)
    tray = f"""<visual name="tray">
        <pose>0 0 {TRAY_Z + sz / 2:.4f} 0 0 0</pose>
        <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
        <material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material>
      </visual>
      """
    apples = ''
    for i, (r, (dx, dy, layer)) in enumerate(zip(radii, LOAD_SLOTS)):
        if len(radii) == 1:
            dx = dy = 0.0                                    # 1개면 쟁반 가운데
        apples += _apple_visual(r, apple_model, TRAY_Z + sz + layer * LAYER_DZ, i * 1.3,
                                (dx, dy), f'apple_{i}') + '\n      '
    return _model(name, False, tray + apples)


def pile_apple_sdf(name: str, radius: float, apple_model: str = 'ycb',
                   yaw: float = 0.0) -> str:
    """구역 바닥에 놓인 사과 (움직이지 않는 모델, 원점 = 바닥)."""
    return _model(name, True, _apple_visual(radius, apple_model, ZONE_TOP_Z, yaw))


ZONE_BY_GRADE = {0: 'ZONE_A', 1: 'ZONE_B', 2: 'ZONE_C', 3: 'ZONE_R'}   # apc_amr 기본 배정과 같음


def batch_ids(pending: list[int], last: int, max_n: int = 6) -> list[int]:
    """AMR 이 지금 실은 묶음의 사과 id 들.

    apc_amr 은 같은 구역 작업을 들어온 순서대로 최대 batch_max 개 묶고, AmrStatus 에는 묶음의
    마지막 사과(current_apple_id)만 싣는다. 그래서 그 구역의 대기 id 중 '앞에서부터 last 까지'
    (최대 max_n, 뒤쪽 기준)가 곧 묶음이다. last 가 목록에 없으면 [last].
    """
    if last not in pending:
        return [last]
    upto = pending[:pending.index(last) + 1]
    return upto[-max(1, max_n):]
