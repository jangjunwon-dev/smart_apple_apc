"""AMR 이 밟지 않을 구역(keepout) 마스크 — 적재 구역 바닥 판 (ROS 의존 없음).

적재 구역 판(zone_A/B/C/R, 1 m × 1 m, 높이 1 cm)은 Nav2 지도에서 빈 곳이라 로봇이 다른 구역으로
갈 때 판 위를 가로질러 갔다 (12-09 피드백: "다른 구역으로 이동할 때 빨간 박스 관통").
→ 판 + 로봇 반경 여유를 Nav2 keepout 필터 마스크(<지도>_keepout.pgm/.yaml)로 만들어
   경로가 판 위를 지나지 않게 한다. 하역은 판 옆(zones.yaml unload_<구역>_xy)에서.

AMCL 위치 추정은 원래 지도를 그대로 쓰므로 영향 없음 (마스크는 경로 계획에만 쓰임).
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import xml.etree.ElementTree as ET

# 판 둘레에 더하는 여유 (m). Nav2 컨트롤러가 로봇 몸(반경 0.22 m) 전체가 keepout 칸에 닿는지 검사하므로
# 로봇 반경을 또 더할 필요는 없다 — 0.25 로 잡았더니 실제로는 판 + 0.47 m 가 막혀 빨강(R) 판 북쪽의
# 통 앞 줄(y -2.05) 통로가 닫혀 두 로봇이 교착 (12-09 검증). 경로 계획 여유로 0.10 m 만.
KEEPOUT_MARGIN = 0.10
ROBOT_RADIUS = 0.22   # nav2_params robot_radius
ZONE_PREFIX = 'zone_'


@dataclass(frozen=True)
class ZonePad:
    name: str          # zone_A ...
    x: float
    y: float
    yaw: float
    sx: float          # 판 크기 (m)
    sy: float

    def contains(self, px: float, py: float, margin: float = 0.0) -> bool:
        """(px, py) 가 판(+margin) 안인지."""
        c, s = math.cos(-self.yaw), math.sin(-self.yaw)
        dx, dy = px - self.x, py - self.y
        lx, ly = c * dx - s * dy, s * dx + c * dy
        return abs(lx) <= self.sx / 2 + margin and abs(ly) <= self.sy / 2 + margin


def zone_pads(world_sdf: str) -> list[ZonePad]:
    """월드 SDF 문자열에서 zone_* 모델(정적 상자 하나)의 위치·크기를 읽는다."""
    root = ET.fromstring(world_sdf)
    pads = []
    for model in root.iter('model'):
        name = model.get('name', '')
        if not name.startswith(ZONE_PREFIX):
            continue
        pose = [float(v) for v in (model.findtext('pose') or '0 0 0 0 0 0').split()]
        size_text = None
        for size in model.iter('size'):
            size_text = size.text
            break
        if size_text is None:
            continue
        sx, sy = (float(v) for v in size_text.split()[:2])
        pads.append(ZonePad(name, pose[0], pose[1], pose[5] if len(pose) > 5 else 0.0, sx, sy))
    return sorted(pads, key=lambda p: p.name)


def fill_keepout(grid, pads: list[ZonePad], margin: float = KEEPOUT_MARGIN) -> int:
    """grid.occ 에 판(+margin) 칸을 점유로 칠한다. 칠한 칸 수를 돌려준다 (world_map.Grid)."""
    import numpy as np
    before = int(grid.occ.sum())
    for p in pads:
        r = math.hypot(p.sx, p.sy) / 2 + margin
        c = grid.centers(p.x - r, p.y - r, p.x + r, p.y + r)
        if c is None:
            continue
        sl, gx, gy = c
        cs, sn = math.cos(-p.yaw), math.sin(-p.yaw)
        dx, dy = gx - p.x, gy - p.y
        lx, ly = cs * dx - sn * dy, sn * dx + cs * dy
        inside = (np.abs(lx) <= p.sx / 2 + margin) & (np.abs(ly) <= p.sy / 2 + margin)
        grid.occ[sl] |= inside
    return int(grid.occ.sum()) - before
