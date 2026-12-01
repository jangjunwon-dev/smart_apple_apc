#!/usr/bin/env python3
"""등급별 4레인 분류 장치를 기본 월드에 넣는 생성기: apc_world.sdf 를 그 자리에서 고침.

사용법 (저장소 루트에서):
  python3 scripts/gen_sort_lanes.py                 # apc_world.sdf 갱신
  python3 scripts/gen_preview_world.py              # 배경 월드도 다시 생성 (레인 포함)
  python3 scripts/gen_nav2_map.py                   # Nav2 지도 2개 다시 생성

다시 실행해도 같은 결과 (SORT_LANES 블록과 가이드 레일만 교체).
레인 위치·색은 src/apc_simulation/apc_simulation/sort_lanes.py 의 LANES 한곳에서 관리.

만드는 것 (레인마다):
  - 가이드 레일 틈 0.2 m (양쪽) — 밀대가 지나가고 사과가 빠져나감
  - 밀대(+y 쪽): prismatic 관절 + JointPositionController, 토픽 /apc/sorter/pusher_<레인>/cmd
    (lane_sorter_node 가 판정에 맞춰 0.6 → 0.0 으로 밀고 당김. 자동 왕복 없음)
  - 슈트(-y 쪽, 경사, 마찰 0.1) → 바닥 통(벽 높이 0.16 m: 라이다 평면 약 0.13 m 보다 높아 지도와 맞음)
  - 레인 위쪽 논리 카메라 1개(sorter_view): 벨트 위 사과 위치 → /apc/sim/sorter_view
"""
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'src', 'apc_simulation'))
from apc_simulation.sort_lanes import (  # noqa: E402
    LANES, lane_topic, SORTER_CAM, SORTER_CAM_FAR, STROKE)

WORLD = os.path.join(ROOT, 'src', 'apc_simulation', 'worlds', 'apc_world.sdf')
CONV_X, CONV_HALF = -2.0, 1.5        # 컨베이어 모델 중심 x, 반길이
GAP = 0.2                            # 레일 틈 폭 (m)
BIN_Y, BIN_LEN, BIN_W, BIN_WALL_H = -1.25, 0.5, 0.24, 0.16
BEGIN = '    <!-- SORT_LANES_BEGIN'
END = '<!-- SORT_LANES_END -->'


def box(name, pose, size, color='0.6 0.6 0.6', collide=True, mu=None):
    out = ''
    if collide:
        surface = ''
        if mu is not None:
            surface = (f'<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction>'
                       '</surface>')
        out += (f'        <collision name="{name}_collision"><pose>{pose}</pose>'
                f'<geometry><box><size>{size}</size></box></geometry>{surface}</collision>\n')
    out += (f'        <visual name="{name}_visual"><pose>{pose}</pose>'
            f'<geometry><box><size>{size}</size></box></geometry>'
            f'<material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material>'
            '</visual>\n')
    return out


def guide_rails() -> str:
    """레인 입구마다 틈이 있는 가이드 레일 (컨베이어 모델 좌표 x -1.5 ~ 1.5)."""
    gaps = sorted((ln.x - CONV_X - GAP / 2, ln.x - CONV_X + GAP / 2) for ln in LANES)
    segs, start = [], -CONV_HALF
    for g0, g1 in gaps:
        if g0 - start > 1e-6:
            segs.append((start, g0))
        start = g1
    segs.append((start, CONV_HALF))
    out = ('      <!-- 가이드 레일: 벨트와 다른 링크여야 TrackController 영향을 받지 않음\n'
           '           등급 레인 입구마다 0.2 m 틈 (scripts/gen_sort_lanes.py 가 생성) -->\n'
           '      <link name="guides">\n')
    for side, y in (('left', 0.26), ('right', -0.26)):
        for i, (a, b) in enumerate(segs):
            out += box(f'{side}_{i}', f'{(a + b) / 2:.3f} {y} 0.43 0 0 0',
                       f'{b - a:.3f} 0.02 0.06')
    return out + '      </link>\n'


def lanes_block() -> str:
    dy, dz = 0.73, 0.43                  # 슈트: y -0.27 → -1.00, z 0.78 → 0.35
    tilt = math.atan2(dz, dy)
    length = math.hypot(dy, dz)
    cy, cz = -0.27 - dy / 2, 0.78 - dz / 2
    cx, cyy, czz = SORTER_CAM
    names = ' / '.join(f'{ln.name}(x {ln.x})' for ln in LANES)
    out = f'''{BEGIN} (scripts/gen_sort_lanes.py 가 생성 — 손으로 고치지 말 것)
         등급별 배출 레인 4개: {names}
         판정 → lane_sorter_node 가 사과가 레인 앞에 오면 그 레인 밀대만 밀어 -y 슈트 → 통으로 보냄.
         판정 안 된 사과는 그대로 컨베이어 끝(apple_sink)으로 떨어짐 -->
    <model name="sorter_view">
      <static>true</static>
      <pose>{cx} {cyy} {czz} 0 0 0</pose>
      <link name="l">
        <!-- 회전 없음(+x 를 봄) → 사과 상대 x + {cx} = 월드 x -->
        <sensor name="sorter_view_camera" type="logical_camera">
          <update_rate>20</update_rate>
          <logical_camera><near>0.02</near><far>{SORTER_CAM_FAR}</far>
            <horizontal_fov>1.0</horizontal_fov><aspect_ratio>1.0</aspect_ratio></logical_camera>
          <always_on>1</always_on>
          <topic>apc/sim/sorter_view</topic>
        </sensor>
      </link>
    </model>
'''
    for ln in LANES:
        bin_boxes = ''.join([
            box('slide', f'0 {cy:.3f} {cz:.3f} {tilt:.4f} 0 0', f'0.2 {length:.3f} 0.02',
                ln.rgb, mu=0.1),
            box('wall_l', f'-0.11 {cy:.3f} {cz + 0.04:.3f} {tilt:.4f} 0 0',
                f'0.02 {length:.3f} 0.08', mu=0.1),
            box('wall_r', f'0.11 {cy:.3f} {cz + 0.04:.3f} {tilt:.4f} 0 0',
                f'0.02 {length:.3f} 0.08', mu=0.1),
            box('bin', f'0 {BIN_Y} 0.005 0 0 0', f'{BIN_W} {BIN_LEN} 0.01', ln.rgb,
                collide=False),
            box('bin_l', f'{-BIN_W / 2} {BIN_Y} {BIN_WALL_H / 2} 0 0 0',
                f'0.02 {BIN_LEN} {BIN_WALL_H}'),
            box('bin_r', f'{BIN_W / 2} {BIN_Y} {BIN_WALL_H / 2} 0 0 0',
                f'0.02 {BIN_LEN} {BIN_WALL_H}'),
            box('bin_end', f'0 {BIN_Y - BIN_LEN / 2} {BIN_WALL_H / 2} 0 0 0',
                f'{BIN_W + 0.02} 0.02 {BIN_WALL_H}'),
        ])
        out += f'''
    <!-- 등급 레인 {ln.grade}: {ln.name} (슈트 + 바닥 통) -->
    <model name="sort_lane_{ln.name}">
      <static>true</static>
      <pose>{ln.x} 0 0 0 0 0</pose>
      <link name="chute">
{bin_boxes}      </link>
    </model>
    <!-- 밀대 {ln.name}: +y 쪽에서 -y 로 {STROKE} m 밀기 (토픽 {lane_topic(ln)}, 0.0 = 복귀) -->
    <model name="sort_pusher_{ln.name}">
      <pose>{ln.x} 0.36 0.85 0 0 0</pose>
      <link name="base">
        <inertial><mass>2.0</mass></inertial>
{box('base', '0 0.03 0 0 0 0', '0.12 0.04 0.10', '0.3 0.3 0.3', collide=False)}      </link>
      <joint name="fix" type="fixed"><parent>world</parent><child>base</child></joint>
      <link name="paddle">
        <pose>0 -0.03 0 0 0 0</pose>
        <inertial>
          <mass>0.3</mass>
          <inertia><ixx>0.0002</ixx><iyy>0.0004</iyy><izz>0.0004</izz>
            <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
        </inertial>
{box('paddle', '0 0 0 0 0 0', '0.12 0.02 0.08', ln.rgb, mu=0.0)}      </link>
      <joint name="slide" type="prismatic">
        <parent>base</parent><child>paddle</child>
        <axis><xyz>0 -1 0</xyz>
          <limit><lower>0</lower><upper>{STROKE}</upper><effort>200</effort><velocity>2.0</velocity></limit>
        </axis>
      </joint>
      <plugin filename="gz-sim-joint-position-controller-system"
              name="gz::sim::systems::JointPositionController">
        <joint_name>slide</joint_name>
        <topic>{lane_topic(ln)}</topic>
        <use_velocity_commands>true</use_velocity_commands>
        <p_gain>6</p_gain>
        <cmd_max>1.5</cmd_max>
        <cmd_min>-1.5</cmd_min>
      </plugin>
    </model>
'''
    return out + f'    {END}\n'


def apply(s: str) -> str:
    a = s.index('      <!-- 가이드 레일')
    b = s.index('      <plugin filename="gz-sim-track-controller-system"')
    s = s[:a] + guide_rails() + s[b:]
    if BEGIN in s:
        i = s.index(BEGIN)
        j = s.index(END) + len(END) + 1
        s = s[:i] + s[j:]
    anchor = '    <!-- NAV_LANDMARKS_BEGIN' if '<!-- NAV_LANDMARKS_BEGIN' in s else '  </world>'
    k = s.index(anchor)
    return s[:k] + lanes_block() + '\n' + s[k:]


def main() -> None:
    path = sys.argv[1] if len(sys.argv) > 1 else WORLD
    with open(path, encoding='utf-8') as f:
        s = f.read()
    with open(path, 'w', encoding='utf-8') as f:
        f.write(apply(s))
    print(f'갱신: {path} (레인 {len(LANES)}개)')


if __name__ == '__main__':
    main()
