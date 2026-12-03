#!/usr/bin/env python3
"""등급별 4레인 분류 장치를 기본 월드에 넣는 생성기: apc_world.sdf 를 그 자리에서 고침.

사용법 (저장소 루트에서):
  python3 scripts/gen_sort_lanes.py                 # apc_world.sdf 갱신
  python3 scripts/gen_preview_world.py              # 배경 월드도 다시 생성 (레인 포함)
  python3 scripts/gen_nav2_map.py                   # Nav2 지도 2개 다시 생성

다시 실행해도 같은 결과 (SORT_LANES 블록과 가이드 레일만 교체).
레인 위치·색은 src/apc_simulation/apc_simulation/sort_lanes.py 의 LANES 한곳에서 관리.

만드는 것 (레인마다):
  - -y 쪽 가이드 레일 틈 0.2 m — 사과가 빠져나가는 입구 (+y 레일은 막힘)
  - 분류 게이트: 벨트 위를 45° 로 가로지르는 판. 평소 0.13 m 들려 있어 사과가 밑으로 지나가고,
    lane_sorter 가 /apc/sorter/gate_<레인>/cmd 에 0.13 을 보내면 내려와 사과를 -y 틈으로 흘려보냄
    (0.0 = 들림. prismatic 관절 + JointPositionController)
  - 레인 벨트: 틈에서 -y 로 20° 내려가는 작은 컨베이어(TrackController, 0.15 m/s) + 양옆 벽
    → 사과가 레일을 따라 천천히 내려가 끝에서 바닥 통에 떨어짐
  - 바닥 통(벽 0.3 m — 라이다 평면 약 0.13 m 보다 높아 지도와 일치) + 레인 벨트 끝 다리
  - 레인 위쪽 논리 카메라 1개(sorter_view): 벨트 위 사과 위치 → /apc/sim/sorter_view
"""
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'src', 'apc_simulation'))
from apc_simulation.sort_lanes import (  # noqa: E402
    BELT_HALF, DIVERT_ANGLE, GAP, GATE_CMD_MAX, GATE_LIFT, GATE_P_GAIN, gate_span, gate_topic,
    LANE_BELT_LEN, LANES, SORTER_CAM, SORTER_CAM_FAR)

WORLD = os.path.join(ROOT, 'src', 'apc_simulation', 'worlds', 'apc_world.sdf')
CONV_X, CONV_HALF = -2.0, 1.5        # 컨베이어 모델 중심 x, 반길이
BELT_TOP = 0.8                       # 주 벨트 윗면 높이
LANE_SLOPE = math.radians(20)        # 레인 벨트 기울기
LANE_LEN = LANE_BELT_LEN             # 레인 벨트 길이 (경사 따라, sort_lanes.py 와 같음)
LANE_TOP0 = 0.78                     # 레인 벨트 입구 윗면 높이 (주 벨트보다 2 cm 낮음)
BIN_Y0, BIN_Y1, BIN_W, BIN_WALL_H = -1.22, -1.58, 0.22, 0.3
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
    """-y 레일에만 레인 입구 틈 (컨베이어 모델 좌표 x -1.5 ~ 1.5). +y 레일은 막힘."""
    gaps = sorted((ln.x - CONV_X - GAP / 2, ln.x - CONV_X + GAP / 2) for ln in LANES)
    segs, start = [], -CONV_HALF
    for g0, g1 in gaps:
        if g0 - start > 1e-6:
            segs.append((start, g0))
        start = g1
    segs.append((start, CONV_HALF))
    out = ('      <!-- 가이드 레일: 벨트와 다른 링크여야 TrackController 영향을 받지 않음\n'
           '           -y 쪽에 등급 레인 입구마다 0.2 m 틈 (scripts/gen_sort_lanes.py 가 생성) -->\n'
           '      <link name="guides">\n')
    out += box('left_0', '0 0.26 0.43 0 0 0', f'{2 * CONV_HALF} 0.02 0.06')
    for i, (a, b) in enumerate(segs):
        out += box(f'right_{i}', f'{(a + b) / 2:.3f} -0.26 0.43 0 0 0', f'{b - a:.3f} 0.02 0.06')
    return out + '      </link>\n'


def lane_belt_pose(lane) -> str:
    """레인 벨트 모델 pose: 링크 +x = 경사 아래(-y, 아래쪽), 원점 = 벨트 상자 중심."""
    c, sn = math.cos(LANE_SLOPE), math.sin(LANE_SLOPE)
    top_mid = (lane.x, -BELT_HALF - c * LANE_LEN / 2, LANE_TOP0 - sn * LANE_LEN / 2)
    nx, ny, nz = 0.0, -sn, c                        # 윗면 법선
    x, y, z = (top_mid[0] - 0.02 * nx, top_mid[1] - 0.02 * ny, top_mid[2] - 0.02 * nz)
    return f'{x:.3f} {y:.4f} {z:.4f} 0 {LANE_SLOPE:.4f} {-math.pi / 2:.4f}'


def lane_belt_end() -> tuple[float, float]:
    """레인 벨트 끝 (y, 윗면 z)."""
    return (-BELT_HALF - math.cos(LANE_SLOPE) * LANE_LEN,
            LANE_TOP0 - math.sin(LANE_SLOPE) * LANE_LEN)


def lanes_block() -> str:
    cx, cyy, czz = SORTER_CAM
    end_y, end_z = lane_belt_end()
    bin_cy, bin_len = (BIN_Y0 + BIN_Y1) / 2, BIN_Y0 - BIN_Y1
    gate_len = 2 * (BELT_HALF - 0.01) / math.sin(DIVERT_ANGLE)   # 양 끝이 레일에 안 닿게
    names = ' / '.join(f'{ln.name}(x {ln.x})' for ln in LANES)
    out = f'''{BEGIN} (scripts/gen_sort_lanes.py 가 생성 — 손으로 고치지 말 것)
         등급별 배출 레인 4개: {names}
         판정 → lane_sorter_node 가 사과가 오기 직전 그 레인 게이트만 내려 -y 틈으로 흘려보냄
         → 레인 벨트를 따라 천천히 내려가 통으로. 판정 안 된 사과는 컨베이어 끝(apple_sink)으로 -->
    <model name="sorter_view">
      <static>true</static>
      <pose>{cx} {cyy} {czz} 0 0 0</pose>
      <link name="l">
        <!-- 회전 없음(+x 를 봄) → 사과 상대 x + {cx} = 월드 x, 상대 y = 월드 y -->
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
        g0, g1 = gate_span(ln)
        walls = ''.join([
            box('wall_l', '0 -0.11 0.06 0 0 0', f'{LANE_LEN} 0.02 0.08', mu=0.1),
            box('wall_r', '0 0.11 0.06 0 0 0', f'{LANE_LEN} 0.02 0.08', mu=0.1),
        ])
        bin_boxes = ''.join([
            box('bin', f'0 {bin_cy} 0.005 0 0 0', f'{BIN_W} {bin_len} 0.01', ln.rgb,
                collide=False),
            box('bin_l', f'{-BIN_W / 2} {bin_cy} {BIN_WALL_H / 2} 0 0 0',
                f'0.02 {bin_len} {BIN_WALL_H}'),
            box('bin_r', f'{BIN_W / 2} {bin_cy} {BIN_WALL_H / 2} 0 0 0',
                f'0.02 {bin_len} {BIN_WALL_H}'),
            box('bin_end', f'0 {BIN_Y1} {BIN_WALL_H / 2} 0 0 0',
                f'{BIN_W + 0.02} 0.02 {BIN_WALL_H}'),
            box('bin_front', f'0 {BIN_Y0} 0.12 0 0 0', f'{BIN_W + 0.02} 0.02 0.24'),
            box('leg_l', f'-0.09 {end_y + 0.04} {(end_z - 0.05) / 2:.3f} 0 0 0',
                f'0.03 0.03 {end_z - 0.05:.3f}', '0.3 0.3 0.3'),
            box('leg_r', f'0.09 {end_y + 0.04} {(end_z - 0.05) / 2:.3f} 0 0 0',
                f'0.03 0.03 {end_z - 0.05:.3f}', '0.3 0.3 0.3'),
        ])
        out += f'''
    <!-- 등급 레인 {ln.grade}: {ln.name} — 레인 벨트(20°, TrackController) -->
    <model name="sort_lane_{ln.name}">
      <static>true</static>
      <pose>{lane_belt_pose(ln)}</pose>
      <link name="belt">
        <collision name="belt_collision">
          <geometry><box><size>{LANE_LEN} {GAP} 0.04</size></box></geometry>
          <!-- TrackController: mu = 진행(경사 아래) 방향 0.7 (> tan20° 라 미끄러지지 않음), mu2 = 옆 -->
          <surface><friction><ode><mu>0.7</mu><mu2>150</mu2></ode></friction></surface>
        </collision>
        <visual name="belt_visual">
          <geometry><box><size>{LANE_LEN} {GAP} 0.04</size></box></geometry>
          <material><ambient>{ln.rgb} 1</ambient><diffuse>{ln.rgb} 1</diffuse></material>
        </visual>
      </link>
      <link name="walls">
{walls}      </link>
      <plugin filename="gz-sim-track-controller-system"
              name="gz::sim::systems::TrackController">
        <link>belt</link>
        <odometry_publish_frequency>1</odometry_publish_frequency>
      </plugin>
    </model>
    <!-- 등급 레인 {ln.grade}: {ln.name} — 바닥 통 + 레인 벨트 끝 다리 -->
    <model name="sort_bin_{ln.name}">
      <static>true</static>
      <pose>{ln.x} 0 0 0 0 0</pose>
      <link name="bin">
{bin_boxes}      </link>
    </model>
    <!-- 분류 게이트 {ln.name}: 45° 판 (긴 쪽 = 모델 y, yaw +45° → +y 쪽 끝이 상류), 0.0 = 들림(통과) / {GATE_LIFT} = 내림(분류), 토픽 {gate_topic(ln)} -->
    <model name="sort_gate_{ln.name}">
      <pose>{(g0 + g1) / 2:.3f} 0 {BELT_TOP + 0.005 + 0.035 + GATE_LIFT:.3f} 0 0 {DIVERT_ANGLE:.4f}</pose>
      <link name="base">
        <inertial><mass>2.0</mass></inertial>
{box('post', f'0 {gate_len / 2 + 0.02:.3f} 0.06 0 0 0', '0.03 0.03 0.2', '0.3 0.3 0.3', collide=False)}      </link>
      <joint name="fix" type="fixed"><parent>world</parent><child>base</child></joint>
      <link name="arm">
        <gravity>false</gravity>
        <inertial>
          <mass>0.5</mass>
          <inertia><ixx>0.0002</ixx><iyy>0.02</iyy><izz>0.02</izz>
            <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
        </inertial>
{box('arm', '0 0 0 0 0 0', f'0.02 {gate_len:.3f} 0.07', ln.rgb, mu=0.0)}      </link>
      <joint name="lift" type="prismatic">
        <parent>base</parent><child>arm</child>
        <axis><xyz>0 0 -1</xyz>
          <limit><lower>0</lower><upper>{GATE_LIFT}</upper><effort>200</effort><velocity>1.0</velocity></limit>
        </axis>
      </joint>
      <plugin filename="gz-sim-joint-position-controller-system"
              name="gz::sim::systems::JointPositionController">
        <joint_name>lift</joint_name>
        <topic>{gate_topic(ln)}</topic>
        <use_velocity_commands>true</use_velocity_commands>
        <p_gain>{GATE_P_GAIN:g}</p_gain>
        <cmd_max>{GATE_CMD_MAX:.1f}</cmd_max>
        <cmd_min>{-GATE_CMD_MAX:.1f}</cmd_min>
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
        if s[j:j + 1] == '\n':                         # 블록 뒤에 넣은 빈 줄도 함께 (다시 실행해도 같게)
            j += 1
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
