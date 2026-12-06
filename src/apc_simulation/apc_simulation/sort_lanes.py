"""등급별 4레인 분류 — 레인 배치 + 분류 게이트 타이밍 계산 (ROS 의존 없음, pytest 대상).

컨베이어(+x 방향, 0.3 m/s) → 카메라 판정(x=-2.0) → 특·상·보통·비상품 레인 → 끝(미판정만 떨어짐)
  - 레인마다: 벨트 위를 비스듬히(45°) 가로지르는 분류 게이트 + -y 쪽 경사 레인 벨트(천천히) + 바닥 통
    게이트는 평소 벨트 위로 들려 있어 사과가 밑으로 지나가고, 자기 사과가 올 때만 내려와
    사과가 게이트를 따라 -y 레일 틈으로 미끄러져 레인 벨트에 올라탐 → 0.15 m/s 로 내려가 통에 떨어짐
  - 레인 위치·색은 LANES 한곳에서 관리: 월드 생성(scripts/gen_sort_lanes.py)과 lane_sorter_node 가 같이 사용
  - 사과 위치: 레인 쪽을 보는 논리 카메라(SORTER_CAM, 회전 없음 → 월드 x = 카메라 x + 상대 x, y 는 그대로)
  - 판정 → 사과 짝짓기: 판정이 오면 '판정 창'(카메라 바로 뒤~첫 게이트 앞) 안에서 아직 등급이 없는
    가장 앞선 사과에 붙임. 사과 간격이 1.2 m 라 창 안에는 사과가 많아야 1개
  - 게이트: 사과가 게이트에 닿기 close_margin 앞에서 내리고, 사과가 벨트를 벗어나면(y < OFF_BELT_Y)
    또는 max_hold 초 뒤 올림
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math

GRADE_NAMES = {0: '특', 1: '상', 2: '보통', 3: '비상품'}


@dataclass(frozen=True)
class Lane:
    grade: int        # AppleGrade 상수 (SPECIAL=0 ... REJECT=3)
    name: str         # 영문 (모델·토픽 이름)
    x: float          # 레인(레일 틈·레인 벨트) 중심 x (월드)
    rgb: str          # 구역 바닥 색과 같음 (zone_A/B/C/R)


LANES = (
    Lane(0, 'special', -1.40, '0.1 0.6 0.1'),
    Lane(1, 'good', -1.15, '0.1 0.3 0.8'),
    Lane(2, 'normal', -0.90, '0.9 0.7 0.1'),
    Lane(3, 'reject', -0.65, '0.7 0.1 0.1'),
)
LANE_BY_GRADE = {lane.grade: lane for lane in LANES}

BELT_HALF = 0.25                       # m, 주 컨베이어 반폭 (레일 안쪽)
GAP = 0.2                              # m, -y 레일 틈 = 레인 벨트 폭
DIVERT_ANGLE = math.radians(45)        # 게이트가 벨트 진행 방향(+x)과 이루는 각
GATE_END_DX = 0.08                     # m, 게이트 -y 끝 = 레인 중심 + 이 값 (레일 틈 안쪽)
GATE_LIFT = 0.13                       # m, 들린 게이트 아래로 사과(높이 ≤ 0.1 m)가 지나감
LANE_SPEED = 0.15                      # m/s, 레인 벨트 (주 벨트 0.3 의 절반 → 천천히)
LANE_BELT_LEN = 1.0                    # m, 레인 벨트 길이 (경사 따라, 레일 틈 → 통 위)
OFF_BELT_Y = -0.3                      # 사과 y 가 이보다 작으면 주 벨트를 벗어나 레인에 들어간 것
SORTER_CAM = (-2.3, 0.0, 0.86)         # 논리 카메라 위치 (+x 를 봄, 벨트 위 사과 중심 높이)
SORTER_CAM_FAR = 1.85                  # → x -2.28 ~ -0.45 를 봄
# 판정을 붙일 사과 위치 범위 (카메라 x=-2.0 앞뒤). 위쪽 끝은 특 레인 게이트가 사과에 닿기 전에 막을 수 있는
# 마지막 위치: 비전이 투표 프레임을 못 채운 트랙은 시야(x≈-1.91)를 벗어나고 트랙 만료(#48: 0.55 s) 뒤
# x≈-1.745(+ 지연 약 2 cm)에서 판정 → -1.75 였을 때는 '판정이 늦음'으로 버려짐 → -1.70
# (게이트 내림 시간과의 여유는 test_late_grade_still_clears_gate 가 계산)
GRADE_WINDOW = (-2.2, -1.70)
GATE_P_GAIN = 8.0                      # 게이트 JointPositionController (월드 생성기가 같은 값 사용)
GATE_CMD_MAX = 1.0                     # m/s, 게이트 속도 상한
APPLE_R_MAX = 0.05                     # m, 사과 반지름 상한 (apple_carry.RADIUS_RANGE)
APPLE_PREFIX = 'apple_'


def gate_block_time(apple_top_gap: float, dt: float = 0.001) -> float:
    """들린 게이트(바닥이 벨트 위 GATE_LIFT+0.005)가 내려와 바닥이 사과 윗면보다 낮아질 때까지 걸리는 시간(s).
    apple_top_gap: 벨트 위 사과 높이(m). 속도 = min(cmd_max, p_gain × 남은 거리) 로 적분."""
    pos, t = 0.0, 0.0                      # 내려온 거리
    need = GATE_LIFT + 0.005 - apple_top_gap
    while pos < need and t < 5.0:
        pos += min(GATE_CMD_MAX, GATE_P_GAIN * (GATE_LIFT - pos)) * dt
        t += dt
    return t


def gate_span(lane: Lane) -> tuple[float, float]:
    """게이트 x 범위 (+y 끝, -y 끝). 벨트 중심선(y=0)에서 닿는 x 는 contact_x."""
    end = lane.x + GATE_END_DX
    return end - 2 * BELT_HALF / math.tan(DIVERT_ANGLE), end


def contact_x(lane: Lane) -> float:
    """벨트 중심(y=0)을 따라오는 사과가 내려온 게이트에 닿는 x."""
    return lane.x + GATE_END_DX - BELT_HALF / math.tan(DIVERT_ANGLE)


def bin_arrival_delay(lane_speed: float, margin: float = 1.0) -> float:
    """사과가 레일 틈을 벗어난 뒤 레인 벨트를 다 내려가 통에 떨어질 때까지 걸리는 시간(s).
    이 시간이 지나야 '통 안 사과'로 알림 → AMR 이 아직 레인 위에 있는 사과를 꺼내지 않게."""
    return LANE_BELT_LEN / max(lane_speed, 0.01) + margin


def gate_topic(lane: Lane) -> str:
    """게이트 높이 명령 토픽 (ROS·Gazebo 같은 이름, std_msgs/Float64 ↔ gz.msgs.Double).
    0.0 = 내림(분류), GATE_LIFT = 들림(통과)."""
    return f'/apc/sorter/gate_{lane.name}/cmd'


def lane_belt_topic(lane: Lane) -> str:
    """레인 벨트 속도 (TrackController 기본 토픽, m/s)."""
    return f'/model/sort_lane_{lane.name}/link/belt/track_cmd_vel'


def apples_from_view(cam_x: float, models) -> dict[str, tuple[float, float]]:
    """논리 카메라 모델 목록 [(이름, 상대 x, 상대 y)] → {사과 이름: (월드 x, 월드 y)}."""
    return {name: (cam_x + rx, ry) for name, rx, ry in models if name.startswith(APPLE_PREFIX)}


@dataclass
class Assigned:
    grade: int
    apple_id: int
    last_seen: float
    diverted: bool = False


@dataclass
class SortPlanner:
    """판정 ↔ 사과 짝짓기와 게이트 명령 계산. update() 가 할 일을 돌려준다."""

    close_margin: float = 0.15         # m, 게이트에 닿기 이만큼 앞에서 내림
    max_hold: float = 4.0              # s, 내린 게이트를 최대 이만큼 뒤 올림
    grade_ttl: float = 1.5             # s, 짝을 못 찾은 판정을 기다리는 시간
    window: tuple[float, float] = GRADE_WINDOW
    pending: list[tuple[float, int, int]] = field(default_factory=list)   # (시각, 등급, id)
    assigned: dict[str, Assigned] = field(default_factory=dict)
    closed: dict[str, tuple[str, float]] = field(default_factory=dict)    # 레인 → (사과, 시각)
    dropped: int = 0                   # 짝을 못 찾아 버린 판정 수

    def on_grade(self, now: float, grade: int, apple_id: int) -> None:
        if grade in LANE_BY_GRADE:
            self.pending.append((now, grade, apple_id))

    def update(self, now: float, apples: dict[str, tuple[float, float]]) -> list[tuple]:
        """apples: 지금 보이는 {사과 이름: (월드 x, 월드 y)}. 돌려주는 할 일:
        ('assign', 사과, 등급, id) / ('divert', 레인, 사과, 등급, id) 게이트 내림
        / ('sorted', 레인, 사과, 등급, id) 사과가 벨트를 벗어나 레인에 들어감(→ 게이트 올림)
        / ('failed', 레인, 사과, 등급, id) 시간 안에 못 들어감·사라짐(→ 게이트 올림)
        / ('drop', 등급, id) 짝 못 찾은 판정"""
        out: list[tuple] = []
        # 1) 판정 → 창 안의 등급 없는 가장 앞선 사과
        lo, hi = self.window
        keep = []
        for t, grade, apple_id in self.pending:
            free = [(xy[0], n) for n, xy in apples.items()
                    if lo <= xy[0] <= hi and n not in self.assigned]
            if free:
                _, name = max(free)
                self.assigned[name] = Assigned(grade, apple_id, now)
                out.append(('assign', name, grade, apple_id))
            elif now - t <= self.grade_ttl:
                keep.append((t, grade, apple_id))
            else:
                self.dropped += 1
                out.append(('drop', grade, apple_id))
        self.pending = keep
        # 2) 게이트 앞에 다가온 사과 → 그 레인 게이트 내림
        for name, a in self.assigned.items():
            if name not in apples:
                continue
            a.last_seen = now
            lane = LANE_BY_GRADE[a.grade]
            if not a.diverted and apples[name][0] >= contact_x(lane) - self.close_margin:
                a.diverted = True
                self.closed[lane.name] = (name, now)
                out.append(('divert', lane.name, name, a.grade, a.apple_id))
        # 3) 사과가 벨트를 벗어나면(레인으로 들어감) 'sorted', 안 보이거나 시간이 지나면 'failed'
        #    → 둘 다 게이트 올림. 통 기록·[분류] 표시는 'sorted' 때만 (실제와 맞게)
        for lane_name, (name, t) in list(self.closed.items()):
            xy = apples.get(name)
            a = self.assigned.get(name, Assigned(0, 0, t))
            gone = xy is None and now - a.last_seen > 0.5
            if xy is not None and xy[1] < OFF_BELT_Y:
                kind = 'sorted'
            elif gone or now - t > self.max_hold:
                kind = 'failed'
            else:
                continue
            del self.closed[lane_name]
            out.append((kind, lane_name, name, a.grade, a.apple_id))
        # 4) 오래 안 보인 사과 정리 (레인으로 빠졌거나 삭제됨)
        for name in [n for n, a in self.assigned.items() if now - a.last_seen > 5.0]:
            del self.assigned[name]
        return out


@dataclass
class LaneBins:
    """레인 통에 들어간 사과 (등급별, 오래된 순). 통마다 capacity 개를 넘으면 오래된 것부터 내보냄."""

    capacity: int = 6
    bins: dict[int, list[str]] = field(default_factory=lambda: {g: [] for g in LANE_BY_GRADE})

    def add(self, grade: int, name: str) -> list[str]:
        """사과를 통에 넣고, 넘쳐서 지울 사과 이름들을 돌려준다."""
        b = self.bins.setdefault(grade, [])
        if name not in b:
            b.append(name)
        overflow = b[:max(0, len(b) - self.capacity)]
        del b[:len(overflow)]
        return overflow

    def take(self, grade: int) -> str | None:
        """가장 오래된 사과 하나를 꺼냄 (AMR 적재). 비었으면 None."""
        b = self.bins.get(grade) or []
        return b.pop(0) if b else None

    def take_many(self, grade: int, n: int) -> list[str]:
        """오래된 순으로 최대 n 개 꺼냄 (AMR 일괄 적재)."""
        b = self.bins.get(grade) or []
        out = b[:max(0, n)]
        del b[:len(out)]
        return out

    def discard(self, name: str) -> None:
        for b in self.bins.values():
            if name in b:
                b.remove(name)

    def __contains__(self, name: str) -> bool:
        return any(name in b for b in self.bins.values())
