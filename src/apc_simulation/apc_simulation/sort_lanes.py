"""등급별 4레인 분류 — 레인 배치 + 밀대 타이밍 계산 (ROS 의존 없음, pytest 대상).

컨베이어(+x 방향, 0.3 m/s) → 카메라 판정(x=-2.0) → 특·상·보통·비상품 레인 → 끝(미판정만 떨어짐)
  - 레인 위치·색은 LANES 한곳에서 관리: 월드 생성(scripts/gen_sort_lanes.py)과 lane_sorter_node 가 같이 사용
  - 사과 위치: 레인 쪽을 보는 논리 카메라(SORTER_CAM, 회전 없음 → 상대 x + 카메라 x = 월드 x)
  - 판정 → 사과 짝짓기: 판정이 오면 '판정 창'(카메라 바로 뒤~첫 레인 앞) 안에서 아직 등급이 없는
    가장 앞선 사과에 붙임. 사과 간격이 1.2 m 라 창 안에는 사과가 많아야 1개
  - 밀기: 사과가 레인 중심 - lead 에 오면 그 레인 밀대를 밀고 hold 초 뒤 당김
    (밀대가 사과에 닿을 때까지 약 0.3 s 동안 사과가 0.09 m 더 가므로 조금 일찍 민다)
"""
from __future__ import annotations

from dataclasses import dataclass, field

GRADE_NAMES = {0: '특', 1: '상', 2: '보통', 3: '비상품'}


@dataclass(frozen=True)
class Lane:
    grade: int        # AppleGrade 상수 (SPECIAL=0 ... REJECT=3)
    name: str         # 영문 (모델·토픽 이름)
    x: float          # 레인 중심 x (월드)
    rgb: str          # 구역 바닥 색과 같음 (zone_A/B/C/R)


LANES = (
    Lane(0, 'special', -1.40, '0.1 0.6 0.1'),
    Lane(1, 'good', -1.15, '0.1 0.3 0.8'),
    Lane(2, 'normal', -0.90, '0.9 0.7 0.1'),
    Lane(3, 'reject', -0.65, '0.7 0.1 0.1'),
)
LANE_BY_GRADE = {lane.grade: lane for lane in LANES}

STROKE = 0.6                           # m, 밀대가 미는 거리 (+y 0.33 → 벨트 건너편 -0.27)
SORTER_CAM = (-2.3, 0.0, 0.86)         # 논리 카메라 위치 (+x 를 봄, 벨트 위 사과 중심 높이)
SORTER_CAM_FAR = 1.85                  # → x -2.28 ~ -0.45 를 봄
GRADE_WINDOW = (-2.2, -1.6)            # 판정을 붙일 사과 위치 범위 (카메라 x=-2.0 앞뒤)
APPLE_PREFIX = 'apple_'


def lane_topic(lane: Lane) -> str:
    """밀대 위치 명령 토픽 (ROS·Gazebo 같은 이름, std_msgs/Float64 ↔ gz.msgs.Double)."""
    return f'/apc/sorter/pusher_{lane.name}/cmd'


def apples_from_view(cam_x: float, models) -> dict[str, float]:
    """논리 카메라 모델 목록 [(이름, 상대 x)] → {사과 이름: 월드 x}."""
    return {name: cam_x + rel_x for name, rel_x in models if name.startswith(APPLE_PREFIX)}


@dataclass
class Assigned:
    grade: int
    apple_id: int
    last_seen: float
    pushed: bool = False


@dataclass
class SortPlanner:
    """판정 ↔ 사과 짝짓기와 밀대 명령 계산. update() 가 할 일을 돌려준다."""

    lead: float = 0.08                 # m, 레인 중심보다 이만큼 앞에서 밀기
    hold: float = 0.7                  # s, 밀고 있는 시간
    grade_ttl: float = 1.5             # s, 짝을 못 찾은 판정을 기다리는 시간
    window: tuple[float, float] = GRADE_WINDOW
    pending: list[tuple[float, int, int]] = field(default_factory=list)   # (시각, 등급, id)
    assigned: dict[str, Assigned] = field(default_factory=dict)
    retract_at: dict[str, float] = field(default_factory=dict)            # 레인 이름 → 시각
    dropped: int = 0                   # 짝을 못 찾아 버린 판정 수

    def on_grade(self, now: float, grade: int, apple_id: int) -> None:
        if grade in LANE_BY_GRADE:
            self.pending.append((now, grade, apple_id))

    def update(self, now: float, apples: dict[str, float]) -> list[tuple]:
        """apples: 지금 보이는 {사과 이름: 월드 x}. 돌려주는 할 일:
        ('assign', 사과, 등급, id) / ('push', 레인, 사과, 등급, id) / ('retract', 레인)
        / ('drop', 등급, id) 짝 못 찾은 판정"""
        out: list[tuple] = []
        # 1) 판정 → 창 안의 등급 없는 가장 앞선 사과
        lo, hi = self.window
        keep = []
        for t, grade, apple_id in self.pending:
            free = [(x, n) for n, x in apples.items()
                    if lo <= x <= hi and n not in self.assigned]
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
        # 2) 레인 앞에 온 사과 → 밀기
        for name, a in self.assigned.items():
            if name in apples:
                a.last_seen = now
                lane = LANE_BY_GRADE[a.grade]
                if not a.pushed and apples[name] >= lane.x - self.lead:
                    a.pushed = True
                    self.retract_at[lane.name] = now + self.hold
                    out.append(('push', lane.name, name, a.grade, a.apple_id))
        # 3) 시간 된 밀대 당기기
        for lane_name, t in list(self.retract_at.items()):
            if now >= t:
                del self.retract_at[lane_name]
                out.append(('retract', lane_name))
        # 4) 오래 안 보인 사과 정리 (레인으로 빠졌거나 삭제됨)
        for name in [n for n, a in self.assigned.items() if now - a.last_seen > 5.0]:
            del self.assigned[name]
        return out


@dataclass
class LaneBins:
    """레인 통에 들어간 사과 (등급별, 오래된 순). 통마다 capacity 개를 넘으면 오래된 것부터 내보냄."""

    capacity: int = 8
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

    def discard(self, name: str) -> None:
        for b in self.bins.values():
            if name in b:
                b.remove(name)

    def __contains__(self, name: str) -> bool:
        return any(name in b for b in self.bins.values())
