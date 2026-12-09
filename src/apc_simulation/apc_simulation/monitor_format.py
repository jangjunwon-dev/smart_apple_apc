"""판정·AMR 상태를 한국어 한 줄로 만드는 함수 — ROS 의존 없음 (pytest 대상).

등급·상태 번호는 apc_interfaces 의 AppleGrade / AmrStatus 상수와 같다.
"""
from __future__ import annotations

GRADE_NAMES = {0: '특', 1: '상', 2: '보통', 3: '비상품'}
GRADE_ZONES = {0: 'A', 1: 'B', 2: 'C', 3: 'R'}          # 기본 매핑 (docs/03_architecture.md 4절)
AMR_STATES = {0: '대기', 1: '싣는 중', 2: '이동 중', 3: '내리는 중', 4: '오류'}


def grade_name(grade: int) -> str:
    return GRADE_NAMES.get(grade, f'알 수 없음({grade})')


def format_grade(apple_id: int, grade: int, diameter_mm: float, confidence: float,
                 defect_ratio: float, zone_id: str, stamp_sec: float) -> str:
    """예) [판정] 사과 #91  특      지름 89.3 mm  신뢰도 76%  → 구역 A   (시뮬 68.8초)"""
    zone = zone_id or GRADE_ZONES.get(grade, '?')
    zone = zone.removeprefix('ZONE_')
    parts = [f'[판정] 사과 #{apple_id:<4d} {grade_name(grade):<4s}',
             f'지름 {diameter_mm:5.1f} mm' if diameter_mm > 0 else '지름  모름',
             f'신뢰도 {confidence * 100:3.0f}%']
    if defect_ratio > 0:
        parts.append(f'결함 {defect_ratio * 100:.0f}%')
    parts.append(f'→ 구역 {zone}')
    line = '  '.join(parts)
    if stamp_sec > 0:
        line += f'   (시뮬 {stamp_sec:.1f}초)'
    return line


def format_amr(robot_id: str, state: int, current_apple_id: int, target_zone: str,
               queue_length: int) -> str:
    """예) [AMR] amr_1  이동 중  사과 #91 → 구역 A  대기 작업 2개"""
    name = AMR_STATES.get(state, f'알 수 없음({state})')
    line = f'[AMR] {robot_id or "?"}  {name}'
    if current_apple_id:
        line += f'  사과 #{current_apple_id}'
    if target_zone:
        line += f' → 구역 {target_zone.removeprefix("ZONE_")}'
    elif state == 2 and not current_apple_id:           # 하역 후 빈 차로 돌아가는 중
        line += ' → 픽업 위치'
    line += f'  대기 작업 {queue_length}개'
    return line


class DeliveryTracker:
    """AMR 상태 변화에서 하역 완료를 찾아 누적 운반 수를 센다.

    '내리는 중'(3) 이던 사과가 다음 상태에서 사라지면 그 묶음의 하역이 끝난 것으로 본다.
    일괄 운반이면 update(..., count=실은 개수) 로 개수를 넘긴다 (AmrStatus 에는 개수 필드가 없음).
    robot=robot_id 를 넘기면 로봇마다 따로 보고(누적은 전체 합계), 2대 이상 보이면 줄에 로봇 이름.
    """

    def __init__(self) -> None:
        self.unloading: dict[str, tuple[int, str, int]] = {}
        self.robots: set[str] = set()
        self.delivered = 0

    def update(self, state: int, current_apple_id: int, target_zone: str,
               count: int = 1, robot: str = '') -> str | None:
        """하역이 끝났으면 '[운반 완료] ...' 한 줄, 아니면 None."""
        done = None
        self.robots.add(robot)
        prev = self.unloading.get(robot)
        if prev and (state != 3 or current_apple_id != prev[0]):
            apple_id, zone, n = prev
            self.delivered += n
            zone = zone.removeprefix('ZONE_') or '?'
            what = f'사과 #{apple_id}' if n == 1 else f'사과 {n}개 (#{apple_id} 외)'
            who = f' ({robot})' if robot and len(self.robots) > 1 else ''
            done = f'[운반 완료] {what} → 구역 {zone}{who}  (누적 {self.delivered}개)'
            del self.unloading[robot]
        if state == 3 and current_apple_id and robot not in self.unloading:
            self.unloading[robot] = (current_apple_id, target_zone, max(1, count))
        return done


class GradeTally:
    """등급별 개수 누적 → 요약 한 줄."""

    def __init__(self) -> None:
        self.counts = dict.fromkeys(GRADE_NAMES, 0)

    def add(self, grade: int) -> None:
        if grade in self.counts:
            self.counts[grade] += 1

    def summary(self) -> str:
        total = sum(self.counts.values())
        body = ' / '.join(f'{GRADE_NAMES[g]} {n}' for g, n in self.counts.items())
        return f'[누적] 총 {total}개: {body}'


def format_sorted(data: str) -> str | None:
    """/apc/sim/sorted 'apple_0012,1,91' → '[분류] 사과 #91 → 상 레인'. 형식 오류면 None."""
    try:
        _name, grade, apple_id = data.split(',')
        grade, apple_id = int(grade), int(apple_id)
    except ValueError:
        return None
    return f'[분류] 사과 #{apple_id} → {grade_name(grade)} 레인'


def taken_grade(data: str) -> int | None:
    """/apc/sim/bin_taken '1;0.041,0.045' → 등급 1 (형식이 틀리면 None)."""
    head, _, _ = data.partition(';')
    try:
        return int(head)
    except ValueError:
        return None


def taken_count(data: str) -> int:
    """/apc/sim/bin_taken '1;0.041,0.045' → 꺼낸 사과 수 (통이 비었으면 0)."""
    _, _, tail = data.partition(';')
    return len([v for v in tail.split(',') if v.strip()])
