"""위치 기반 사과 트랙 매칭 (ROS 의존 없음).

model.predict() 는 박스 ID 를 주지 않으므로, 직전 프레임 위치와 경과 시간(sim time)으로
같은 사과를 이어 붙인다. 판정이 끝난 사과도 화면을 벗어날 때까지 계속 따라가야
새 ID 로 다시 판정되지 않는다 (12-07 통합 검증: 중복 판정 16·14건).
"""

import math

# 이 시간(초, sim time) 넘게 안 보인 트랙은 매칭 대상에서 제외
TRACK_MAX_AGE = 0.55
# 판정이 끝난 사과는 더 오래 기억 — 게이트 앞에서 잠깐(0.6 s) 안 보였다 다시 잡히면
# 새 ID 로 또 판정되던 경우 (12-08 창고 월드 검증: ID 57 → 0.6 s 뒤 ID 59, 둘 다 1프레임 투표)
GRADED_MAX_AGE = 1.5


def max_jump_px(dt: float) -> float:
    """dt 초 동안 같은 사과가 움직일 수 있는 최대 거리(px)."""
    return min(260.0, max(95.0, 320.0 * dt + 55.0))


def match_track(cx, cy, now, tracks, max_age=TRACK_MAX_AGE):
    """(cx, cy) 에 가장 가까운 트랙 ID, 없으면 None.

    tracks: {track_id: {'last_pos': (x, y), 'last_seen': t, ...}} 를 하나 이상 담은 iterable.
    여러 사전(미확정 버퍼, 확정된 사과)을 한꺼번에 비교해 가장 가까운 쪽을 고른다.
    사전 대신 (사전, 그 사전의 max_age) 를 넣으면 그 사전만 다른 기억 시간을 쓴다.
    """
    best_id = None
    best_dist = float('inf')
    for entry in tracks:
        group, age_limit = entry if isinstance(entry, tuple) else (entry, max_age)
        for track_id, info in group.items():
            dt = max(0.0, now - info['last_seen'])
            if dt > age_limit:
                continue
            px, py = info['last_pos']
            dist = math.hypot(cx - px, cy - py)
            if dist < max_jump_px(dt) and dist < best_dist:
                best_dist = dist
                best_id = track_id
    return best_id


def prune_tracks(tracks, now, max_age=TRACK_MAX_AGE):
    """max_age 넘게 안 보인 트랙을 tracks(사전)에서 지운다. 지운 ID 목록을 돌려준다."""
    old = [tid for tid, info in tracks.items() if now - info['last_seen'] > max_age]
    for tid in old:
        del tracks[tid]
    return old
