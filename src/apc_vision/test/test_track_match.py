"""track_match 테스트 — 판정이 끝난 사과가 새 ID 로 다시 판정되지 않는지 확인."""

from apc_vision.track_match import match_track, max_jump_px, prune_tracks, TRACK_MAX_AGE


def _t(x, y, seen):
    return {'last_pos': (x, y), 'last_seen': seen}


def test_max_jump_bounds():
    assert max_jump_px(0.0) == 95.0
    assert max_jump_px(10.0) == 260.0


def test_no_tracks_returns_none():
    assert match_track(100, 100, 1.0, ({}, {})) is None


def test_matches_graded_track_after_buffer_removed():
    # 12-07 재현: ID 142 가 확정돼 버퍼에서 지워진 뒤 0.2 s 뒤 같은 사과가 다시 보임
    buffers = {}
    graded = {142: _t(300, 240, 10.0)}
    assert match_track(360, 240, 10.2, (buffers, graded)) == 142


def test_picks_closest_across_groups():
    buffers = {7: _t(400, 240, 5.0)}
    graded = {6: _t(300, 240, 5.0)}
    assert match_track(310, 240, 5.05, (buffers, graded)) == 6
    assert match_track(395, 240, 5.05, (buffers, graded)) == 7


def test_far_or_old_tracks_ignored():
    graded = {1: _t(0, 0, 0.0)}
    # 너무 멂
    assert match_track(500, 0, 0.1, (graded,)) is None
    # 너무 오래됨
    assert match_track(10, 0, TRACK_MAX_AGE + 0.1, (graded,)) is None


def test_prune_removes_only_old():
    tracks = {1: _t(0, 0, 0.0), 2: _t(0, 0, 0.9)}
    assert prune_tracks(tracks, 1.0) == [1]
    assert list(tracks) == [2]
