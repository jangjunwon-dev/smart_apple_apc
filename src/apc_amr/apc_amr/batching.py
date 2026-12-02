"""등급별 일괄 운반 — 어느 구역 작업을 몇 개 묶어 실을지 고르는 계산 (ROS 의존 없음, pytest 대상).

컨베이어 끝 등급 레인 통에 사과가 쌓이므로, AMR 은 사과 1개마다 왕복하지 않고
같은 구역(=같은 등급 통)의 사과가 batch_size 개 모이면 그 통 앞으로 가서 한 번에 싣는다.
batch_size 개가 안 모여도 가장 오래 기다린 사과가 timeout_sec 를 넘기면 출발 (드문 등급이 쌓이지 않게).

batch_size=1, max_n=1 이면 예전처럼 들어온 순서(FIFO)대로 1개씩 운반한다.
"""
from __future__ import annotations

from typing import Iterable

Task = tuple[int, str]          # (apple_id, zone_id)


def pick_batch(queue: Iterable[Task], arrived: dict[int, float], now: float,
               batch_size: int = 1, timeout_sec: float = 60.0,
               max_n: int = 1) -> tuple[str, list[int]] | None:
    """대기 작업 중 지금 출발할 구역과 실을 사과 id 들 (들어온 순서). 없으면 None.

    - 구역별 개수 ≥ batch_size 이거나, 그 구역의 가장 오래된 작업이 timeout_sec 이상 기다렸으면 출발 가능
    - 출발 가능한 구역 중 가장 오래된 작업이 먼저 들어온 구역을 고름 (공평하게)
    - 그 구역 작업을 들어온 순서대로 최대 max_n 개
    """
    batch_size = max(1, int(batch_size))
    max_n = max(1, int(max_n))
    by_zone: dict[str, list[int]] = {}
    order: list[str] = []
    for apple_id, zone in queue:
        if zone not in by_zone:
            by_zone[zone] = []
            order.append(zone)
        by_zone[zone].append(apple_id)
    for zone in order:                       # order = 가장 오래된 작업이 들어온 순서
        ids = by_zone[zone]
        waited = now - arrived.get(ids[0], now)
        if len(ids) >= batch_size or waited >= timeout_sec:
            return zone, ids[:max_n]
    return None
