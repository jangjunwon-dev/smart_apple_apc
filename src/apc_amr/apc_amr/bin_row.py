"""통 앞 줄 한 대씩 쓰기 (ROS 의존 없음 — task_manager_node 가 사용).

로봇 여러 대(amr_count:=2)일 때 등급 통 앞 줄(y ≈ -2.05)은 통로가 좁아 두 로봇이 같이 들어가면
서로 막는다 (12-07 검증: amr_1 이 amr_2 옆을 지나다 12 s 정지, Failed to make progress).
그래서 통 앞으로 가기 전에 '줄 사용권'을 얻고, 통에서 충분히 멀어지면 돌려준다.

각 로봇은 /apc/amr/bin_row (std_msgs/String '<robot_id>;<free|want|hold>') 로 자기 상태를
0.5 s 마다 알린다. 규칙:
1. 통으로 가려면 먼저 want 를 알리고 WANT_SETTLE_SEC 동안 기다린다 (서로의 want 가 도착할 시간)
2. 다른 로봇이 hold 중이 아니고, 나보다 이름이 앞선 로봇이 want 중이 아니면 hold → 출발
3. 통에서 release_distance 만큼 멀어지거나 적재 구역에 도착하면 free
PEER_TIMEOUT_SEC 동안 소식이 없는 로봇은 없는 것으로 본다 (꺼진 로봇 때문에 멈추지 않게).
"""
from __future__ import annotations

FREE = 'free'
WANT = 'want'
HOLD = 'hold'
STATES = (FREE, WANT, HOLD)

WANT_SETTLE_SEC = 1.0
PEER_TIMEOUT_SEC = 3.0


def encode(robot: str, state: str) -> str:
    return f'{robot};{state}'


def decode(data: str) -> tuple[str, str] | None:
    robot, _, state = data.partition(';')
    if not robot or state not in STATES:
        return None
    return robot, state


class BinRowLock:
    """통 앞 줄 사용권. now 는 초 단위 시각 (sim time)."""

    def __init__(self, robot: str) -> None:
        self.robot = robot
        self.state = FREE
        self.want_since: float | None = None
        self.peers: dict[str, tuple[str, float]] = {}   # 로봇 → (상태, 받은 시각)

    def on_peer(self, data: str, now: float) -> None:
        msg = decode(data)
        if msg is None or msg[0] == self.robot:
            return
        self.peers[msg[0]] = (msg[1], now)

    def _live_peers(self, now: float):
        for robot, (state, seen) in self.peers.items():
            if now - seen <= PEER_TIMEOUT_SEC:
                yield robot, state

    def holder(self, now: float) -> str | None:
        """지금 줄을 쓰는 다른 로봇 (없으면 None)."""
        for robot, state in self._live_peers(now):
            if state == HOLD:
                return robot
        return None

    def try_acquire(self, now: float) -> bool:
        """줄 사용권을 얻었으면 True. 못 얻으면 want 를 걸어 두고 False (다음 주기에 다시)."""
        if self.state == HOLD:
            return True
        if self.state != WANT:
            self.state = WANT
            self.want_since = now
            return False
        if now - self.want_since < WANT_SETTLE_SEC:
            return False
        for robot, state in self._live_peers(now):
            if state == HOLD or (state == WANT and robot < self.robot):
                return False
        self.state = HOLD
        return True

    def release(self) -> None:
        self.state = FREE
        self.want_since = None

    @property
    def message(self) -> str:
        return encode(self.robot, self.state)
