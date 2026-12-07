"""AMR 여러 대 파라미터 (ROS 의존 없음 — apc_bringup/apc_all.launch.py 가 사용).

네임스페이스를 붙인 노드(/amr_1/task_manager_node)는 zones.yaml 의 'task_manager_node:' 키와
이름이 맞지 않아 파라미터 파일을 그대로 넘기면 값이 안 들어간다 → 파일을 읽어 사전으로 넘긴다.
"""
from __future__ import annotations

ALL_ZONES = ['ZONE_A', 'ZONE_B', 'ZONE_C', 'ZONE_R']


def zones_params(zones_yaml: dict) -> dict:
    """zones.yaml 내용(yaml.safe_load 결과) → task_manager_node 파라미터 사전."""
    return dict(zones_yaml['task_manager_node']['ros__parameters'])


def robot_params(base: dict, fleet_yaml: dict, robot: str) -> dict:
    """zones.yaml 값(base) 위에 fleet.yaml 의 로봇 값을 덮어쓴 파라미터 + robot_id."""
    if robot not in fleet_yaml:
        raise KeyError(f'fleet.yaml 에 {robot} 설정이 없습니다 (로봇 수를 줄이거나 추가하세요)')
    params = dict(base)
    params.update(fleet_yaml[robot])
    params['robot_id'] = robot
    for key, value in params.items():          # [1, 0] 처럼 정수로 적어도 DOUBLE_ARRAY 로
        if key.endswith('_xy'):
            params[key] = [float(v) for v in value]
    return params


def check_fleet(fleet_yaml: dict, robots: list[str]) -> list[str]:
    """로봇들이 구역을 빠짐없이·겹치지 않게 나눠 맡는지. 문제 설명 목록 (없으면 [])."""
    problems = []
    owner: dict[str, str] = {}
    for robot in robots:
        for zone in fleet_yaml.get(robot, {}).get('zones', ALL_ZONES):
            if zone in owner:
                problems.append(f'{zone} 를 {owner[zone]} 와 {robot} 가 같이 맡음')
            owner.setdefault(zone, robot)
    for zone in ALL_ZONES:
        if zone not in owner:
            problems.append(f'{zone} 를 맡은 로봇이 없음')
    return problems
