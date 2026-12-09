cmake_minimum_required(VERSION 3.10)
project(apc_simulation)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# 파이썬 모듈(apc_simulation/) 설치
ament_python_install_package(${PROJECT_NAME})

# 노드 실행 파일 (ros2 run apc_simulation apple_spawner_node / amr_teleop / grade_monitor / apple_carrier / lane_sorter)
install(PROGRAMS scripts/apple_spawner_node scripts/amr_teleop scripts/grade_monitor
  scripts/apple_carrier scripts/lane_sorter
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch worlds config models maps
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_apple_factory test/test_apple_factory.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
  )
  # 사과 생성 간격 계산 (/clock 전 타이머 위상 문제 회귀 테스트)
  ament_add_pytest_test(test_spawn_schedule test/test_spawn_schedule.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
  )
  # AMR 키보드 조종 키 해석·정지 타이밍
  ament_add_pytest_test(test_teleop_keys test/test_teleop_keys.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
  )
  # 시점 따라가기 gz 명령 만들기
  ament_add_pytest_test(test_camera_follow test/test_camera_follow.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
  )
  # 판정·AMR 상태 한국어 표시
  ament_add_pytest_test(test_monitor_format test/test_monitor_format.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
  )
  # 월드 → Nav2 지도 (시작 위치·구역이 비어 있는지, maps/ 가 최신인지)
  ament_add_pytest_test(test_nav2_map test/test_nav2_map.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
  )
  # 등급별 4레인 분류 (레인 배치·판정↔사과 짝짓기·게이트 타이밍·통)
  ament_add_pytest_test(test_sort_lanes test/test_sort_lanes.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
  )
  # AMR 사과 운반 연출 (로봇 위 사과·구역 더미 위치, SDF)
  ament_add_pytest_test(test_apple_carry test/test_apple_carry.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
  )
  # 월드 → Nav2 지도 고르기 (apc_all amr_mock:=false)
  ament_add_pytest_test(test_nav_maps test/test_nav_maps.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
  )
  # AMR 여러 대 (로봇별 SDF 토픽·브리지·네임스페이스)
  ament_add_pytest_test(test_amr_fleet test/test_amr_fleet.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
  )
  # 월드 구역 좌표 ↔ apc_amr/config/zones.yaml 일치 검사
  ament_add_pytest_test(test_zones_consistency test/test_zones_consistency.py)
endif()

ament_package()
