#!/usr/bin/env bash
# =============================================================================
# Smart APC 전체 실행 스크립트 — 환경 설정부터 launch 까지 한 번에
#
# 사용법 (저장소 루트에서):
#   bash scripts/run_apc.sh                     # 기본 월드 + 실제 YOLO 판정 + 바로 키보드로 로봇 조종
#   bash scripts/run_apc.sh --auto              # Nav2 자동 운반 (판정 → 구역 하역 → 복귀), 이 터미널은 한국어 모니터
#   bash scripts/run_apc.sh --auto --preview    # 시연: 창고 배경 월드에서 자동 운반
#   bash scripts/run_apc.sh --auto --amrs 2     # AMR 2대 (1번: 특·상, 2번: 보통·비상품)
#   bash scripts/run_apc.sh --no-teleop         # 키보드 조종 없이 launch 로그를 이 터미널에 출력
#   bash scripts/run_apc.sh --preview           # 창고 배경 월드 (시연용, 더 무거움)
#   bash scripts/run_apc.sh --mock-vision       # YOLO 없이 무작위 등급 (모델 파일 없을 때)
#   bash scripts/run_apc.sh --build             # 실행 전에 colcon build 먼저
#   bash scripts/run_apc.sh --headless          # Gazebo 창 없이 (카메라는 동작)
#   bash scripts/run_apc.sh --sphere            # 사과를 단색 구로 (기본은 ycb 실제 사과 모양)
#   bash scripts/run_apc.sh --preview --build   # 옵션은 여러 개 같이 사용 가능
#   bash scripts/run_apc.sh -- spawn_apples:=false  # -- 뒤는 launch 인자로 그대로 전달
#   bash scripts/run_apc.sh --accurate          # 속도 설정 끄기: 물리 스텝 1 ms, YOLO 스레드 제한 없음
#   bash scripts/run_apc.sh --step 0.0015 --yolo-threads 4  # 물리 스텝·YOLO CPU 스레드 수 직접 지정
#
# 키보드 조종 (기본): 시뮬이 켜지면 이 터미널에서 바로 로봇을 움직일 수 있음
#   w/↑ 앞  s/↓ 뒤  a/← 왼쪽  d/→ 오른쪽  (누르고 있는 동안만)  space 정지  f 시점 따라가기(풀기: Gazebo 창에서 Esc)
#   q 또는 Ctrl+C → 조종과 시뮬 모두 종료.  launch 로그는 log/run_apc/ 에 저장
#
# 속도: 기본으로 물리 스텝 2 ms + YOLO CPU 스레드 2개 (12-02 실측: 배경 월드 실제 속도 0.09 → 0.24,
#        판정·분류 품질 그대로. 0.003 은 더 빠르지 않음)
#   --step S           : 시작 후 Gazebo 물리 스텝을 S 초로 (gz service set_physics, 월드 파일은 1 ms)
#   --yolo-threads N   : YOLO(torch) CPU 스레드 수 (OMP/MKL_NUM_THREADS), 0 = 제한 없음
#   --accurate         : 둘 다 끔 (물리 1 ms, 스레드 제한 없음) — 물리 동작을 정밀하게 볼 때
#
# 자동 운반 (--auto): AMR 을 Nav2 로 실제 주행 (apc_all amr_mock:=false → 🅑 nav2.launch.py)
#   월드에 맞는 지도(apc_simulation/maps/*.yaml) 자동 선택, 키보드 조종은 꺼짐(같은 /cmd_vel 충돌 방지)
#   이 터미널에는 grade_monitor (판정·AMR 상태·운반 완료 누적) 가 뜸. Nav2 준비까지 20~40초 걸림
#
# 하는 일:
#   1. ROS 2 Lyrical, .venv, install/setup.bash 를 source
#   2. WSL 이면 Gazebo GPU 렌더링 환경변수 설정 (없으면 카메라 영상이 검게 나옴)
#   3. 이전 실행에서 남은 Gazebo 프로세스가 있으면 경고
#   4. 비전 모델(apple_grader.pt)이 없으면 자동으로 --mock-vision 으로 전환
#   5. ros2 launch apc_bringup apc_all.launch.py 실행
#      (항상 백그라운드 새 세션으로 띄우고 이 터미널은 키보드 조종 / 모니터(--auto) / 로그(--no-teleop))
#
# 판정 결과 보기 (새 터미널, 한국어):
#   source /opt/ros/lyrical/setup.bash && source ~/apc_ws/install/setup.bash
#   ros2 run apc_simulation grade_monitor
# 종료: Ctrl+C  (끝날 때 'Segmentation fault (exit 139)' 는 Gazebo 자체 현상이라 무시)
# =============================================================================
set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MODEL_PATH="${HOME}/apc_ws/models/apple_grader.pt"   # grader_node 의 model_path 기본값과 같음

usage() {
  sed -n '5,33p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
  exit "${1:-0}"
}

# ---------- 옵션 ----------
WORLD="apc_world.sdf"
VISION_MOCK="false"
HEADLESS="false"
APPLE_MODEL="ycb"
DO_BUILD=0
TELEOP=1
AMR_MOCK="true"
PHYS_STEP="0.002"      # 기본: 빠르게 (--accurate 로 끔)
YOLO_THREADS="2"
AMR_COUNT="1"
EXTRA_ARGS=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --preview)     WORLD="apc_world_v2_preview.sdf" ;;
    --mock-vision) VISION_MOCK="true" ;;
    --headless)    HEADLESS="true" ;;
    --sphere)      APPLE_MODEL="sphere" ;;
    --build)       DO_BUILD=1 ;;
    --no-teleop)   TELEOP=0 ;;
    --auto)        AMR_MOCK="false" ;;
    --fast)        PHYS_STEP="0.002" ;;   # (예전 옵션, 지금은 기본값)
    --accurate)    PHYS_STEP="0.001"; YOLO_THREADS="0" ;;
    --step)        PHYS_STEP="${2:?--step 뒤에 초 단위 값 (예: 0.002)}"; shift ;;
    --yolo-threads) YOLO_THREADS="${2:?--yolo-threads 뒤에 개수 (예: 2)}"; shift ;;
    --amrs)        AMR_COUNT="${2:?--amrs 뒤에 로봇 수 (예: 2)}"; shift ;;
    -h|--help)     usage 0 ;;
    --)            shift; EXTRA_ARGS=("$@"); break ;;
    *) echo "❌ 모르는 옵션: $1" >&2; usage 1 ;;
  esac
  shift
done

cd "$ROOT"

# ---------- ROS 2 / venv ----------
if [[ ! -f /opt/ros/lyrical/setup.bash ]]; then
  echo "❌ ROS 2 Lyrical 이 없습니다 → bash scripts/setup_ros2_lyrical.sh" >&2
  exit 1
fi
set +u
# shellcheck disable=SC1091
source /opt/ros/lyrical/setup.bash
if [[ -f .venv/bin/activate ]]; then
  # shellcheck disable=SC1091
  source .venv/bin/activate
else
  echo "⚠️  .venv 없음 → 실제 비전에는 bash scripts/setup_python_env.sh 필요" >&2
fi

if [[ "$DO_BUILD" -eq 1 ]]; then
  echo "🔨 빌드 중 (python -m colcon build --symlink-install)..."
  python -m colcon build --symlink-install
fi
if [[ ! -f install/setup.bash ]]; then
  echo "❌ install/setup.bash 없음 → --build 를 붙여 다시 실행하세요" >&2
  exit 1
fi
# shellcheck disable=SC1091
source install/setup.bash

# ---------- WSL GPU 렌더링 (이미 설정돼 있으면 그 값 유지) ----------
if grep -qi microsoft /proc/version 2>/dev/null; then
  export GALLIUM_DRIVER="${GALLIUM_DRIVER:-d3d12}"
  if command -v nvidia-smi >/dev/null 2>&1; then
    export MESA_D3D12_DEFAULT_ADAPTER_NAME="${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}"
  fi
  export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}"
fi

# ---------- 이전 실행 잔여 프로세스 ----------
if pgrep -f "gz sim|gz-sim-main" >/dev/null 2>&1; then
  echo "⚠️  이전에 실행한 Gazebo 가 아직 살아 있습니다 (속도 저하·토픽 꼬임 원인)." >&2
  echo "    정리하려면: pkill -f gz-sim-main; pkill -f 'gz sim'" >&2
fi

# ---------- 비전 모델 ----------
if [[ "$VISION_MOCK" == "false" && ! -f "$MODEL_PATH" ]]; then
  echo "⚠️  비전 모델이 없습니다: $MODEL_PATH" >&2
  echo "    공유 드라이브 models/apple_grader.pt 를 받아 위 위치에 두세요. 이번엔 --mock-vision 으로 실행합니다." >&2
  VISION_MOCK="true"
fi

# ---------- 속도 옵션 ----------
if [[ "$YOLO_THREADS" != "0" ]]; then
  # torch(YOLO)·numpy 가 CPU 코어를 다 쓰지 않게 → Gazebo 물리·렌더링 몫 확보
  export OMP_NUM_THREADS="$YOLO_THREADS" MKL_NUM_THREADS="$YOLO_THREADS"
fi
if [[ "$PHYS_STEP" != "0.001" ]]; then
  # Gazebo 가 뜬 뒤 물리 스텝 변경 (월드 파일은 그대로 1 ms). 최대 90초 재시도
  (
    for _ in $(seq 1 90); do
      if gz service -s /world/apc_world/set_physics --reqtype gz.msgs.Physics \
           --reptype gz.msgs.Boolean --timeout 2000 \
           --req "max_step_size: ${PHYS_STEP}, real_time_factor: 1.0" 2>/dev/null \
           | grep -q "data: true"; then
        echo "⚡ Gazebo 물리 스텝 ${PHYS_STEP}s 적용 (기본 0.001s)" >&2
        exit 0
      fi
      sleep 1
    done
    echo "⚠️  물리 스텝 변경 실패 (gz service set_physics 응답 없음)" >&2
  ) &
fi

# ---------- 실행 ----------
LAUNCH_ARGS=(world:="$WORLD" headless:="$HEADLESS" apple_model:="$APPLE_MODEL"
             vision_mock:="$VISION_MOCK" amr_mock:="$AMR_MOCK" amr_count:="$AMR_COUNT"
             "${EXTRA_ARGS[@]}")
# 로봇을 안 띄우면 조종할 것이 없음
for a in "${EXTRA_ARGS[@]}"; do
  [[ "$a" == "spawn_amr:=false" ]] && TELEOP=0
done
# 키보드 입력을 받을 수 없는 환경(파이프·원격 실행 등)이면 조종 끔
[[ -t 0 ]] || TELEOP=0
# 이 터미널에 띄울 것: teleop(키보드 조종) / monitor(자동 운반 모니터) / 없음(launch 로그)
FRONT="none"
if [[ "$TELEOP" -eq 1 ]]; then
  FRONT=$([[ "$AMR_MOCK" == "false" ]] && echo monitor || echo teleop)
fi

echo "🚀 월드=${WORLD}  비전=$([[ $VISION_MOCK == true ]] && echo mock || echo YOLO)  " \
     "AMR=$([[ $AMR_MOCK == true ]] && echo mock || echo 'Nav2 자동') ${AMR_COUNT}대  사과=${APPLE_MODEL}  headless=${HEADLESS}"
echo "   속도: 물리 스텝=${PHYS_STEP}s  YOLO 스레드=$([[ $YOLO_THREADS == 0 ]] && echo '제한 없음' || echo "$YOLO_THREADS")" \
     "$([[ $PHYS_STEP == 0.002 && $YOLO_THREADS == 2 ]] && echo '(기본, --accurate 로 끔)')"
if [[ "$FRONT" != "monitor" ]]; then
  echo "   판정 결과(한국어): 새 터미널에서 ros2 run apc_simulation grade_monitor"
fi

# ---------- 시뮬은 항상 백그라운드 (새 세션), 이 터미널은 조종·모니터·로그 ----------
# 예전에는 조종 없이(--no-teleop) 실행하면 ros2 launch 를 그대로 exec 했는데, 종료 신호를 받은 launch 가
# "This event loop is already running" 오류로 멈춰 30분 넘게 안 꺼지는 일이 있었음 (12-03, 4회 연속)
# → 모든 모드에서 같은 cleanup(단계별 종료 + 시간 제한)으로 정리
LOG_DIR="$ROOT/log/run_apc"          # log/ 는 커밋 제외 폴더
mkdir -p "$LOG_DIR"
LOG_FILE="$LOG_DIR/$(date +%Y%m%d_%H%M%S).log"
ln -sfn "$LOG_FILE" "$LOG_DIR/latest.log"

# 종료 순서: ros2 launch 는 SIGINT(Ctrl+C)를 받아야 하위 노드·Gazebo 를 차례로 정리함
#   (SIGTERM 은 "orphaned processes" 경고만 남기고 launch 혼자 끝남 — 12-03 실측, 자식 전부 고아)
# sigterm/sigkill_timeout: launch 가 하위 노드에 SIGINT 뒤 SIGTERM·SIGKILL 을 보내기까지 기다리는 시간(기본 5 s)
# setsid: 새 세션 → 이 터미널의 Ctrl+C 가 노드에 직접(두 번) 가지 않게 하고, 종료는 아래 cleanup 이 한 번만 담당
# python3 -c ... execvp: 백그라운드·비대화형으로 시작된 프로세스는 SIGINT 가 '무시'로 물려받아질 수 있어
#   (bash 는 이를 되돌리지 못함) launch 직전에 SIGINT 를 기본 동작으로 되돌리고 실행
setsid python3 -c 'import os, signal, sys; signal.signal(signal.SIGINT, signal.SIG_DFL); os.execvp(sys.argv[1], sys.argv[1:])' \
  ros2 launch apc_bringup apc_all.launch.py "${LAUNCH_ARGS[@]}" \
  sigterm_timeout:=3 sigkill_timeout:=3 >"$LOG_FILE" 2>&1 &
LAUNCH_PID=$!

group_alive() { kill -0 -- "-$LAUNCH_PID" 2>/dev/null; }
launch_alive() { kill -0 "$LAUNCH_PID" 2>/dev/null; }

# 세션 안 남은 프로세스 이름 (강제 종료 때 무엇이 안 꺼졌는지 보여 줌)
survivors() { ps -o comm= -s "$LAUNCH_PID" 2>/dev/null | sort | uniq -c | tr -s ' ' | paste -sd ',' -; }

wait_until() {                               # wait_until <검사 함수> <최대 초>
  local i
  for ((i = 0; i < $2 * 2; i++)); do
    "$1" || return 0
    sleep 0.5
  done
  return 1
}

cleanup() {
  trap - EXIT INT TERM
  if group_alive; then
    # 로봇이 늘면 노드(Nav2 등)도 늘어 정리에 더 걸림 → 대기 시간을 로봇 수만큼 늘림
    local extra=$(( (AMR_COUNT > 1 ? AMR_COUNT - 1 : 0) ))
    local launch_wait=$(( 12 + 8 * extra )) step_wait=$(( 3 + 2 * extra ))
    echo "⏹  시뮬 종료 중... (보통 5~10초, 최대 약 $(( launch_wait + 2 + 2 * step_wait ))초)"
    # 1) Ctrl+C 와 같은 SIGINT 를 launch 에 → launch 가 노드에 SIGINT → 3 s → SIGTERM → 3 s → SIGKILL
    kill -INT "$LAUNCH_PID" 2>/dev/null || true
    wait_until launch_alive "$launch_wait" || true   # launch 가 끝나면 바로 다음 단계로
    wait_until group_alive 2 || true
    # 2) 남은 프로세스(launch 가 멈췄거나 정리 못 한 것)에 세션 전체 SIGINT → SIGTERM
    if group_alive; then
      echo "   남은 프로세스 정리 중: $(survivors)"
      kill -INT -- "-$LAUNCH_PID" 2>/dev/null || true
      wait_until group_alive "$step_wait" || true
      if group_alive; then
        kill -TERM -- "-$LAUNCH_PID" 2>/dev/null || true
        wait_until group_alive "$step_wait" || true
      fi
    fi
    # 3) 그래도 남으면 강제 종료
    if group_alive; then
      echo "   강제 종료 (SIGKILL): $(survivors)"
      kill -KILL -- "-$LAUNCH_PID" 2>/dev/null || true
    fi
  fi
  echo "   launch 로그: $LOG_FILE"
}
trap cleanup EXIT
# Ctrl+C(대화형) 또는 kill -TERM <run_apc.sh PID>(다른 프로그램에서 종료할 때) → cleanup
trap 'exit 130' INT TERM

echo "   launch 로그: $LOG_FILE  (다른 터미널에서 보기: tail -f $LOG_DIR/latest.log)"
case "$FRONT" in
  monitor) echo "⏳ 시뮬·Nav2 시작 중... Nav2 가 준비되면(20~40초) 로봇이 스스로 움직입니다. 종료: Ctrl+C" ;;
  teleop)  echo "⏳ 시뮬 시작 중... (Gazebo 창이 뜨면 이 터미널을 클릭하고 키를 누르세요)" ;;
  *)       echo "⏳ 시뮬 시작 중... 아래에 launch 로그를 보여 줍니다. 종료: Ctrl+C (다른 프로그램에서는 kill -TERM $$)" ;;
esac
sleep 3
if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
  echo "❌ 시뮬이 바로 종료됐습니다. 로그 마지막 부분:" >&2
  tail -n 30 "$LOG_FILE" >&2
  exit 1
fi

set +e
case "$FRONT" in
  monitor) ros2 run apc_simulation grade_monitor ;;
  teleop)  # 로봇 여러 대면 1번 로봇(/amr_1/cmd_vel)을 조종
           if [[ "$AMR_COUNT" -gt 1 ]]; then
             ros2 run apc_simulation amr_teleop --ros-args -p cmd_vel_topic:=/amr_1/cmd_vel
           else
             ros2 run apc_simulation amr_teleop
           fi ;;
  *)       # launch 가 끝날 때까지 로그를 이 터미널에 (launch 가 스스로 끝나면 같이 끝남)
           tail -n +1 -f --pid="$LAUNCH_PID" "$LOG_FILE" & TAIL_PID=$!
           wait "$TAIL_PID" ;;
esac
set -e
