#!/usr/bin/env bash
# PC(WSL) 개발 컨테이너 — Ubuntu 22.04 + ROS2 Humble
#
# 시뮬 개발 (컨테이너 1개 + 터미널 2~3개):
#   ./scripts/dev_container.sh sim-up          # 2026-smh-sim 생성·시작 (1회)
#   ./scripts/dev_container.sh sim-bringup spawn_pose:=out_fork view:=none
#   ./scripts/dev_container.sh sim-auto route_mode:=out forced_turn:=left viz:=lane
#   ./scripts/dev_container.sh sim-down        # 컨테이너 제거
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${ROOT}"
case "${1:-}" in
  build|install-gazebo) exec ./run.sh build ;;
esac
source scripts/compose_paths.sh

SIM_CONTAINER_NAME="${SMH_SIM_CONTAINER:-2026-smh-sim}"

setup_compose() {
  if ! command -v docker >/dev/null 2>&1; then
    cat >&2 <<'EOF'
[SEA-Me] docker 명령을 찾을 수 없습니다.

WSL2 + Docker Desktop 사용 시:
  1. Windows에서 Docker Desktop 실행
  2. Settings → Resources → WSL Integration
  3. 사용 중인 배포판(예: Ubuntu) 토글 ON → Apply & Restart
  4. WSL 터미널을 닫았다가 다시 열기

확인:
  docker --version
  docker compose version
  docker ps
EOF
    exit 1
  fi

  if ! docker info >/dev/null 2>&1; then
    cat >&2 <<'EOF'
[SEA-Me] Docker 데몬에 연결할 수 없습니다.

  - Docker Desktop이 Windows에서 실행 중인지 확인
  - WSL Integration이 이 배포판에 켜져 있는지 확인
  - 터미널 재시작 후: docker ps
EOF
    exit 1
  fi

  if docker compose version >/dev/null 2>&1; then
    COMPOSE=(docker compose)
    return 0
  fi

  if command -v docker-compose >/dev/null 2>&1 && docker-compose version >/dev/null 2>&1; then
    COMPOSE=(docker-compose)
    return 0
  fi

  cat >&2 <<'EOF'
[SEA-Me] docker compose / docker-compose를 사용할 수 없습니다.

Docker Desktop을 최신으로 업데이트하거나 WSL Integration을 다시 켜 주세요.
확인: docker compose version
EOF
  exit 1
}

setup_compose

READONLY_BUILD_SIM='
set -eo pipefail
./scripts/init_workspace.sh
bash scripts/runtime.sh pc build
'

SIM_EXEC_PREAMBLE='
set +u
source /workspace/scripts/sim_gpu_env.sh 2>/dev/null || true
source /opt/ros/humble/setup.bash
if [ -f /workspace/install/setup.bash ]; then source /workspace/install/setup.bash; fi
'

# bash -lc "…${READONLY_BUILD_SIM}…" 는 스크립트 안의 set 이 $s 로 잘려 et 가 됨 → stdin 으로 전달

run_dev() {
  "${COMPOSE[@]}" run --rm dev "$@"
}

ensure_sim_display() {
  if [ -z "${DISPLAY:-}" ]; then
    export DISPLAY=:0
  fi
}

sim_container_running() {
  docker ps --format '{{.Names}}' | grep -qx "${SIM_CONTAINER_NAME}"
}

sim_container_exists() {
  docker ps -a --format '{{.Names}}' | grep -qx "${SIM_CONTAINER_NAME}"
}

sim_up() {
  local quiet="${1:-}"
  ensure_sim_display
  ensure_gazebo
  if sim_container_running; then
    echo "[SEA-Me] ${SIM_CONTAINER_NAME} already running"
    return 0
  fi
  if sim_container_exists; then
    docker start "${SIM_CONTAINER_NAME}" >/dev/null
    echo "[SEA-Me] Started ${SIM_CONTAINER_NAME}"
    return 0
  fi
  "${COMPOSE[@]}" run -d --name "${SIM_CONTAINER_NAME}" sim sleep infinity >/dev/null
  echo "[SEA-Me] Created ${SIM_CONTAINER_NAME}"
  if [ -z "${quiet}" ]; then
    cat <<EOF

다음 단계:
  터미널1  ./scripts/dev_container.sh sim-bringup spawn_pose:=out_fork

  터미널2  ./scripts/dev_container.sh sim-auto route_mode:=out
           # Ctrl+C 후 재실행으로 자율만 껐다켜기 (Gazebo 유지)

  종료     ./scripts/dev_container.sh sim-down
EOF
  fi
}

sim_down() {
  if sim_container_exists; then
    docker rm -f "${SIM_CONTAINER_NAME}" >/dev/null
    echo "[SEA-Me] Removed ${SIM_CONTAINER_NAME}"
  else
    echo "[SEA-Me] ${SIM_CONTAINER_NAME} not found"
  fi
}

sim_exec_launch() {
  local launch_pkg="$1"
  local launch_file="$2"
  shift 2
  local remote="/tmp/smh-launch-$$.sh"
  sim_up quiet
  {
    printf '%s\n' "$READONLY_BUILD_SIM"
    printf '%s\n' "$SIM_EXEC_PREAMBLE"
    printf 'exec ros2 launch %q %q' "$launch_pkg" "$launch_file"
    if [ "$#" -gt 0 ]; then
      printf ' %q' "$@"
    fi
    printf '\n'
  } | docker exec -i "${SIM_CONTAINER_NAME}" tee "${remote}" > /dev/null
  # stdin 파이프와 -t 는 함께 쓸 수 없음 → 파일로 쓴 뒤 -it 로 실행
  if [ -t 0 ]; then
    docker exec -it "${SIM_CONTAINER_NAME}" bash "${remote}"
  else
    docker exec -i "${SIM_CONTAINER_NAME}" bash "${remote}"
  fi
  docker exec -i "${SIM_CONTAINER_NAME}" rm -f "${remote}" 2>/dev/null || true
}

ensure_gazebo() {
  if "${COMPOSE[@]}" run --rm dev bash -lc 'command -v gzserver >/dev/null 2>&1 || command -v gazebo >/dev/null 2>&1'; then
    return 0
  fi
  ./run.sh build
}

run_in_sim_or_dev() {
  local script="$1"
  if sim_container_running; then
    printf '%s\n' "$script" | docker exec -i "${SIM_CONTAINER_NAME}" bash -s
  else
    printf '%s\n' "$script" | "${COMPOSE[@]}" run -T --rm dev bash -s
  fi
}

run_build_sim() {
  run_in_sim_or_dev "${READONLY_BUILD_SIM}"
}

usage() {
  cat <<EOF
Usage: ./scripts/dev_container.sh <command>

시뮬 개발 (컨테이너 1개: ${SIM_CONTAINER_NAME}):
  sim-up           시뮬 컨테이너 생성·시작 (백그라운드, sleep)
  sim-down         시뮬 컨테이너 중지·삭제
  sim-bringup      build-sim + Gazebo only (Ctrl+C → Gazebo만 종료)
  sim-auto         자율 스택만 (joystick+inference+인지창). bringup 위에서 껐다켜기
  teleport         bringup 유지한 채 spawn_poses.yaml 프리셋으로 LIMO 텔레포트
  lane-tune        인지 모드 튜너 안내 (Gazebo 미기동 — bringup 후 컨테이너에서 실행)
  sim              build-sim + 올인원 자율 (bringup+stack) — 실험용으로는 sim-auto 권장
  sim-manual       build-sim + 수동주행 launch
  verify-sim       토픽 검증 (bringup 실행 중)

워크스페이스 (${SIM_CONTAINER_NAME} 실행 중이면 같은 컨테이너, 없으면 일회성 dev):
  init             D-Racer-Kit clone + 링크
  build-sim        dracer_sim + inference colcon build
  build-inference  inference만 colcon build
  check            CI와 동일 inference.pipeline 검증

이미지·호스트 (컨테이너 밖):
  build            Docker 이미지 빌드 (Dockerfile)
  install-gazebo   Gazebo 1회 설치 (이미지에 반영)
  check-gpu        GPU 렌더링 확인

Examples:
  ./scripts/dev_container.sh sim-up
  ./scripts/dev_container.sh sim-bringup spawn_pose:=out_fork
./scripts/dev_container.sh sim-auto route_mode:=out
./scripts/dev_container.sh sim-auto route_mode:=in forced_turn:=left
./scripts/dev_container.sh teleport --list
./scripts/dev_container.sh teleport out_fork
  docker exec -it ${SIM_CONTAINER_NAME} bash
  ./scripts/dev_container.sh sim-bringup use_camera_view:=false headless:=true
  # 인지 검증 (Gazebo 재기동 금지):
  #   source /opt/ros/humble/setup.bash && source install/setup.bash
  #   python3 scripts/vision_tune/tune_lane_detect.py --mode white
EOF
}

cmd="${1:-help}"

case "${cmd}" in
  sim-up)
    sim_up
    ;;
  sim-down)
    sim_down
    ;;
  init)
    run_in_sim_or_dev '
      set -eo pipefail
      ./scripts/init_workspace.sh
    '
    ;;
  build-inference)
    run_in_sim_or_dev '
      set -eo pipefail
      ./scripts/init_workspace.sh
      set +u
      source /opt/ros/humble/setup.bash
      set -u
      colcon build --symlink-install --packages-up-to inference
    '
    ;;
  build-sim)
    run_build_sim
    ;;
  check)
    run_in_sim_or_dev '
      set -eo pipefail
      ./scripts/init_workspace.sh
      set +u
      source /opt/ros/humble/setup.bash
      set -u
      colcon build --symlink-install --packages-up-to inference
      set +u
      source install/setup.bash
      set -u
      python3 -c "from inference.pipeline import MainPlanner, fuse_control; print(\"ok\")"
    '
    ;;
  sim-bringup)
    ensure_sim_display
    shift || true
    sim_exec_launch dracer_sim sim_bringup.launch.py "$@"
    ;;
  teleport)
    shift || true
    if ! sim_container_running; then
      echo "[SEA-Me] ${SIM_CONTAINER_NAME} 이 없습니다. sim-up → sim-bringup 후 사용하세요." >&2
      exit 1
    fi
    # bash -c 뒤 첫 인자는 $0, 나머지는 $@ — 호스트 argv를 그대로 전달
    docker exec -i "${SIM_CONTAINER_NAME}" bash -c "
${SIM_EXEC_PREAMBLE}
set -euo pipefail
cd /workspace
exec python3 scripts/teleport_spawn_pose.py \"\$@\"
" teleport "$@"
    ;;
  lane-tune)
    cat <<EOF
[SEA-Me] 인지 모드 튜너 — Gazebo를 이 명령으로 켜지 않습니다.

  터미널1:  ./scripts/dev_container.sh sim-bringup
  터미널2:  docker exec -it ${SIM_CONTAINER_NAME} bash
            source /opt/ros/humble/setup.bash && source install/setup.bash
            python3 scripts/vision_tune/tune_lane_detect.py
            # 기본 모드=dash (Phase A). c/SPACE=로그 저장 → data/captures/lane_tune_logs/

  Phase A: 키 2–3 (yellow/dash) → 4가닥 점선·실선이 깨끗할 때까지
  Phase B: 4–5  · Phase C: 6–8 fork 분리 (A 이후에만)
  문서: docs/lane-perception-topic.md §6.2 · scripts/vision_tune/README.md

  ❌ LANE_VISUALIZE=… ros2 launch dracer_sim sim_auto_driving.launch.py
     (bringup이 이미 있으면 Gazebo가 하나 더 뜸)
  ✅ bringup 위: ./scripts/dev_container.sh sim-auto route_mode:=out
EOF
    ;;
  sim-auto)
    ensure_sim_display
    shift || true
    if ! sim_container_running; then
      echo "[SEA-Me] ${SIM_CONTAINER_NAME} 이 없습니다. sim-up → sim-bringup 후 사용하세요." >&2
      exit 1
    fi
    # Launch file / entrypoint changes need one colcon; .py with symlink is live after that.
    # control_bridge lives in bringup — restart T1 after bridge changes or stop won't work.
    remote="/tmp/smh-auto-$$.sh"
    {
      printf '%s\n' "$SIM_EXEC_PREAMBLE"
      printf 'set -euo pipefail\ncd /workspace\n'
      printf 'exec ros2 launch dracer_sim sim_auto_stack.launch.py'
      if [ "$#" -gt 0 ]; then
        printf ' %q' "$@"
      fi
      printf '\n'
    } | docker exec -i "${SIM_CONTAINER_NAME}" tee "${remote}" > /dev/null
    set +e
    if [ -t 0 ]; then
      docker exec -e DISPLAY="${DISPLAY:-:0}" -it "${SIM_CONTAINER_NAME}" bash "${remote}"
    else
      docker exec -e DISPLAY="${DISPLAY:-:0}" -i "${SIM_CONTAINER_NAME}" bash "${remote}"
    fi
    auto_rc=$?
    set -e
    # Best-effort stop even if destroy_node did not run (Ctrl+C / kill).
    docker exec -i "${SIM_CONTAINER_NAME}" bash -c "
${SIM_EXEC_PREAMBLE}
cd /workspace
for _ in 1 2 3 4 5; do
  ros2 topic pub --once /control control_msgs/msg/Control \
    '{header: {frame_id: base_link}, steering: 0.0, throttle: 0.0}' >/dev/null 2>&1 || true
  ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
    '{linear: {x: 0.0}, angular: {z: 0.0}}' >/dev/null 2>&1 || true
done
" 2>/dev/null || true
    docker exec -i "${SIM_CONTAINER_NAME}" rm -f "${remote}" 2>/dev/null || true
    exit "${auto_rc}"
    ;;
  sim)
    ensure_sim_display
    sim_exec_launch dracer_sim sim_auto_driving.launch.py
    ;;
  sim-manual)
    ensure_sim_display
    sim_exec_launch dracer_sim sim_manual_driving.launch.py
    ;;
  check-gpu)
    bash "${ROOT}/scripts/check_sim_gpu.sh"
    ;;
  verify-sim)
    bash "${ROOT}/scripts/verify_sim.sh"
    ;;
  shell|sim-shell|sim-exec|check-rviz)
    echo "[SEA-Me] '${cmd}' 는 제거되었습니다." >&2
    echo "  시뮬: ./scripts/dev_container.sh sim-up → sim-bringup" >&2
    echo "  셸:  docker exec -it ${SIM_CONTAINER_NAME} bash" >&2
    echo "  빌드: ./scripts/dev_container.sh build-sim" >&2
    exit 1
    ;;
  help|-h|--help)
    usage
    ;;
  *)
    run_in_sim_or_dev "set -eo pipefail
$*"
    ;;
esac
