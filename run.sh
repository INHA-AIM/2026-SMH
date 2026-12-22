#!/usr/bin/env bash
set -eo pipefail
usage() {
  cat <<'HELP'
./run.sh build                         PC Docker 또는 D3-G 네이티브 빌드
./run.sh sim [--headless] [--verify [--seconds 30]] [route_mode:=out] [spawn_pose:=start]
./run.sh sim --headless --verify-route [--seconds 45] [--capture] [route_mode:=in] [spawn_pose:=inout_fork]
./run.sh sim --headless --verify-roundabout [--seconds 150] [--capture] [spawn_pose:=in_roundabout_entry]
./run.sh sim --headless --verify-course [--seconds 240] [--capture] [route_mode:=in]
  경로 검증 옵션 [--lateral-cm 5] [--heading-deg -5]  양수는 왼쪽 이동, 반시계 회전
./run.sh replay out_cam [--stride 3] [--limit 100] [--debug] [--route out]
./run.sh replay in_cam --roundabout [--tracking-only] [--debug] [--profile]
./run.sh replay ../data/bags/bag_auto_20260716_004154 [--tracking-only]
./run.sh real [--enable-motion] [--route in|out]   D3-G 전용, 기본 관찰
./run.sh test
Replay 별칭: in out in_cam out_cam sign_left sign_right
종료 Ctrl+C. 실차 구동은 전원 차단이 가능한 고정 거치대에서만 허용.
HELP
}
fail() { echo "SEA:ME — $*" >&2; exit 1; }
cmd=${1:-help}
case "$cmd" in
  help|-h|--help) usage; exit ;;
  build|test|sim|real|replay) shift ;;
  *) usage >&2; exit 2 ;;
esac
invocation=$PWD
cd "$(dirname "${BASH_SOURCE[0]}")"
repo=$(git rev-parse --show-toplevel) || exit 1
repo=$(realpath -e -- "$repo") || exit 1
[[ -d "$repo" && "$repo" == "$(pwd -P)" ]] || fail 'Git 루트를 확인하세요.'
require_file() {
  local path
  path=$(realpath -e -- "$1") || exit 1
  [[ -f "$path" ]] || fail "파일 필요 $path"
}
require_dir() {
  local path
  path=$(realpath -e -- "$1") || exit 1
  [[ -d "$path" ]] || fail "디렉터리 필요 $path"
  printf '%s\n' "$path"
}
for f in scripts/runtime.sh config/main_planner.yaml config/lane_vision.yaml config/vehicle_config.yaml; do
  require_file "$repo/$f"
done
board=false
if [[ $(uname -m) == aarch64 && -f /opt/ros/humble/setup.bash ]]; then board=true; fi
if [[ $cmd == real && $board == false ]]; then fail 'real은 ROS 2 Humble D3-G에서 실행하세요.'; fi
if [[ $cmd == build ]]; then
  [[ $# == 0 ]] || fail 'build 인자 오류'
  ./scripts/init_workspace.sh
else
  require_file "$repo/install/setup.bash"
fi
if [[ $cmd == replay ]]; then
  [[ $# -ge 1 && -n $1 ]] || fail '세션 이름 또는 bag 디렉터리가 필요합니다.'
  require_file "$repo/tools/bag_paths.py"
  require_file "$repo/tools/replay.py"
  require_file "$repo/tools/replay_debug.py"
  require_file "$repo/tools/replay_metrics.py"
  require_file "$repo/tools/replay_profile.py"
  session=$1
  shift
  if [[ $session = /* || $session = */* || -d "$invocation/$session" ]]; then
    [[ $session = /* ]] || session="$invocation/$session"
    bag=$(require_dir "$session")
  else
    data=$(require_dir "${SMH_DATA:-$repo/../data}")
    require_file "$data/bags/sessions.csv"
    folder=$(python3 tools/bag_paths.py "$session" "$data/bags")
    bag=$(require_dir "$folder")
    [[ $bag == "$data"/bags/* ]] || fail "잘못된 bag 경로 $bag"
  fi
  require_file "$bag/metadata.yaml"
  for db in "$bag"/*.db3; do require_file "$db"; done
  if $board; then set -- "$bag" "$@"; fi
fi
if $board; then
  [[ $cmd != sim ]] || fail 'sim은 PC 전용입니다.'
  exec bash scripts/runtime.sh board "$cmd" "$@"
fi

require_file "$repo/Dockerfile"
image=smh-integration:humble
options=(--rm --init --network none --user "$(id -u):$(id -g)" -e HOME=/tmp
         -e ROS_DOMAIN_ID=71 -e ROS_LOCALHOST_ONLY=1 -e OPENBLAS_NUM_THREADS=1
         --mount "type=bind,src=$repo,dst=/workspace" -w /workspace)
if [[ $cmd == replay ]]; then
  session="/input_bag/${bag##*/}"
  options+=(--mount "type=bind,src=$bag,dst=$session,readonly")
  set -- "$session" "$@"
elif [[ $cmd == sim ]]; then
  options+=(--user nobody -e PYTHONDONTWRITEBYTECODE=1 -e ALSOFT_DRIVERS=null -e GAZEBO_MODEL_DATABASE_URI= -e LP_NUM_THREADS=4 -e LIBGL_ALWAYS_SOFTWARE=1 -e QT_X11_NO_MITSHM=1)
  check=${1:-}
  if [[ $check == --headless ]]; then check=${2:-}; fi
  if [[ $check == --verify-route || $check == --verify-roundabout || $check == --verify-course ]]; then
    if [[ $check == --verify-course ]]; then
      for f in tools/course_check.py data/out_best_route/reference_segments.json vendor/limo_car/gazebo/ackermann.xacro; do
        require_file "$repo/$f"
      done
    fi
    for f in tools/sim_probe.py tools/route_check.py src/dracer_sim/config/{track_plane,spawn_poses}.yaml \
             src/dracer_sim/models/track_plane/materials/textures/track_cw_real.png; do
      require_file "$repo/$f"
    done
    mkdir -p runs/sim
    result=$(mktemp -d "runs/sim/$(date +%Y%m%d-%H%M%S)-XXXXXX")
    chmod 2770 "$result"
    options+=(--group-add "$(id -g)" -e "SMH_ROUTE_RESULT=$result")
    echo "$result"
  fi
  if [[ ${1:-} != --headless ]]; then
    sockets=$(require_dir /tmp/.X11-unix)
    [[ -n ${DISPLAY:-} ]] || fail 'DISPLAY가 없습니다. ./run.sh sim --headless'
    options+=(-e DISPLAY --mount "type=bind,src=$sockets,dst=/tmp/.X11-unix,readonly")
    if [[ -n ${XAUTHORITY:-} ]]; then
      auth=$(realpath -e -- "$XAUTHORITY")
      require_file "$auth"
      options+=(-e XAUTHORITY=/tmp/.Xauthority --mount "type=bind,src=$auth,dst=/tmp/.Xauthority,readonly")
    fi
  fi
fi
if [[ $cmd == build ]]; then
  docker build --build-arg "UBUNTU_MIRROR=${UBUNTU_MIRROR:-https://mirror.kakao.com/ubuntu}" -t "$image" - < "$repo/Dockerfile"
fi
exec docker run "${options[@]}" "$image" bash scripts/runtime.sh pc "$cmd" "$@"
