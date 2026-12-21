#!/usr/bin/env bash
set -eo pipefail
usage() {
  cat <<'HELP'
./run.sh build                         PC Docker 또는 D3-G 네이티브 빌드
./run.sh sim [--headless [--verify]] [route_mode:=out] [spawn_pose:=start]
./run.sh replay out_cam [--stride 3] [--limit 100] [--route out]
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
  [[ $# -ge 1 ]] || fail '세션 이름 또는 bag 디렉터리가 필요합니다.'
  session=$1
  shift
  if [[ $session = /* || $session = */* || -d "$invocation/$session" ]]; then
    [[ $session = /* ]] || session="$invocation/$session"
    bag=$(require_dir "$session")
    session=/input_bag
    options+=(--mount "type=bind,src=$bag,dst=/input_bag,readonly")
  else
    data=$(require_dir "${SMH_DATA:-$repo/../data}")
    require_file "$data/bags/sessions.csv"
    folder=$(python3 - "$data/bags/sessions.csv" "$session" <<'PY'
import csv,sys
with open(sys.argv[1], encoding='utf-8-sig') as f:
    for row in csv.DictReader(f):
        if sys.argv[2] and sys.argv[2] in (row['folder'],row['course']):
            print(row['folder'])
            break
    else:
        sys.exit('Unknown bag session: '+sys.argv[2])
PY
)
    bag=$(require_dir "$data/bags/$folder")
    [[ $bag == "$data"/bags/* ]] || fail "잘못된 bag 경로 $bag"
    options+=(--mount "type=bind,src=$data,dst=/host_data,readonly")
  fi
  require_file "$bag/metadata.yaml"
  for db in "$bag"/*.db3; do require_file "$db"; done
  set -- "$session" "$@"
elif [[ $cmd == sim ]]; then
  options+=(--user nobody -e PYTHONDONTWRITEBYTECODE=1 -e ALSOFT_DRIVERS=null -e GAZEBO_MODEL_DATABASE_URI= -e LIBGL_ALWAYS_SOFTWARE=1 -e QT_X11_NO_MITSHM=1)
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
