# Sourced by legacy Compose helpers before invoking Docker Desktop.
repo=$(git rev-parse --show-toplevel) || exit 1
repo=$(realpath -e -- "$repo") || exit 1
[[ -d "$repo" && "$repo" == "$(pwd -P)" ]] || exit 1
for name in Dockerfile docker-compose.yml; do
  file=$(realpath -e -- "$repo/$name") || exit 1
  [[ -f "$file" ]] || exit 1
done
export SMH_REPO="$repo"
SMH_DATA=$(realpath -e -- "${SMH_DATA:-$repo/../data}") || exit 1
[[ -d "$SMH_DATA" ]] || exit 1
export SMH_DATA
case "${1:-}" in
  sim|sim-*|check-gpu|lane-tune|teleport|verify-sim)
    for dir in /tmp/.X11-unix /mnt/wslg /usr/lib/wsl; do
      path=$(realpath -e -- "$dir") || exit 1
      [[ -d "$path" ]] || exit 1
    done
    device=$(realpath -e -- /dev/dxg) || exit 1
    [[ -c "$device" ]] || exit 1
    ;;
esac
