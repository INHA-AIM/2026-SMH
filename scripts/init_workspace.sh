#!/usr/bin/env bash
# Prepare a private, pinned Kit. Never replace an existing checkout or config.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
ROOT=$(pwd -P)
VENDOR=$ROOT/external/D-Racer-Kit
REV=ba54c2ee161e48e629a60c9d158d4dceeaf6ad3c
fail() { echo "Kit: $*" >&2; exit 1; }
[[ ! -L "$VENDOR" && ! -L external ]] || fail "use an independent checkout, not a shared symlink"
if [[ ! -e "$VENDOR" ]]; then
  mkdir -p external
  # Only src is required. Skip 170 MiB of high-resolution documentation.
  # mktemp creates a mode-0700 parent. Gazebo runs as nobody and must traverse
  # the Kit checkout to resolve the colcon symlink-install package markers.
  tmp=$(mktemp -d external/kit.XXXXXXXX)
  git clone --depth=1 --filter=blob:none --sparse --branch v1.0.0 \
    https://github.com/topst-development/D-Racer-Kit.git "$tmp/kit"
  git -C "$tmp/kit" sparse-checkout set src
  mv -T "$tmp/kit" "$VENDOR"
  rmdir "$tmp"
fi
[[ -d "$VENDOR/.git" && $(git -C "$VENDOR" rev-parse HEAD) == "$REV" ]] || fail "expected v1.0.0 ($REV) at $VENDOR"
for patch in "$ROOT"/patches/*.patch; do
  if git -C "$VENDOR" apply --reverse --check "$patch" 2>/dev/null; then
    continue
  fi
  git -C "$VENDOR" apply --check "$patch" || fail "conflicting Kit changes in $patch"
  git -C "$VENDOR" apply "$patch"
done
link_source() {
  local target link=$2
  target=$(realpath -e -- "$1")
  if [[ -e "$link" || -L "$link" ]]; then
    [[ -L "$link" && $(realpath -e -- "$link") == "$target" ]] || fail "unexpected path $link"
  else
    ln -s "$(realpath --relative-to="$(dirname "$link")" "$target")" "$link"
  fi
}
for pkg in camera control joystick monitor opencv battery topst_utils battery_msgs control_msgs joystick_msgs; do
  [[ -f "$VENDOR/src/$pkg/package.xml" ]] || fail "missing $pkg"
  link_source "$VENDOR/src/$pkg" "src/$pkg"
done
[[ -f vendor/limo_car/package.xml && -f config/vehicle_config.yaml ]] || fail 'missing model or vehicle config'
link_source vendor/limo_car src/limo_car
[[ ! -L src/config ]] || fail 'src/config must be a private directory'
mkdir -p src/config
link_source config/vehicle_config.yaml src/config/vehicle_config.yaml
