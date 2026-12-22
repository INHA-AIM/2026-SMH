#!/usr/bin/env bash
# Internal entry after host preflight. Do not source other ROS workspaces.
set -eo pipefail
target=$1
cmd=$2
shift 2
source /opt/ros/humble/setup.bash
if [[ $cmd == build ]]; then
  packages=(inference camera control joystick monitor battery)
  if [[ $target == pc ]]; then packages+=(dracer_sim); fi
  colcon build --base-paths src --symlink-install --packages-up-to "${packages[@]}"
fi
source install/local_setup.bash
case "$cmd" in
  build)
    python3 -c 'from inference.inference_node import InferenceNode; from camera.camera_node import CameraNode; from control.control_node import ControlNode; import joystick.joystick_node, monitor.monitor_node, battery.battery_node'
    ros2 launch inference auto_driving.launch.py --show-args
    if [[ $target == pc ]]; then
      command -v gzserver
      dpkg-query -W gazebo
      ros2 launch dracer_sim sim_auto_driving.launch.py --show-args
    fi
    ;;
  test)
    export ROS_DOMAIN_ID=73 ROS_LOCALHOST_ONLY=1
    export PYTHONPATH="$PWD/src/dracer_sim:${PYTHONPATH:-}"
    tests=(src/inference/test src/dracer_sim/test)
    # Launch tests need installed Gazebo packages. Keep the source-only
    # bridge, odometry and replay checks available on the board.
    if [[ $target == pc ]]; then tests+=(src/dracer_sim/test_gazebo); fi
    exec python3 -m pytest -q "${tests[@]}" "$@"
    ;;
  replay)
    exec python3 tools/replay.py "$@"
    ;;
  sim)
    probe=(--gui)
    display=(view:=none viz:=lane)
    if [[ ${1:-} == --headless ]]; then
      shift
      # Each container has its own X socket. Keep launch as PID 2 so Docker
      # forwards Ctrl+C directly instead of losing it in a shell wrapper.
      export DISPLAY=:99
      Xvfb :99 -screen 0 1024x768x24 -nolisten tcp &
      for i in {1..50}; do
        [[ -S /tmp/.X11-unix/X99 ]] && break
        sleep 0.1
      done
      [[ -S /tmp/.X11-unix/X99 ]] || exit 1
      probe=()
      display=(headless:=true view:=none viz:=off use_lane_view:=false)
    fi
    if [[ ${1:-} == --verify || ${1:-} == --verify-route || ${1:-} == --verify-roundabout || ${1:-} == --verify-course ]]; then
      if [[ $1 == --verify ]]; then shift; fi
      exec python3 tools/sim_probe.py "${probe[@]}" "$@"
    fi
    exec ros2 launch dracer_sim sim_auto_driving.launch.py "${display[@]}" "$@"
    ;;
  real)
    [[ $target == board && $(uname -m) == aarch64 ]] || exit 2
    motion=false
    route=()
    while (( $# )); do
      case "$1" in
        --enable-motion) motion=true ;;
        --route) shift; [[ $1 == in || $1 == out ]] || exit 2; route=("route_mode:=$1") ;;
        *) echo "Unknown option $1" >&2; exit 2 ;;
      esac
      shift
    done
    device=$(python3 -c "import yaml;print(yaml.safe_load(open('config/vehicle_config.yaml'))['USB_CAM_DEVICE'])")
    [[ -c "$device" ]] || { echo "카메라 확인 필요 $device" >&2; exit 1; }
    if $motion; then
      [[ -c /dev/i2c-3 ]] || { echo 'I2C 장치 없음' >&2; exit 1; }
      git -C external/D-Racer-Kit apply --reverse --check "$PWD/patches/control-watchdog.patch"
    fi
    export ROS_DOMAIN_ID=72 ROS_LOCALHOST_ONLY=1
    launch=(ros2 launch inference auto_driving.launch.py "enable_motion:=$motion" "${route[@]}")
    # Also bound the wait for green if the operator disconnects before starting.
    if $motion; then launch=(timeout --foreground --signal=INT 30s "${launch[@]}"); fi
    exec flock -n /tmp/seame-real.lock "${launch[@]}"
    ;;
  *) exit 2 ;;
esac
