#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
demo="$root/../history/x3-demos"
controller="$(ros2 pkg prefix x3_cpp_control)/lib/x3_cpp_control/x3_waypoint"
bridge="$(ros2 pkg prefix ros_gz_bridge)/lib/ros_gz_bridge/parameter_bridge"

options=(-s)
case "${1:-}" in
    '') ;;
    --gui) options=() ;;
    *) echo 'Usage: bash run_gazebo.sh [--gui]' >&2; exit 2 ;;
esac

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-84}"
export GZ_PARTITION="x3_cpp_$$"
sim_pid=
bridge_pid=
cleanup() {
    if [[ -n "$bridge_pid" ]]; then kill "$bridge_pid" 2>/dev/null || true; fi
    if [[ -n "$sim_pid" ]]; then kill "$sim_pid" 2>/dev/null || true; fi
    wait $bridge_pid $sim_pid 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

gz sim --force-version 8 "${options[@]}" -r -v 2 "$demo/single_x3.sdf" &
sim_pid=$!
"$bridge" --ros-args -p "config_file:=$demo/x3_bridge.yaml" &
bridge_pid=$!
timeout 25 gz topic -e -t /world/single_x3/stats -n 1 >/dev/null
"$controller"
if [[ "${1:-}" == --gui ]]; then wait "$sim_pid"; fi
