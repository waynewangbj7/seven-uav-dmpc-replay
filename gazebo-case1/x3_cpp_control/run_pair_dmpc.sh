#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
demo="$root/../history/x3-demos"

if [[ $# -lt 2 || $# -gt 3 ||
      ( "$1" != baseline && "$1" != cpp && "$1" != audit && "$1" != native && "$1" != native-seven ) ||
      ( $# -eq 3 && "$3" != --gui ) ]]; then
    echo 'Usage: bash run_pair_dmpc.sh {baseline|cpp|audit|native|native-seven} OUTPUT.csv [--gui]' >&2
    exit 2
fi
mode="$1"
prediction_csv="${2%.csv}_prediction.csv"
if [[ ( "$mode" == audit || "$mode" == native ) && -e "$prediction_csv" ]]; then
    echo "Output CSV already exists: $prediction_csv" >&2
    exit 2
fi
if [[ -e "$2" ]]; then
    echo "Output CSV already exists: $2" >&2
    exit 2
fi

python="${CASE1_PYTHON:-$root/../.venv/bin/python}"
"$python" -c 'import casadi, numpy, rclpy'
bridge="$(ros2 pkg prefix ros_gz_bridge)/lib/ros_gz_bridge/parameter_bridge"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-85}"
export GZ_PARTITION="x3_pair_dmpc_$$"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1

pids=()
cleanup() {
    if (( ${#pids[@]} )); then
        kill "${pids[@]}" 2>/dev/null || true
        wait "${pids[@]}" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

control_options=(--dmpc --csv "$2")
world=x3_pair
limits=(0.30 0.40)
if [[ "$mode" == native-seven ]]; then
    world=x3_seven
    limits=(0.30 0.40 0.40 0.40 0.40 0.40 0.40)
    control_options+=(--seven)
fi
if [[ "$mode" != baseline ]]; then
    nodes="$(ros2 pkg prefix x3_cpp_control)/lib/x3_cpp_control"
    source "$root/velocity_nodes.sh"
    start_x3_velocity_nodes "$nodes/x3_velocity" "${limits[@]}"
    control_options+=(--cpp-actuation)
fi
if [[ "$mode" == audit || "$mode" == native ]]; then
    (set -o noclobber; exec "$nodes/x3_prediction_audit" > "$prediction_csv") &
    pids+=("$!")
    control_options+=(--prediction-audit)
fi
audit_options=()
if [[ "$mode" == native || "$mode" == native-seven ]]; then
    control_options+=(--native-leader-prediction "$nodes/libx3_prediction_native.so")
fi
if [[ "$mode" == native ]]; then audit_options+=(--require-native); fi

sim_options=(-s)
if [[ "${3:-}" == --gui ]]; then sim_options=(); fi
gz sim --force-version 8 "${sim_options[@]}" -r -v 2 "$demo/$world.sdf" &
sim_pid=$!
pids+=("$sim_pid")
"$bridge" --ros-args -p "config_file:=$demo/${world}_bridge.yaml" &
pids+=("$!")
timeout 25 gz topic -e -t "/world/$world/stats" -n 1 >/dev/null
"$python" "$root/../x3_pair_demo.py" "${control_options[@]}"
if [[ "$mode" == audit || "$mode" == native ]]; then
    "$python" "$root/checks/verify_online_prediction.py" "$2" "$prediction_csv" "${audit_options[@]}"
fi
if [[ "${3:-}" == --gui ]]; then wait "$sim_pid"; fi
