start_x3_velocity_nodes() {
    local actuator="$1"
    shift
    local namespaces=(/x3 /x3_follower /x3_right /x3_outer_left /x3_outer_right /x3_edge_left /x3_edge_right)
    local index=0 limit
    for limit in "$@"; do
        "$actuator" --ros-args -r "__ns:=${namespaces[index]}" -p "max_horizontal_speed:=$limit" &
        pids+=("$!")
        index=$((index + 1))
    done
}
