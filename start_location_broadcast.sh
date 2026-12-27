#!/usr/bin/env bash

if (( $# > 3 )); then
    echo "Usage: bash $0 [wifi_interface] [udp_port] [uav_id]" >&2
    exit 2
fi

workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)" || exit 1
source "$workspace_dir/devel/setup.bash" || exit 1

location_pid=""
broadcast_pid=""
cleanup() {
    if [[ -n "$broadcast_pid" ]]; then
        kill -TERM "$broadcast_pid" 2>/dev/null
    fi
    if [[ -n "$location_pid" ]]; then
        kill -TERM "$location_pid" 2>/dev/null
    fi
    wait
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

roslaunch abot_bringup location.launch &
location_pid=$!
python3 "$workspace_dir/src/abot_bringup/scripts/uav_pose_broadcast.py" \
    "_wifi_interface:=\"${1:-}\"" "_port:=${2:-5000}" "_uav_id:=\"${3:-UAV_01}\"" &
broadcast_pid=$!

wait "$location_pid"
