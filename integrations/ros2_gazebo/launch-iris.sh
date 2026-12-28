#!/usr/bin/env bash
set -euo pipefail

usage() {
    cat <<'USAGE'
Usage: launch-iris.sh [--headless] [--check]

Run the ArduPilot Iris runway simulation using a sourced ROS 2 Humble
environment and ardupilot_gz overlay. Mission Planner listens on UDP 14550.
  --headless  Run Gazebo without its GUI or RViz.
  --check     Check the ROS launch configuration and exit.
USAGE
}

gui=true
check=false
while (( $# )); do
    case "$1" in
        --headless) gui=false ;;
        --check) check=true ;;
        -h|--help) usage; exit 0 ;;
        *) printf 'Unknown argument: %s\n' "$1" >&2; usage >&2; exit 2 ;;
    esac
    shift
done

if [[ ${ROS_DISTRO:-} != humble ]] || ! command -v ros2 >/dev/null; then
    printf 'Source ROS 2 Humble and your ardupilot_gz workspace before launching.\n' >&2
    exit 1
fi

if ! command -v gz >/dev/null; then
    printf 'Install Gazebo Harmonic so that gz is available on PATH.\n' >&2
    exit 1
fi

for package in ardupilot_gz_bringup ardupilot_gazebo ardupilot_sitl micro_ros_agent ros_gz_bridge ros_gz_sim; do
    if ! ros2 pkg prefix "$package" >/dev/null 2>&1; then
        printf 'ROS package %s is missing. Build and source your ardupilot_gz workspace.\n' "$package" >&2
        exit 1
    fi
done

# SDFormat resolves package://ardupilot_gazebo/... relative to a share directory.
gazebo_share=$(ros2 pkg prefix --share ardupilot_gazebo)
share_root=${gazebo_share%/*}
export SDF_PATH="$share_root${SDF_PATH:+:$SDF_PATH}"
export GZ_SIM_RESOURCE_PATH="$share_root${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

launch=(ros2 launch ardupilot_gz_bringup iris_runway.launch.py
    use_gz_sim_gui:="$gui" rviz:="$gui")
if [[ $check == true ]]; then
    exec "${launch[@]}" --show-args
fi

session_dir=$(mktemp -d "${TMPDIR:-/tmp}/missionplanner-iris.XXXXXXXX")
cd "$session_dir"
session_dir=$(pwd -P)
mkdir -p "$session_dir/tmp" "$session_dir/log"
export TMPDIR="$session_dir/tmp"
export ROS_LOG_DIR="$session_dir/log"
printf 'Simulation working directory: %s\n' "$session_dir"
printf 'Mission Planner endpoint: UDP listener on port 14550\n'
exec "${launch[@]}"
