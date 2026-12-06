#!/usr/bin/env bash
set -eo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
ros_setup="${LOCKERBOT_ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
if [[ ! -r "$ros_setup" ]]; then
    echo "ROS 2 설정을 찾을 수 없습니다. $ros_setup" >&2
    exit 1
fi
source "$ros_setup"
export ROS_DOMAIN_ID="${LOCKERBOT_REPLAY_DOMAIN_ID:-147}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
export OMP_NUM_THREADS="${OMP_NUM_THREADS:-1}" OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
cd "$root"
if [[ "${1:-}" == --live ]]; then
    shift
    exec /usr/bin/python3 -m return_selection_dev.unknown_object_sim.live_rviz "$@"
fi
exec /usr/bin/python3 -m return_selection_dev.unknown_object_sim.rviz_replay "$@"
