#!/usr/bin/env bash
# Reproducible local project image; the host never installs Modbus/ROS packages.
set -euo pipefail
TASK_DEV_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
TASK_REFERENCE_ROOT="$(python3 "$TASK_DEV_ROOT/lockerbot_return_selection/reference.py")"
TASK_IMAGE="lockerbot-return-selection:jazzy-rs"
TASK_CONTAINER="rs_dev"
TASK_CONTEXT=""
TASK_COPY_CONTAINER=""
cleanup() {
  if [[ -n "$TASK_COPY_CONTAINER" ]]; then docker rm "$TASK_COPY_CONTAINER" >/dev/null; fi
  if [[ -n "$TASK_CONTEXT" ]]; then rm -rf -- "$TASK_CONTEXT"; fi
}
trap cleanup EXIT
case "${1:-status}" in
  drawer-preview)
    shift
    mkdir -p "$TASK_DEV_ROOT/drawer_teaching/output"
    exec docker run --rm --network none --read-only --tmpfs /tmp:rw,size=64m \
      --user "$(id -u):$(id -g)" -e PYTHONDONTWRITEBYTECODE=1 \
      --mount "type=bind,source=$TASK_DEV_ROOT,target=/opt/lockerbot/return_selection_dev,readonly" \
      --mount "type=bind,source=$TASK_DEV_ROOT/drawer_teaching/output,target=/opt/lockerbot/return_selection_dev/drawer_teaching/output" \
      -w /opt/lockerbot/return_selection_dev --entrypoint python3 "$TASK_IMAGE" \
      drawer_storage_preview.py "$@"
    ;;
  build)
    TASK_CONTEXT="$(mktemp -d /tmp/lockerbot-image-context-XXXXXX)"
    mkdir -p "$TASK_CONTEXT/return_selection_dev"
    tar -C "$TASK_DEV_ROOT" --exclude='__pycache__' --exclude='*.pyc' --exclude='.git' \
      --exclude='build' --exclude='install' --exclude='log' \
      --exclude='transfer_runs' --exclude='recovery_runs' --exclude='cv_realsense_test/output' \
      --exclude='cv_realsense_test/assets' --exclude='terminal_runtime/output' \
      --exclude='drawer_teaching/output' \
      --exclude='reviews/safety_branch_comparison' --exclude='station_briefing' -cf - . \
      | tar -xf - -C "$TASK_CONTEXT/return_selection_dev"
    for package in ws_cobot2/src/lockerbot_interfaces ws_cobot2/src/lockerbot_storage \
                   ws_dsr/src/doosan-robot2/dsr_msgs2 ws_dsr/src/onrobot-ros2/onrobot_rg_msgs \
                   ws_dsr/src/onrobot-ros2/onrobot_rg_control; do
      mkdir -p "$TASK_CONTEXT/$(dirname -- "$package")"
      cp -R -- "$TASK_REFERENCE_ROOT/$package" "$TASK_CONTEXT/$package"
    done
    docker build --network none -f "$TASK_CONTEXT/return_selection_dev/docker/Dockerfile" \
      -t "$TASK_IMAGE" "$TASK_CONTEXT"
    ;;
  test)
    docker run --rm --network none \
      -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
      -e ROS_LOG_DIR=/tmp/lockerbot-ros-log \
      "$TASK_IMAGE" python3 /opt/lockerbot/return_selection_dev/tests/run_ros_tests.py
    ;;
  install-rs-dev)
    docker exec "$TASK_CONTAINER" bash -c \
      'test ! -e /opt/lockerbot || { echo "/opt/lockerbot already exists; preserve it and use the image directly." >&2; exit 2; }'
    TASK_COPY_CONTAINER="$(docker create --network none "$TASK_IMAGE")"
    docker cp "$TASK_COPY_CONTAINER:/opt/lockerbot" - | docker exec -i "$TASK_CONTAINER" tar -xf - -C /opt
    docker exec -w /opt/lockerbot/return_selection_dev "$TASK_CONTAINER" bash -c \
      'source /opt/lockerbot/setup.bash; python3 -c "import pymodbus; from onrobot_rg_control.OnRobotRGControllerServer import OnRobotRGNode; assert pymodbus.__version__ == \"3.16.2\"; print(\"rs_dev project overlay ready; no hardware node started\")"'
    ;;
  shell)
    docker exec -it -w /opt/lockerbot/return_selection_dev "$TASK_CONTAINER" /bin/bash /opt/lockerbot/return_selection_dev/docker/entrypoint.sh bash --noprofile --norc
    ;;
  status)
    docker image inspect "$TASK_IMAGE" --format 'image={{.Id}} size={{.Size}}'
    docker exec "$TASK_CONTAINER" test -f /opt/lockerbot/setup.bash
    ;;
  *) echo '사용법: bash docker_project.sh [build|test|drawer-preview|install-rs-dev|shell|status]' >&2; exit 2 ;;
esac
