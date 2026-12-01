#!/usr/bin/env bash
# Use the teammate's preinstalled pymodbus 3.16.2; never install on the host.
set -euo pipefail
TASK_DEV_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
TASK_WORKSPACE_ROOT="$(dirname -- "$TASK_DEV_ROOT")"
TASK_IMAGE="soeun0127/ros2-robot-dev:jazzy-rs"
TASK_CONTAINER="rs_setup"
TASK_LABEL="com.lockerbot.modbus-dev"

owned_container() {
  local owner
  owner="$(docker inspect --format '{{index .Config.Labels "com.lockerbot.modbus-dev"}}' "$TASK_CONTAINER")"
  if [[ "$owner" != "return_selection_dev" ]]; then
    echo 'rs_setup 이름의 기존 컨테이너가 있습니다. 이 스크립트가 만든 컨테이너가 아니므로 변경하지 않습니다.' >&2
    exit 2
  fi
}
start_container() {
  docker run --rm --network none --entrypoint python3 "$TASK_IMAGE" \
    -c 'import pymodbus; assert pymodbus.__version__ == "3.16.2", pymodbus.__version__; print("pymodbus", pymodbus.__version__, pymodbus.__file__)'
  if docker container inspect "$TASK_CONTAINER" >/dev/null 2>&1; then
    owned_container
    docker start "$TASK_CONTAINER" >/dev/null
  else
    docker run -d --name "$TASK_CONTAINER" --network none \
      --label "$TASK_LABEL=return_selection_dev" \
      --mount "type=bind,source=$TASK_WORKSPACE_ROOT,target=/work,readonly" \
      --entrypoint /bin/bash "$TASK_IMAGE" -c 'exec sleep infinity'
  fi
}
case "${1:-status}" in
  pull)
    docker pull "$TASK_IMAGE"
    ;;
  start) start_container ;;
  test)
    owned_container
    docker exec -w /work/return_selection_dev "$TASK_CONTAINER" \
      python3 -m unittest discover -s tests -p test_modbus_gripper.py -v
    ;;
  ros-test)
    owned_container
    docker exec -w /work/return_selection_dev "$TASK_CONTAINER" bash run_tests.sh --ros
    ;;
  shell)
    owned_container
    docker exec -it -w /work/return_selection_dev "$TASK_CONTAINER" /bin/bash
    ;;
  status)
    docker image inspect "$TASK_IMAGE" --format 'image={{.Id}}'
    docker container inspect "$TASK_CONTAINER" --format 'status={{.State.Status}} network={{.HostConfig.NetworkMode}} privileged={{.HostConfig.Privileged}}'
    ;;
  *) echo '사용법: bash docker_modbus.sh [pull|start|test|ros-test|shell|status]' >&2; exit 2 ;;
esac
