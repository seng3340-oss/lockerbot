#!/usr/bin/env bash
# Host-side helpers. All ROS/build dependencies remain inside Docker.
set -euo pipefail
TASK_TERMINAL_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
TASK_TERMINAL_DEV="$(dirname -- "$TASK_TERMINAL_ROOT")"
TASK_TERMINAL_IMAGE='lockerbot-robot-terminal:jazzy-rs'
TASK_TERMINAL_CONTAINER='lockerbot_robot_terminal'
TASK_TERMINAL_MODE="${1:-status}"
if [[ $# -gt 0 ]]; then shift; fi
case "$TASK_TERMINAL_MODE" in
  build|build-probe)
    TASK_TERMINAL_REFERENCE="$(python3 "$TASK_TERMINAL_DEV/lockerbot_return_selection/reference.py")"
    TASK_TERMINAL_CONTEXT="$(mktemp -d /tmp/lockerbot-terminal-context-XXXXXX)"
    trap 'rm -rf -- "$TASK_TERMINAL_CONTEXT"' EXIT
    TASK_TERMINAL_PACKAGES=(dsr_common2 dsr_msgs2 dsr_description2 dsr_hardware2 dsr_controller2)
    TASK_TERMINAL_BUILD_ARGS=()
    if [[ "$TASK_TERMINAL_MODE" == build-probe ]]; then
      cp "$TASK_TERMINAL_ROOT/Dockerfile.probe" "$TASK_TERMINAL_CONTEXT/Dockerfile"
      cp "$TASK_TERMINAL_ROOT/pose_probe.cpp" "$TASK_TERMINAL_CONTEXT/pose_probe.cpp"
      TASK_TERMINAL_PACKAGES=(dsr_common2)
      TASK_TERMINAL_IMAGE='lockerbot-pose-probe:jazzy-rs'
    else
      cp "$TASK_TERMINAL_ROOT/Dockerfile" "$TASK_TERMINAL_CONTEXT/Dockerfile"
      cp "$TASK_TERMINAL_ROOT/guard_controller.py" "$TASK_TERMINAL_CONTEXT/guard_controller.py"
      mkdir -p "$TASK_TERMINAL_CONTEXT/app_snapshot"
      tar -C "$TASK_TERMINAL_DEV" --exclude='__pycache__' --exclude='*.pyc' --exclude='.git' \
        --exclude='transfer_runs' --exclude='recovery_runs' --exclude='cv_realsense_test/assets' \
        --exclude='cv_realsense_test/output' --exclude='terminal_runtime/output' \
        --exclude='drawer_teaching/output' --exclude='station_briefing' \
        --exclude='reviews/safety_branch_comparison' -cf - . \
        | tar -xf - -C "$TASK_TERMINAL_CONTEXT/app_snapshot"
      TASK_TERMINAL_BUILD_ARGS+=(--build-arg "BUILD_JOBS=${LOCKERBOT_BUILD_JOBS:-2}")
    fi
    mkdir -p "$TASK_TERMINAL_CONTEXT/robot_src"
    for TASK_TERMINAL_PACKAGE in "${TASK_TERMINAL_PACKAGES[@]}"; do
      cp -R "$TASK_TERMINAL_REFERENCE/ws_dsr/src/doosan-robot2/$TASK_TERMINAL_PACKAGE" "$TASK_TERMINAL_CONTEXT/robot_src/"
    done
    docker build "${TASK_TERMINAL_BUILD_ARGS[@]}" "$@" -t "$TASK_TERMINAL_IMAGE" "$TASK_TERMINAL_CONTEXT"
    ;;
  pose-watch-background)
    TASK_POSE_HOST="${1:?실제 로봇 IP를 입력하세요.}"
    python3 -c 'import ipaddress,sys; ipaddress.ip_address(sys.argv[1])' "$TASK_POSE_HOST"
    mkdir -p "$TASK_TERMINAL_ROOT/output"
    exec docker run --detach --init --name lockerbot_pose_read_only --network host \
      --read-only --tmpfs /tmp:rw,nosuid,size=16m --cap-drop ALL \
      --user "$(id -u):$(id -g)" -e LOCKERBOT_POSE_HOST="$TASK_POSE_HOST" \
      --mount "type=bind,source=$TASK_TERMINAL_ROOT/collect_robot_poses.py,target=/app/collect_robot_poses.py,readonly" \
      --mount "type=bind,source=$TASK_TERMINAL_ROOT/output,target=/output" \
      --entrypoint /bin/bash lockerbot-pose-probe:jazzy-rs \
      -c 'set -o pipefail; /opt/pose_probe "$LOCKERBOT_POSE_HOST" --watch | python3 /app/collect_robot_poses.py --output /output/robot_pose_history.json'
    ;;
  pose-watch)
    TASK_POSE_HOST="${1:?실제 로봇 IP를 입력하세요. 예: pose-watch 192.168.1.100}"
    python3 -c 'import ipaddress,sys; ipaddress.ip_address(sys.argv[1])' "$TASK_POSE_HOST"
    mkdir -p "$TASK_TERMINAL_ROOT/output"
    TASK_POSE_ID="$(docker create --name lockerbot_pose_read_only --network host \
      --read-only --tmpfs /tmp:rw,nosuid,size=16m --cap-drop ALL \
      lockerbot-pose-probe:jazzy-rs "$TASK_POSE_HOST" --watch)"
    cleanup_pose() {
      docker stop --timeout 3 "$TASK_POSE_ID" >/dev/null 2>&1 || true
      docker rm "$TASK_POSE_ID" >/dev/null 2>&1 || true
    }
    trap cleanup_pose EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM
    echo '읽기 전용 자세 수신 중입니다. 종료: Ctrl+C. 제어기 bringup과 중복 실행하지 마세요.'
    docker start --attach "$TASK_POSE_ID" | python3 "$TASK_TERMINAL_ROOT/collect_robot_poses.py" \
      --output "$TASK_TERMINAL_ROOT/output/robot_pose_history.json"
    ;;
  shell|existing-shell)
    mkdir -p "$TASK_TERMINAL_DEV/transfer_runs"
    TASK_TERMINAL_MOUNTS=()
    TASK_TERMINAL_SETUP='source /opt/lockerbot/robot_ws/install/setup.bash'
    if [[ "$TASK_TERMINAL_MODE" == existing-shell ]]; then
      TASK_EXISTING_ROBOT_WS="${LOCKERBOT_DSR_WS:-$HOME/ws_cobot_pjt/ws_dsr}"
      test -f "$TASK_EXISTING_ROBOT_WS/install/local_setup.bash" || {
        echo "기존 로봇 설치본을 찾을 수 없습니다: $TASK_EXISTING_ROBOT_WS" >&2; exit 2;
      }
      TASK_TERMINAL_IMAGE='lockerbot-pose-probe:jazzy-rs'
      TASK_TERMINAL_MOUNTS+=(--mount "type=bind,source=$TASK_EXISTING_ROBOT_WS,target=$TASK_EXISTING_ROBOT_WS,readonly")
      TASK_TERMINAL_SETUP='source "$LOCKERBOT_DSR_WS/install/local_setup.bash"'
    fi
    exec docker run --rm -it --init --name "$TASK_TERMINAL_CONTAINER" --network host \
      -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
      -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
      -e ROS_LOG_DIR=/tmp/lockerbot-ros-log \
      --mount "type=bind,source=$TASK_TERMINAL_DEV,target=/opt/lockerbot/return_selection_dev,readonly" \
      --mount "type=bind,source=$TASK_TERMINAL_DEV/transfer_runs,target=/opt/lockerbot/transfer_runs" \
      "${TASK_TERMINAL_MOUNTS[@]}" -e LOCKERBOT_DSR_WS="${TASK_EXISTING_ROBOT_WS:-}" \
      -w /opt/lockerbot/return_selection_dev --entrypoint /bin/bash "$TASK_TERMINAL_IMAGE" \
      -c "source /opt/lockerbot/setup.bash; $TASK_TERMINAL_SETUP; exec bash --noprofile --norc"
    ;;
  enter)
    exec docker exec -it -w /opt/lockerbot/return_selection_dev "$TASK_TERMINAL_CONTAINER" \
      /bin/bash -c 'source /opt/lockerbot/setup.bash; if [[ -n "${LOCKERBOT_DSR_WS:-}" ]]; then source "$LOCKERBOT_DSR_WS/install/local_setup.bash"; else source /opt/lockerbot/robot_ws/install/setup.bash; fi; exec bash --noprofile --norc'
    ;;
  status)
    docker image inspect "$TASK_TERMINAL_IMAGE" --format 'image={{.Id}}'
    docker ps --filter "name=^${TASK_TERMINAL_CONTAINER}$" --format '{{.Names}} {{.Status}}'
    ;;
  *) echo '사용법: bash terminal_runtime/run.sh [build|build-probe|pose-watch ROBOT_IP|pose-watch-background ROBOT_IP|existing-shell|shell|enter|status]' >&2; exit 2 ;;
esac
