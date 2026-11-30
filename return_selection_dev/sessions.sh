#!/usr/bin/env bash
# 최신 로컬 코드를 Docker에 읽기 전용으로 연결한다. 호스트 패키지 설치 없음.
set -euo pipefail
TASK_SESSION_DEV="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
TASK_SESSION_MODE="${1:-help}"
if [[ $# -gt 0 ]]; then shift; fi
TASK_SESSION_DSR="${LOCKERBOT_DSR_WS:-}"
TASK_SESSION_IMAGE="${LOCKERBOT_SESSION_IMAGE:-lockerbot-robot-terminal:jazzy-rs}"
TASK_SESSION_LOGS="$TASK_SESSION_DEV/transfer_runs/staged-logs"
mkdir -p "$TASK_SESSION_LOGS"
TASK_SESSION_RUN_NAME="${LOCKERBOT_TRIAL_NAME:-staged-cv-trial}"
mkdir -p "$TASK_SESSION_DEV/terminal_runtime/output" "$TASK_SESSION_DEV/cv_realsense_test/output/window"
if [[ ! "$TASK_SESSION_RUN_NAME" =~ ^[A-Za-z0-9_-]+$ ]]; then
  echo '시험 이름은 영문·숫자·밑줄·하이픈만 사용하세요.' >&2; exit 2
fi
TASK_SESSION_COMMON=(--rm --init --cap-drop ALL --user "$(id -u):$(id -g)"
  -e PYTHONDONTWRITEBYTECODE=1 -e PYTHONUNBUFFERED=1 -e HOME=/tmp
  -e ROS_LOG_DIR=/tmp/lockerbot-session-ros -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  --mount "type=bind,source=$TASK_SESSION_DEV,target=/opt/lockerbot/return_selection_dev,readonly"
  --mount "type=bind,source=$TASK_SESSION_DEV/transfer_runs,target=/opt/lockerbot/transfer_runs"
  --mount "type=bind,source=$TASK_SESSION_DEV/terminal_runtime/output,target=/opt/lockerbot/return_selection_dev/terminal_runtime/output"
  --mount "type=bind,source=$TASK_SESSION_DEV/cv_realsense_test/output/window,target=/opt/lockerbot/return_selection_dev/cv_realsense_test/output/window"
  -w /opt/lockerbot/return_selection_dev --entrypoint /bin/bash)
case "$TASK_SESSION_MODE" in
  diagnose)
    python3 "$TASK_SESSION_DEV/diagnose_runtime.py" 2>&1 | tee -a "$TASK_SESSION_LOGS/diagnose.log"
    ;;
  build)
    bash "$TASK_SESSION_DEV/docker_project.sh" build
    bash "$TASK_SESSION_DEV/terminal_runtime/run.sh" build
    bash "$TASK_SESSION_DEV/cv_realsense_test/run.sh" build
    bash "$TASK_SESSION_DEV/cv_realsense_test/run.sh" build-window
    ;;
  camera)
    bash "$TASK_SESSION_DEV/cv_realsense_test/run.sh" view "$@" 2>&1 | tee -a "$TASK_SESSION_LOGS/camera.log"
    ;;
  surface-tray|surface-drawer|check-camera)
    TASK_WORKSPACE_ARGS=(--check-camera)
    if [[ "$TASK_SESSION_MODE" == surface-tray ]]; then TASK_WORKSPACE_ARGS=(--surface tray); fi
    if [[ "$TASK_SESSION_MODE" == surface-drawer ]]; then TASK_WORKSPACE_ARGS=(--surface drawer); fi
    bash "$TASK_SESSION_DEV/cv_realsense_test/run.sh" workspace "${TASK_WORKSPACE_ARGS[@]}" "$@" \
      2>&1 | tee -a "$TASK_SESSION_LOGS/$TASK_SESSION_MODE.log"
    ;;
  driver)
    docker image inspect "$TASK_SESSION_IMAGE" >/dev/null 2>&1 || {
      echo '실행 이미지가 없습니다. 먼저 bash sessions.sh build를 실행하세요.' >&2; exit 2;
    }
    TASK_SESSION_ROBOT_MOUNTS=()
    if [[ -n "$TASK_SESSION_DSR" ]]; then
      test -f "$TASK_SESSION_DSR/install/local_setup.bash" || { echo '지정한 ROS 설치본이 없습니다.' >&2; exit 2; }
      TASK_SESSION_ROBOT_MOUNTS+=(--mount "type=bind,source=$TASK_SESSION_DSR,target=$TASK_SESSION_DSR,readonly")
    fi
    for TASK_BUSY_CONTAINER in lockerbot_pose_read_only lockerbot_robot_terminal lockerbot_staged_driver; do
      if [[ -n "$(docker ps -q --filter "name=^${TASK_BUSY_CONTAINER}$")" ]]; then
        echo "중복 로봇 연결을 피하려면 기존 $TASK_BUSY_CONTAINER 실행을 먼저 종료하세요." >&2; exit 2
      fi
    done
    docker run "${TASK_SESSION_COMMON[@]}" --name lockerbot_staged_driver --network host \
      "${TASK_SESSION_ROBOT_MOUNTS[@]}" \
      -e LOCKERBOT_DSR_WS="$TASK_SESSION_DSR" -e LOCKERBOT_ROBOT_IP="${LOCKERBOT_ROBOT_IP:-192.168.1.100}" \
      "$TASK_SESSION_IMAGE" -c \
      'set -e; source /opt/lockerbot/setup.bash; if [[ -f /opt/lockerbot/robot_ws/install/setup.bash ]]; then source /opt/lockerbot/robot_ws/install/setup.bash; elif [[ -n "$LOCKERBOT_DSR_WS" ]]; then source "$LOCKERBOT_DSR_WS/install/local_setup.bash"; else echo "로봇 overlay가 없습니다. sessions.sh build를 실행하세요." >&2; exit 2; fi; exec ros2 launch /opt/lockerbot/return_selection_dev/terminal_runtime/robot_headless.launch.py host:="$LOCKERBOT_ROBOT_IP"' \
      2>&1 | tee -a "$TASK_SESSION_LOGS/driver.log"
    ;;
  stop-driver)
    exec 9>"$TASK_SESSION_DEV/transfer_runs/.staged_robot_execution.lock"
    flock -n 9 || { echo '동작 명령 실행 중입니다. 현장에서 중단·정지 상태를 먼저 확인하세요.' >&2; exit 2; }
    docker stop --timeout 10 lockerbot_staged_driver
    ;;
  logs)
    tail -n 30 -F "$TASK_SESSION_DEV/transfer_runs/$TASK_SESSION_RUN_NAME/events.jsonl" \
      | docker run "${TASK_SESSION_COMMON[@]}" -i --network none "$TASK_SESSION_IMAGE" \
          -c 'exec python3 -u session_log_view.py'
    ;;
  init|check|ready|teach|configure|plan|inspect|capture|prepare|store|return|finish|watch|commission)
    if [[ "$TASK_SESSION_MODE" == teach ]] && [[ -n "$(docker ps -q --filter 'name=^lockerbot_staged_driver$')" ]]; then
      echo 'PC 드라이버가 실행 중입니다. 정지 상태에서 watch를 종료하고 stop-driver 후 펜던트로 교시하세요.' >&2
      exit 2
    fi
    TASK_SESSION_NETWORK=none
    TASK_SESSION_EXTRA=()
    if [[ "$TASK_SESSION_MODE" =~ ^(inspect|capture|prepare|store|return|finish|watch|commission)$ ]]; then
      if [[ -z "$(docker ps -q --filter 'name=^lockerbot_staged_driver$')" ]]; then
        echo '터미널 A에서 bash sessions.sh driver를 먼저 실행하세요.' >&2; exit 2
      fi
      TASK_SESSION_TTY=(-i)
      if [[ -t 0 && -t 1 ]]; then TASK_SESSION_TTY=(-it); fi
      # A와 같은 컨테이너에서 실행해 ROS 도메인·IPC·설치본을 일치시킨다.
      docker exec "${TASK_SESSION_TTY[@]}" -w /opt/lockerbot/return_selection_dev lockerbot_staged_driver \
        /bin/bash -c 'set -e; source /opt/lockerbot/setup.bash; if [[ -f /opt/lockerbot/robot_ws/install/setup.bash ]]; then source /opt/lockerbot/robot_ws/install/setup.bash; elif [[ -n "${LOCKERBOT_DSR_WS:-}" ]]; then source "$LOCKERBOT_DSR_WS/install/local_setup.bash"; fi; exec python3 -u session_robot_test.py "$@"' \
        session-test "$TASK_SESSION_MODE" "$@" --run-dir "/opt/lockerbot/transfer_runs/$TASK_SESSION_RUN_NAME" \
        2>&1 | tee -a "$TASK_SESSION_LOGS/$TASK_SESSION_MODE.log"
      exit 0
    fi
    TASK_SESSION_TTY=(-i)
    if [[ -t 0 && -t 1 ]]; then TASK_SESSION_TTY=(-it); fi
    docker run "${TASK_SESSION_COMMON[@]}" "${TASK_SESSION_TTY[@]}" --network "$TASK_SESSION_NETWORK" \
      "${TASK_SESSION_EXTRA[@]}" -e LOCKERBOT_DSR_WS="$TASK_SESSION_DSR" \
      "$TASK_SESSION_IMAGE" -c \
      'source /opt/lockerbot/setup.bash; if [[ -f "$LOCKERBOT_DSR_WS/install/local_setup.bash" ]]; then source "$LOCKERBOT_DSR_WS/install/local_setup.bash"; fi; exec python3 -u session_robot_test.py "$@"' \
      session-test "$TASK_SESSION_MODE" "$@" --run-dir "/opt/lockerbot/transfer_runs/$TASK_SESSION_RUN_NAME" \
      2>&1 | tee -a "$TASK_SESSION_LOGS/$TASK_SESSION_MODE.log"
    ;;
  *)
    echo '단계별 시험: bash sessions.sh 명령'
    echo '다른 노트북 최초 준비: bash sessions.sh build'
    echo '읽기 전용 환경·기존 드라이버 진단: diagnose'
    echo '누락 항목 전체 확인(장비 미연결 가능): ready'
    echo '제어기 실제 TCP·FK·IK 조회(이동 없음): commission'
    echo '화면/드라이버/로그: camera | driver | watch | logs | stop-driver'
    echo '처음 교시(PC 드라이버 종료): init | teach park/transit/drawer_view'
    echo '연결 후 확인: inspect | configure | check | plan'
    echo 'CV 준비: surface-tray | surface-drawer | check-camera'
    echo '실행 순서: prepare → store → return → finish'
    ;;
esac
