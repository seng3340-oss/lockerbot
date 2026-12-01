#!/usr/bin/env bash
# Standalone CPU vision only. No ROS setup, host networking or robot device access.
set -euo pipefail
TASK_CV_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
TASK_CV_IMAGE='lockerbot-object-cv:cpu'
TASK_CV_MODE="${1:-check}"
if [[ $# -gt 0 ]]; then shift; fi
case "$TASK_CV_MODE" in
  build)
    python3 "$TASK_CV_ROOT/fetch_assets.py"
    docker build -t "$TASK_CV_IMAGE" "$TASK_CV_ROOT"
    ;;
  build-window)
    docker build -f "$TASK_CV_ROOT/Dockerfile.window" -t lockerbot-object-cv-window:cpu "$TASK_CV_ROOT"
    ;;
  check)
    docker run --rm --network none --read-only --tmpfs /tmp:rw,exec,nosuid,size=512m \
      --mount "type=bind,source=$TASK_CV_ROOT,target=/opt/object-cv,readonly" \
      --cap-drop ALL "$TASK_CV_IMAGE" --source check "$@"
    ;;
  test)
    docker run --rm --network none --read-only --tmpfs /tmp:rw,exec,nosuid,size=512m \
      --mount "type=bind,source=$TASK_CV_ROOT,target=/opt/object-cv,readonly" \
      --cap-drop ALL --entrypoint /opt/cv-venv/bin/python "$TASK_CV_IMAGE" \
      -m unittest discover -s /opt/object-cv -p 'test_*.py' -v
    ;;
  smoke|camera|view|drawer-floor|workspace)
    TASK_CV_DEVICES=()
    TASK_CV_SOURCE='images'
    TASK_CV_OUTPUT="$TASK_CV_ROOT/output/offline"
    if [[ "$TASK_CV_MODE" == camera || "$TASK_CV_MODE" == view ]]; then
      TASK_CV_SOURCE='realsense'
      TASK_CV_OUTPUT="$TASK_CV_ROOT/output/live"
      if [[ -d /dev/bus/usb ]]; then
        TASK_CV_DEVICES+=(--mount type=bind,source=/dev/bus/usb,target=/dev/bus/usb --device-cgroup-rule 'c 189:* rmw')
      fi
      # Pass only named RealSense video nodes, never the laptop webcam or /dev.
      for TASK_CV_VIDEO in /sys/class/video4linux/video*; do
        [[ -f "$TASK_CV_VIDEO/name" ]] || continue
        if [[ "$(cat "$TASK_CV_VIDEO/name")" == *RealSense* ]]; then
          TASK_CV_DEVICES+=(--device "/dev/$(basename "$TASK_CV_VIDEO")")
        fi
      done
    fi
    mkdir -p "$TASK_CV_OUTPUT"
    TASK_CV_GROUPS=()
    for TASK_CV_GID in $(id -G); do
      TASK_CV_GROUPS+=(--group-add "$TASK_CV_GID")
    done
    if [[ "$TASK_CV_MODE" == view || "$TASK_CV_MODE" == drawer-floor || "$TASK_CV_MODE" == workspace ]]; then
      if [[ -z "${DISPLAY:-}" ]]; then
        echo '화면이 있는 노트북 터미널에서 실행하세요. DISPLAY가 비어 있습니다.' >&2; exit 2
      fi
      TASK_CV_AUTH="${XAUTHORITY:-$HOME/.Xauthority}"
      if [[ ! -f "$TASK_CV_AUTH" ]]; then
        echo "X11 인증 파일을 찾을 수 없습니다: $TASK_CV_AUTH" >&2; exit 2
      fi
      TASK_CV_WINDOW_SCRIPT='native_viewer.py'
      TASK_CV_WINDOW_OPTIONS=(--output /output --robot-poses /robot/robot_pose_history.json)
      TASK_CV_WINDOW_CONTAINER='lockerbot_camera_view'
      if [[ "$TASK_CV_MODE" == drawer-floor ]]; then
        TASK_CV_WINDOW_SCRIPT='drawer_floor_picker.py'
        TASK_CV_WINDOW_OPTIONS=(--output /output)
        TASK_CV_WINDOW_CONTAINER='lockerbot_drawer_floor_picker'
      fi
      if [[ "$TASK_CV_MODE" == workspace ]]; then
        TASK_CV_WINDOW_SCRIPT='setup_cv_workspace.py'
        TASK_CV_WINDOW_OPTIONS=(--output /output)
        TASK_CV_WINDOW_CONTAINER='lockerbot_cv_workspace'
      fi
      echo '별도 카메라/바닥 지정 창을 엽니다. 브라우저와 로봇 제어를 사용하지 않습니다.'
      mkdir -p "$TASK_CV_ROOT/output/window"
      mkdir -p "$TASK_CV_ROOT/../terminal_runtime/output"
      TASK_CV_LAUNCH_MODE=()
      TASK_CV_FONT_MOUNTS=()
      if [[ -d /usr/share/fonts ]]; then
        TASK_CV_FONT_MOUNTS+=(--mount type=bind,source=/usr/share/fonts,target=/usr/local/share/fonts/lockerbot-host,readonly)
      fi
      if [[ "${LOCKERBOT_CV_DETACH:-0}" == 1 ]]; then
        TASK_CV_LAUNCH_MODE=(--detach --name "$TASK_CV_WINDOW_CONTAINER")
      fi
      exec docker run --rm --init --network none --read-only --tmpfs /tmp:rw,exec,nosuid,size=512m \
        "${TASK_CV_LAUNCH_MODE[@]}" \
        --cap-drop ALL --user "$(id -u):$(id -g)" --env HOME=/tmp --env DISPLAY \
        --env LANG=C.UTF-8 --env LC_ALL=C.UTF-8 --env PYTHONIOENCODING=utf-8 \
        "${TASK_CV_FONT_MOUNTS[@]}" \
        --env XAUTHORITY=/run/lockerbot.Xauthority \
        --mount type=bind,source=/tmp/.X11-unix,target=/tmp/.X11-unix,readonly \
        --mount "type=bind,source=$TASK_CV_AUTH,target=/run/lockerbot.Xauthority,readonly" \
        "${TASK_CV_GROUPS[@]}" "${TASK_CV_DEVICES[@]}" \
        --mount "type=bind,source=$TASK_CV_ROOT,target=/opt/object-cv,readonly" \
        --mount "type=bind,source=$TASK_CV_ROOT/output/window,target=/output" \
        --mount "type=bind,source=$TASK_CV_ROOT/../terminal_runtime/output,target=/robot,readonly" \
        --entrypoint /opt/cv-venv/bin/python \
        lockerbot-object-cv-window:cpu "/opt/object-cv/$TASK_CV_WINDOW_SCRIPT" "${TASK_CV_WINDOW_OPTIONS[@]}" "$@"
    fi
    docker run --rm --network none --read-only --tmpfs /tmp:rw,exec,nosuid,size=512m \
      --cap-drop ALL --user "$(id -u):$(id -g)" --env HOME=/tmp \
      "${TASK_CV_GROUPS[@]}" "${TASK_CV_DEVICES[@]}" \
      --mount "type=bind,source=$TASK_CV_ROOT,target=/opt/object-cv,readonly" \
      --mount "type=bind,source=$TASK_CV_OUTPUT,target=/output" \
      "$TASK_CV_IMAGE" --source "$TASK_CV_SOURCE" --output /output "$@"
    ;;
  *) echo '사용법: bash cv_realsense_test/run.sh [build|build-window|check|test|smoke|camera|view|drawer-floor --level 1] [옵션]' >&2; exit 2 ;;
esac
