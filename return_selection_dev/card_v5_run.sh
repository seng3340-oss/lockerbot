#!/usr/bin/env bash
# 기존 카드 V5 소스와 시험 환경을 재사용한다.
set -euo pipefail

mode=${1:-}
container=${LOCKERBOT_CARD_CONTAINER:-yolo-detection}
runtime=${LOCKERBOT_CARD_RUNTIME:-/tmp/lockerbot-card-v5-check}
ros_setup=${LOCKERBOT_CARD_ROS_SETUP:-$HOME/cobot2_ws/install/setup.bash}
robot_ip=${LOCKERBOT_CARD_ROBOT_IP:-192.168.1.100}

if [[ "$mode" == driver ]]; then
  test -f "$ros_setup" || { echo "카드 V5 ROS 설정을 찾지 못했습니다: $ros_setup" >&2; exit 2; }
  exec 8>/tmp/lockerbot-card-v5-ui-driver.lock
  flock -n 8 || { echo '다른 카드 V5 드라이버가 이미 실행 중입니다.' >&2; exit 2; }
  if [[ -n "$(docker ps -q --filter 'name=^lockerbot_staged_driver$')" ]]; then
    echo '소지품 시험 드라이버가 이미 로봇에 연결돼 있습니다.' >&2
    exit 2
  fi
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}" RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
  export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/lockerbot-card-v5-ui-ros}"
  set +u
  source /opt/ros/jazzy/setup.bash
  source "$ros_setup"
  set -u
  if ! services=$(timeout 7s ros2 service list --no-daemon --spin-time 2); then
    echo '기존 ROS 서비스를 확인하지 못해 드라이버를 시작하지 않았습니다.' >&2
    exit 2
  fi
  if grep -Fxq '/dsr01/dsr_controller2/system/get_robot_state' <<< "$services"; then
    echo '기존 두산 드라이버가 발견됐습니다. 기존 드라이버를 사용하세요.' >&2
    exit 2
  fi
  exec ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real "host:=$robot_ip"
fi

case "$mode" in
  verify|preview|execute) ;;
  *) echo "사용법: bash card_v5_run.sh {verify|preview|driver|execute}" >&2; exit 2 ;;
esac
if [[ "$mode" != verify ]]; then
  auth=${XAUTHORITY:-$HOME/.Xauthority}
  if [[ -z "${DISPLAY:-}" || ! -r "$auth" ]]; then
    echo '카드 V5 창을 열 수 없습니다. 현재 데스크톱의 DISPLAY와 XAUTHORITY를 확인하세요.' >&2
    exit 2
  fi
  if [[ "$mode" == execute && -n "$(docker ps -q --filter 'name=^lockerbot_staged_driver$')" ]]; then
    echo '소지품 시험 드라이버가 이미 로봇에 연결돼 있습니다.' >&2
    exit 2
  fi
fi

exec 9>/tmp/lockerbot-card-v5-ui.lock
flock -n 9 || { echo '다른 카드 V5 실행이 진행 중입니다.' >&2; exit 2; }
if [[ "$(docker inspect -f '{{.State.Running}}' "$container")" == false ]]; then
  docker start "$container" >/dev/null
  # 이미 실행 중이던 컨테이너의 수명은 호출자에게 맡긴다.
  stop_container=1
fi

capture_stage=
capture_output=
cleanup() {
  local result=$?
  if [[ -n "$capture_stage" && -n "$capture_output" ]]; then
    if docker cp "$container:$capture_stage/data/." "$capture_output/"; then
      docker exec "$container" rm -rf -- "$capture_stage" || true
    else
      printf '카드 RGB-D 복사 실패. 컨테이너 %s:%s/data에 임시 기록이 있을 수 있습니다.\n' \
        "$container" "$capture_stage" | tee "$capture_output/collection_error.txt" >&2
      if [[ $result == 0 ]]; then result=3; fi
    fi
  fi
  if [[ ${stop_container:-0} == 1 ]]; then
    docker stop -t 2 "$container" >/dev/null || true
  fi
  return "$result"
}
trap 'cleanup; exit $?' EXIT
stop_preview() {
  if [[ "$mode" == preview && -n "$capture_stage" ]]; then
    docker exec "$container" bash -c '
      stage=$1
      if [[ -r "$stage/preview.pid" ]]; then
        read -r pid < "$stage/preview.pid"
        if [[ "$pid" =~ ^[0-9]+$ ]] && grep -azFxq "$stage/card_v5_record_bridge.py" "/proc/$pid/cmdline" 2>/dev/null; then
          kill -INT "$pid"
          for _ in {1..20}; do
            kill -0 "$pid" 2>/dev/null || break
            sleep .1
          done
        fi
      fi
    ' lockerbot-preview "$capture_stage" || true
  fi
  exit 130
}
trap stop_preview INT TERM

if [[ "$mode" != verify && ( -n "${LOCKERBOT_CARD_EPISODE_DIR:-}" || "${LOCKERBOT_CARD_UI_VIDEO:-0}" == 1 ) ]]; then
  if [[ -n "${LOCKERBOT_CARD_EPISODE_DIR:-}" ]]; then
    test -f "$LOCKERBOT_CARD_EPISODE_DIR/episode.json"
    capture_output=$(mktemp -d "$LOCKERBOT_CARD_EPISODE_DIR/card_v5_XXXXXX")
  fi
  capture_stage=$(docker exec "$container" mktemp -d /tmp/lockerbot-card-capture.XXXXXX)
  docker exec "$container" mkdir -- "$capture_stage/data"
  scripts=$(dirname -- "${BASH_SOURCE[0]}")
  docker cp "$scripts/field_capture.py" "$container:$capture_stage/field_capture.py"
  docker cp "$scripts/card_v5_record_bridge.py" "$container:$capture_stage/card_v5_record_bridge.py"
fi

input=/dev/null
if [[ "$mode" != verify ]]; then input=$auth; fi

docker exec -i -w "$runtime" -e "DISPLAY=${DISPLAY:-}" \
  -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-30}" -e "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}" \
  -e "LOCKERBOT_CAPTURE_STAGE=$capture_stage" -e "LOCKERBOT_CARD_UI_VIDEO=${LOCKERBOT_CARD_UI_VIDEO:-0}" \
  -e "LOCKERBOT_CARD_SAVE_RGBD=${capture_output:+1}" \
  "$container" bash -c '
    set -eo pipefail
    mode=$1
    base=$PWD
    source /opt/ros/jazzy/setup.bash
    export YOLO_CONFIG_DIR="$base" ROS_LOG_DIR="$base/ros-log"
    export PYTHONPATH="$base/compatible-deps:$base/vendor-deps:$base/ros-types/dsr_msgs2/lib/python3.12/site-packages:$base/ros-types/onrobot_rg_msgs/lib/python3.12/site-packages:${PYTHONPATH:-}"
    export LD_LIBRARY_PATH="$base/ros-types/dsr_msgs2/lib:$base/ros-types/onrobot_rg_msgs/lib:${LD_LIBRARY_PATH:-}"
    test -r best.pt || { echo "카드 모델 best.pt가 실행 폴더에 없습니다." >&2; exit 2; }
    if [[ "$mode" == verify ]]; then
      python3 -B track_card_v5.py --help >/dev/null
      python3 -B -c "import pyrealsense2, ultralytics; from dsr_msgs2.srv import Fkin, MoveJoint; from onrobot_rg_msgs.srv import SetCommand; from rclpy.type_support import check_for_type_support; [check_for_type_support(t) for t in (Fkin, MoveJoint, SetCommand)]"
      echo "카드 V5 실행 파일·모델·Python 및 ROS 타입 확인 완료"
      exit 0
    fi
    umask 077
    auth_file=$(mktemp /tmp/card-v5-xauth.XXXXXX)
    trap '\''rm -f -- "$auth_file"'\'' EXIT
    cat > "$auth_file"
    export XAUTHORITY="$auth_file"
    if [[ "$mode" == execute ]]; then
      if ! timeout 8s ros2 service list --no-daemon --spin-time 2 -t | grep -F "/onrobot/sendCommand [onrobot_rg_msgs/srv/SetCommand]"; then
        echo "RG2 명령 서비스가 없습니다. 카드 V5 실기 드라이버를 먼저 시작하세요." >&2
        exit 2
      fi
      if ! timeout 10s ros2 service call /dsr01/dsr_controller2/system/get_robot_state dsr_msgs2/srv/GetRobotState "{}" | grep -F "robot_state=1, success=True"; then
        echo "두산 제어기의 STANDBY 상태를 확인하지 못했습니다." >&2
        exit 2
      fi
    fi
    if [[ -n "$LOCKERBOT_CAPTURE_STAGE" ]]; then
      export PYTHONPATH="$base:$PYTHONPATH"
      python3 -B -u "$LOCKERBOT_CAPTURE_STAGE/card_v5_record_bridge.py" "$LOCKERBOT_CAPTURE_STAGE/data" \
        "--$mode" --weights best.pt --device cpu --timeout 90
    else
      python3 -B -u track_card_v5.py "--$mode" --weights best.pt --device cpu --timeout 90
    fi
  ' card-v5 "$mode" < "$input"
