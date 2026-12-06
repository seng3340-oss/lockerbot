#!/usr/bin/env bash
# 실제 트레이 수납 단독 시험. 드라이버/패키지를 자동 설치하거나 시작하지 않는다.
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
dsr="${LOCKERBOT_DSR_WS:-$root/ws_dsr}"
python="${LOCKERBOT_LAB_PYTHON:-$root/.venv/bin/python}"

# 도움말은 ROS/RealSense가 없는 PC에서도 읽을 수 있다.
for arg in "$@"; do
    case "$arg" in -h|--help) exec "${LOCKERBOT_LAB_PYTHON:-python3}" "$root/scripts/lab_tray_test.py" --help ;; esac
done
[[ -x "$python" ]] || { echo "오류: 기존 출근 실행 파이썬을 LOCKERBOT_LAB_PYTHON으로 지정하거나 프로젝트 .venv를 준비하세요." >&2; exit 1; }
[[ -f /opt/ros/jazzy/setup.bash ]] || { echo "오류: ROS 2 Jazzy 환경이 필요합니다." >&2; exit 1; }
[[ -f "$dsr/install/local_setup.bash" ]] || { echo "오류: 기존 로봇 메시지 워크스페이스를 LOCKERBOT_DSR_WS로 지정하세요: $dsr" >&2; exit 1; }
source /opt/ros/jazzy/setup.bash
source "$dsr/install/local_setup.bash"
export ROS_DOMAIN_ID="${LOCKERBOT_LAB_DOMAIN_ID:-${ROS_DOMAIN_ID:-0}}"
export RMW_IMPLEMENTATION="${LOCKERBOT_LAB_RMW:-rmw_fastrtps_cpp}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_SUPER_CLIENT ROS_DISCOVERY_SERVER
if [[ -n "${LOCKERBOT_LAB_DISCOVERY_SERVER:-}" ]]; then
    export ROS_DISCOVERY_SERVER="$LOCKERBOT_LAB_DISCOVERY_SERVER"
fi
export PYTHONDONTWRITEBYTECODE=1
exec "$python" -u "$root/scripts/lab_tray_test.py" "$@"
