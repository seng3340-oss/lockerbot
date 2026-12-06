#!/usr/bin/env bash
set -eo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
# 모두 이 저장소 안의 파일을 쓴다. 처음 한 번 `bash scripts/lockerbot.sh setup` 이 환경을 만든다.
dsr="${LOCKERBOT_DSR_WS:-$root/ws_dsr}"
python="${LOCKERBOT_LAB_PYTHON:-$root/.venv/bin/python}"
if [[ ! -x "$python" ]]; then
    echo "오류: 파이썬 환경($python)이 없습니다. 먼저 실행하세요: bash scripts/lockerbot.sh setup" >&2
    exit 1
fi

for arg in "$@"; do
    case "$arg" in
        --execute|--teach|--teach=*|--teach-floor|--teach-unknown-bin|--unknown-scan|--hand-teleop-test|--demo-push-store|--demo-pull-retrieve|--demo-card-follow|--drawer-cycle|--drawer-cycle=*|--review-drawer-views)
            [[ -f /opt/ros/jazzy/setup.bash ]] || { echo "오류: ROS 2 Jazzy(/opt/ros/jazzy)가 필요합니다. bash scripts/lockerbot.sh setup 안내를 따르세요." >&2; exit 1; }
            [[ -f "$dsr/install/local_setup.bash" ]] || { echo "오류: 로봇 메시지 빌드($dsr/install)가 없습니다. 먼저 실행하세요: bash scripts/lockerbot.sh setup" >&2; exit 1; }
            source /opt/ros/jazzy/setup.bash
            source "$dsr/install/local_setup.bash"
            export ROS_DOMAIN_ID="${LOCKERBOT_LAB_DOMAIN_ID:-${ROS_DOMAIN_ID:-0}}"
            driver_container="${LOCKERBOT_DRIVER_CONTAINER:-lockerbot_lab_driver}"
            if [[ -n "${LOCKERBOT_LAB_RMW:-}" ]]; then
                export RMW_IMPLEMENTATION="$LOCKERBOT_LAB_RMW"
            elif [[ "${LOCKERBOT_CONTAINER:-}" != "1" ]] \
                 && ! docker ps --format '{{.Names}}' 2>/dev/null | grep -Fxq "$driver_container" \
                 && pgrep -f "m0609_rg2_bringup.*bringup\.launch\.py" >/dev/null 2>&1 \
                 && [[ -n "${RMW_IMPLEMENTATION:-}" ]]; then
                # Host manual bringup (e.g. sodreal) uses the caller shell's RMW (such as rmw_cyclonedds_cpp).
                export RMW_IMPLEMENTATION
            else
                export RMW_IMPLEMENTATION="rmw_fastrtps_cpp"
            fi
            export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"
            if [[ "$RMW_IMPLEMENTATION" == "rmw_fastrtps_cpp" ]]; then
                unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_SUPER_CLIENT ROS_DISCOVERY_SERVER
            fi
            if [[ -n "${LOCKERBOT_LAB_DISCOVERY_SERVER:-}" ]]; then
                export ROS_DISCOVERY_SERVER="$LOCKERBOT_LAB_DISCOVERY_SERVER"
            fi
            break
            ;;
    esac
done

export PYTHONDONTWRITEBYTECODE=1
if [[ "${1:-}" == --unknown-scan ]]; then
    shift
    export OMP_NUM_THREADS="${OMP_NUM_THREADS:-1}" OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
    cd "$root"
    exec "$python" -u -m scripts.lab_unknown_scan "$@"
fi
if [[ "${1:-}" == --hand-teleop-test ]]; then
    shift
    export OMP_NUM_THREADS="${OMP_NUM_THREADS:-1}" OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
    cd "$root"
    exec "$python" -u -m scripts.lab_unknown_inspect "$@"
fi
if [[ "${1:-}" == --demo-push-store ]]; then
    shift
    cd "$root"
    exec "$python" -u -m scripts.lab_drawer_demo push-store "$@"
fi
if [[ "${1:-}" == --demo-pull-retrieve ]]; then
    shift
    cd "$root"
    exec "$python" -u -m scripts.lab_drawer_demo pull-retrieve "$@"
fi
if [[ "${1:-}" == --demo-card-follow ]]; then
    shift
    cd "$root"
    exec "$python" -u -m scripts.lab_drawer_demo card-follow "$@"
fi
exec "$python" -u "$root/scripts/lab_entry.py" "$@"
