#!/usr/bin/env bash
set -eo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
tracker="${LOCKERBOT_CARD_TRACKER:-$HOME/card_tcp_tracking_test}"
dsr="${LOCKERBOT_DSR_WS:-$HOME/ws_cobot_pjt1/ws_dsr}"
python="${LOCKERBOT_LAB_PYTHON:-$tracker/.venv/bin/python}"

for arg in "$@"; do
    case "$arg" in
        --execute|--teach|--teach=*|--teach-floor|--drawer-cycle|--drawer-cycle=*|--review-drawer-views)
            source /opt/ros/jazzy/setup.bash
            source "$dsr/install/local_setup.bash"
            export ROS_DOMAIN_ID="${LOCKERBOT_LAB_DOMAIN_ID:-${ROS_DOMAIN_ID:-0}}"
            export RMW_IMPLEMENTATION="${LOCKERBOT_LAB_RMW:-rmw_fastrtps_cpp}"
            export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"
            unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_SUPER_CLIENT ROS_DISCOVERY_SERVER
            if [[ -n "${LOCKERBOT_LAB_DISCOVERY_SERVER:-}" ]]; then
                export ROS_DISCOVERY_SERVER="$LOCKERBOT_LAB_DISCOVERY_SERVER"
            fi
            break
            ;;
    esac
done

export PYTHONDONTWRITEBYTECODE=1
exec "$python" -u "$root/scripts/lab_entry.py" "$@"
