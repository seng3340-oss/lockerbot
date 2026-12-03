#!/usr/bin/env bash
# lockerbot-lab 컨테이너 시작: ROS 2 + 로봇 드라이버 빌드를 불러오고, 마운트된 저장소에서 명령을 실행한다.
set -e
export HOME="${HOME:-/tmp/lockerbot_home}"
[[ -w "$HOME" ]] || export HOME=/tmp/lockerbot_home
mkdir -p "$HOME"

set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "${LOCKERBOT_DSR_WS:-/opt/lockerbot/ws_dsr}/install/local_setup.bash"

if [[ ! -f /workspace/lockerbot/scripts/lockerbot.sh ]]; then
    echo "[lockerbot-lab] /workspace/lockerbot 에 저장소가 마운트되지 않았습니다. 호스트에서 bash docker/lab/run.sh 로 실행하세요." >&2
fi
if [[ $# -eq 0 || "$1" == "bash" ]] && [[ -t 1 ]]; then
    cat <<'HELP'
[lockerbot-lab] 준비됐습니다. 저장소: /workspace/lockerbot
  bash scripts/lockerbot.sh check                          # 점검(접속·이동 없음)
  bash scripts/lockerbot.sh                                # 출근 시연 실행(드라이버도 이 컨테이너 안에서 켬)
  LOCKERBOT_NLU=rules+formalizer bash scripts/lockerbot.sh # 목표 조건 해석기로 실행
HELP
fi
exec "$@"
