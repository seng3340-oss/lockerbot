#!/usr/bin/env bash
# 호스트에서 lockerbot-lab 컨테이너를 띄운다. 저장소·카메라·마이크/스피커·화면·로봇 네트워크를 연결한다.
#
# 사용법: bash docker/lab/run.sh [명령...]
#   bash docker/lab/run.sh                                   # 컨테이너 셸
#   bash docker/lab/run.sh bash scripts/lockerbot.sh         # 바로 시연 실행
#   LOCKERBOT_NLU=rules+formalizer bash docker/lab/run.sh bash scripts/lockerbot.sh
# 환경 변수: LOCKERBOT_IMAGE(기본 soeun0127/lockerbot-lab:jazzy), ROS_DOMAIN_ID, LOCKERBOT_NLU, LOCKERBOT_ROBOT_HOST
set -eo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
image="${LOCKERBOT_IMAGE:-soeun0127/lockerbot-lab:jazzy}"
name="${LOCKERBOT_CONTAINER_NAME:-lockerbot_lab}"
uid="$(id -u)" gid="$(id -g)"

die() { printf '오류: %s\n' "$*" >&2; exit 2; }
command -v docker >/dev/null || die "docker 가 필요합니다."
docker image inspect "$image" >/dev/null 2>&1 \
    || die "이미지가 없습니다: $image  → docker pull $image  또는  docker build -f docker/lab/Dockerfile -t $image ."
docker ps --format '{{.Names}}' | grep -Fxq "$name" && die "컨테이너 $name 가 이미 실행 중입니다(같은 로봇에 두 번 접속 방지). docker exec -it $name bash 로 들어가세요."

tty=(-i); [[ -t 0 && -t 1 ]] && tty=(-it)
args=(run --rm "${tty[@]}" --init --name "$name"
      --network host --ipc host            # 로봇(TCP)·그리퍼(Modbus)·호스트 ROS 와 같은 네트워크/DDS
      --privileged -v /dev:/dev             # D435i(USB) 와 장치 재연결
      --user "$uid:$gid" --group-add audio --group-add video
      -e HOME=/tmp/lockerbot_home
      -v "$root:/workspace/lockerbot" -w /workspace/lockerbot)

# 화면(OpenCV 미리보기): X11. Wayland 데스크톱도 XWayland 로 동작한다.
if [[ -n "$DISPLAY" && -d /tmp/.X11-unix ]]; then
    args+=(-e DISPLAY="$DISPLAY" -v /tmp/.X11-unix:/tmp/.X11-unix)
    command -v xhost >/dev/null && xhost "+SI:localuser:$(id -un)" >/dev/null 2>&1 || true
else
    echo "[안내] DISPLAY 가 없어 미리보기 창 없이 실행합니다(lab_entry 에 --no-preview 를 붙이세요)."
fi

# 마이크·스피커: 호스트 PulseAudio/PipeWire 소켓
pulse="${XDG_RUNTIME_DIR:-/run/user/$uid}/pulse"
if [[ -S "$pulse/native" ]]; then
    args+=(-v "$pulse:/run/user/$uid/pulse" -e PULSE_SERVER="unix:/run/user/$uid/pulse/native"
           -e XDG_RUNTIME_DIR="/run/user/$uid")
else
    echo "[주의] PulseAudio 소켓($pulse/native)이 없어 소리 입출력이 안 될 수 있습니다."
fi

for var in ROS_DOMAIN_ID LOCKERBOT_NLU LOCKERBOT_ROBOT_HOST LOCKERBOT_TTS OPENAI_MODEL VOICE_MIC_DEVICE; do
    [[ -n "${!var}" ]] && args+=(-e "$var=${!var}")
done

exec docker "${args[@]}" "$image" "${@:-bash}"
