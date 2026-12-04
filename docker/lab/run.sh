#!/usr/bin/env bash
# 호스트에서 lockerbot-lab 컨테이너를 띄운다. 저장소·카메라·마이크/스피커·화면·로봇 네트워크를 연결한다.
#
# 사용법: bash docker/lab/run.sh [명령...]
#   bash docker/lab/run.sh                                   # 컨테이너 셸
#   bash docker/lab/run.sh bash scripts/lockerbot.sh         # 바로 시연 실행
#   LOCKERBOT_NLU=rules+formalizer bash docker/lab/run.sh bash scripts/lockerbot.sh
#   bash docker/lab/run.sh --restore-db bash scripts/lockerbot.sh   # 기준 DB 로 되돌린 뒤 시연(테스트 반복용)
#   bash docker/lab/run.sh --save-db                                 # 지금 DB 를 기준 DB 로 저장만 하고 끝
# DB·서랍 관측 결과는 호스트 ~/.local/state/lockerbot 에 남는다(호스트 실행과 같은 DB). 컨테이너를 꺼도 지워지지 않는다.
#   기준 DB: ~/.local/state/lockerbot/lab.sqlite3.baseline (되돌리기 전 DB 는 lab.sqlite3.bak-<시각> 으로 남김)
# 환경 변수: LOCKERBOT_IMAGE(기본 soeun0127/lockerbot-lab:jazzy), ROS_DOMAIN_ID, LOCKERBOT_NLU, LOCKERBOT_ROBOT_HOST
set -eo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
image="${LOCKERBOT_IMAGE:-soeun0127/lockerbot-lab:jazzy}"
name="${LOCKERBOT_CONTAINER_NAME:-lockerbot_lab}"
uid="$(id -u)" gid="$(id -g)"
state="$HOME/.local/state/lockerbot"
faces="$HOME/.insightface"           # 얼굴 인식 모델(buffalo_l, 약 280 MB): 한 번 받으면 다시 받지 않는다
voice_cache="$HOME/.cache/lockerbot" # 로봇 음성(TTS) 캐시: 같은 문장은 다시 만들지 않는다
db="$state/lab.sqlite3"
baseline="$db.baseline"

die() { printf '오류: %s\n' "$*" >&2; exit 2; }

mkdir -p "$state" "$faces" "$voice_cache"
case "${1:-}" in
    --save-db)
        [[ -f "$db" ]] || die "DB 가 없습니다: $db"
        cp -p "$db" "$baseline"
        echo "[DB] 기준 DB 로 저장했습니다: $baseline"
        exit 0 ;;
    --restore-db)
        shift
        [[ -f "$baseline" ]] || die "기준 DB 가 없습니다: $baseline  (먼저 bash docker/lab/run.sh --save-db)"
        [[ -f "$db" ]] && cp -p "$db" "$db.bak-$(date +%Y%m%d_%H%M%S)"
        cp -p "$baseline" "$db"
        echo "[DB] 기준 DB 로 되돌렸습니다(이전 DB 는 $db.bak-* 로 남김). 실물도 기준 상태로 놓여 있어야 합니다." ;;
esac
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
      -v "$root:/workspace/lockerbot" -w /workspace/lockerbot
      -v "$state:/tmp/lockerbot_state"          # DB·관측 결과를 호스트에 남긴다(아래에서 HOME 안으로 링크)
      -v "$faces:/tmp/lockerbot_insightface"    # 얼굴 인식 모델(호스트 ~/.insightface 그대로)
      -v "$voice_cache:/tmp/lockerbot_cache")   # 음성 캐시(호스트 ~/.cache/lockerbot 그대로)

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

# HOME 안에 바로 마운트하면 Docker 가 HOME 을 root 소유로 만들어 ~/.ros 를 못 쓴다(드라이버 spawner 가 죽음).
# 그래서 HOME 밖(/tmp/lockerbot_state)에 마운트하고, 시작할 때 사용자 권한으로 ~/.local/state/lockerbot 링크를 만든다.
# 얼굴 인식 모델·음성 캐시도 같은 방법으로 호스트 폴더를 쓴다(컨테이너를 켤 때마다 280 MB 를 다시 받던 문제).
link='mkdir -p "$HOME/.local/state" "$HOME/.cache" \
  && ln -sfn /tmp/lockerbot_state "$HOME/.local/state/lockerbot" \
  && ln -sfn /tmp/lockerbot_insightface "$HOME/.insightface" \
  && ln -sfn /tmp/lockerbot_cache "$HOME/.cache/lockerbot" && exec "$@"'
exec docker "${args[@]}" "$image" bash -c "$link" lockerbot "${@:-bash}"
