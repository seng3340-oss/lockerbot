#!/usr/bin/env bash
# 단일 출근/복귀 능동 관측 실행기. 기본 점검은 무장비이며 드라이버 기동은 명시 실행 때만 한다.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
python="${LOCKERBOT_LAB_PYTHON:-$(dirname -- "$root")/lockerbot_checkout/runtime/app/.venv/bin/python}"
dsr="${LOCKERBOT_DSR_WS:-/home/rokey/ws_cobot_pjt/ws_dsr}"
domain="${LOCKERBOT_LAB_DOMAIN_ID:-30}"
if [[ -n "${LOCKERBOT_STAGE_CONFIG:-}" ]]; then
    config="$LOCKERBOT_STAGE_CONFIG"
elif [[ -f "$root/config/local/stage-observation.json" ]]; then
    config="$root/config/local/stage-observation.json"
else
    config="$root/config/lab/stage-observation.json"
fi
runtime="lab_stage_observation.runtime:build"
method="center_normal"
driver_mode="reuse"
robot_host="${LOCKERBOT_ROBOT_HOST:-}"
driver_wait=150
driver_name="${LOCKERBOT_DRIVER_CONTAINER:-lockerbot_lab_driver}"
prefix="/dsr01/dsr_controller2"
face_override=0
mode="check"
chosen=""
json=0
model=1
native=()
preflight=()
usage() {
    cat <<'EOF'
사용법: bash scripts/run_lockerbot_stage.sh [--check | --import-check | --prepare-assets | --print-command | --live-check | --execute] [옵션]
  기본/--check: 파일·의존 spec만 점검. ROS source/드라이버/센서/DB 접속 없음.
  --import-check: ROS/DSR 환경을 자식에 source한 뒤 장비 금지 import/ABI만 검사.
  --prepare-assets: 기존 얼굴 등록 NPY를 읽기용 NPZ 캐시로만 복원(원본/DB 미수정).
  --live-check: 명시적 ROS 읽기/서비스·카메라 목록 조회. 이동·그리퍼 명령·DB 없음.
  --execute: 자산 준비+정적 점검 뒤 기존 driver를 재사용해 기존 main 실행.
             실제 로봇·그리퍼·서랍·DB 동작이 포함된다. 이번 준비 작업에서는 실행하지 않는다.
  --print-command: 실제 실행할 명령·프로세스 환경만 출력(무동작).
  --python PATH, --dsr-ws PATH, --domain-id N
  --config JSON, --runtime MODULE:FACTORY
    설정 우선순위: --config > LOCKERBOT_STAGE_CONFIG > config/local/stage-observation.json > 저장소 template
  --tray-grasp-method center_normal|reflection   기본 A; 자동 전환 없음.
  --no-model-layout                           저장 교시 사용(기본 기존 모델 생성 경로).
  --teaching/--poses/--calibration/--space-file/--card-holder-file PATH
  --card-weights/--item-weights/--face-models PATH, --prefix NAME
  --drawer-io controller|tool                 기본 controller.
  --driver auto|reuse|start, --robot-host IP, --driver-wait SEC (기본 reuse/IP 불필요/150초)
  --level 1|2, --once, --json(점검 보고서)
실행 기본 인자: --model-layout --drawer-io controller --drawer-plan --active-stage-observation
               --typed-input --no-voice --no-wall-push --tray-grasp-method center_normal
LOCKERBOT_LAB_PYTHON/LOCKERBOT_DSR_WS/LOCKERBOT_LAB_DOMAIN_ID를 지정하면 재사용한다.
실물 후보·경로·노출 동기화 미설정은 연결 완료로 처리하지 않는다. 드라이버는 기존 환경에서 준비한다.
EOF
}
fail() { echo "오류: $*" >&2; exit 2; }
value() { [[ $# -ge 2 && -n "$2" ]] || fail "$1 값이 필요합니다."; }
while (($#)); do
    case "$1" in
        --help|-h) usage; exit 0 ;;
        --check|--import-check|--prepare-assets|--live-check|--execute|--print-command)
            [[ -z "$chosen" || "$chosen" == "$1" ]] || fail "점검/명령 출력/실행 모드는 동시에 선택할 수 없습니다."
            chosen="$1"; mode="${1#--}"; shift ;;
        --python) value "$@"; python="$2"; shift 2 ;;
        --dsr-ws) value "$@"; dsr="$2"; shift 2 ;;
        --domain-id) value "$@"; domain="$2"; shift 2 ;;
        --config) value "$@"; config="$2"; shift 2 ;;
        --runtime) value "$@"; runtime="$2"; shift 2 ;;
        --tray-grasp-method) value "$@"; method="$2"; shift 2 ;;
        --driver) value "$@"; driver_mode="$2"; shift 2 ;;
        --robot-host) value "$@"; robot_host="$2"; shift 2 ;;
        --driver-wait) value "$@"; driver_wait="$2"; shift 2 ;;
        --no-model-layout) model=0; shift ;;
        --model-layout) model=1; shift ;;
        --json) json=1; shift ;;
        --once) native+=("$1"); shift ;;
        --drawer-io|--level)
            value "$@"
            if [[ "$1" == "--drawer-io" ]]; then [[ "$2" == controller || "$2" == tool ]] || fail "drawer-io는 controller/tool입니다."; fi
            if [[ "$1" == "--level" ]]; then [[ "$2" == 1 || "$2" == 2 ]] || fail "level은 1/2입니다."; fi
            native+=("$1" "$2"); shift 2 ;;
        --teaching|--poses|--calibration|--space-file|--card-holder-file|--card-weights|--item-weights|--face-models|--prefix)
            value "$@"
            [[ "$1" != --prefix ]] || prefix="$2"
            [[ "$1" != --face-models ]] || face_override=1
            native+=("$1" "$2"); preflight+=("$1" "$2"); shift 2 ;;
        *) fail "지원하지 않는 인자: $1 (--help 참고)" ;;
    esac
done
[[ "$domain" =~ ^[0-9]+$ ]] || fail "domain-id는 정수입니다."
((10#$domain <= 232)) || fail "domain-id는 0~232입니다."
[[ "$method" == center_normal || "$method" == reflection ]] || fail "파지 방식은 center_normal/reflection입니다."
[[ "$driver_mode" == auto || "$driver_mode" == reuse || "$driver_mode" == start ]] || fail "driver는 auto/reuse/start입니다."
[[ "$driver_wait" =~ ^[0-9]{1,4}$ ]] && ((10#$driver_wait > 0)) || fail "driver-wait는 양의 초 단위 정수입니다."
if [[ -n "$robot_host" ]]; then
    [[ "$robot_host" =~ ^[0-9]{1,3}(\.[0-9]{1,3}){3}$ ]] || fail "robot-host는 확인한 로봇의 IPv4 주소입니다."
    IFS=. read -r -a octets <<< "$robot_host"
    for octet in "${octets[@]}"; do ((10#$octet <= 255)) || fail "robot-host IPv4 범위 오류"; done
fi
[[ "$driver_name" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]*$ ]] || fail "driver container 이름 형식 오류"
command=(bash "$root/scripts/run_lockerbot_lab.sh" --execute --drawer-io controller --drawer-plan
         --active-stage-observation --stage-observation-config "$config" --stage-observation-runtime "$runtime"
         --tray-grasp-method "$method" --typed-input --no-voice --no-wall-push)
if ((model)); then command+=(--model-layout); fi
command+=("${native[@]}")
if [[ "$mode" == print-command ]]; then
    printf '%q ' env "LOCKERBOT_LAB_PYTHON=$python" "LOCKERBOT_DSR_WS=$dsr" "LOCKERBOT_LAB_DOMAIN_ID=$domain" "PYTHONDONTWRITEBYTECODE=1" "${command[@]}"
    printf '\n'
    exit 0
fi
[[ -f "$python" && -x "$python" ]] || fail "선택한 Python을 실행할 수 없습니다: $python (권한/경로/마운트 noexec를 확인하세요; 설치하지 않았습니다.)"
if [[ "$mode" == prepare-assets ]]; then
    exec "$python" -B "$root/scripts/lab_stage_assets.py" --prepare --json
fi
if [[ "$mode" == execute && "$face_override" == 0 ]]; then
    # 기존 NPZ가 있으면 그대로 사용하며, 없을 때만 원본 등록 배열 형식 복원.
    face_models="$("$python" -B "$root/scripts/lab_stage_assets.py" --prepare --print-face-models)" || fail "얼굴 자료 형식 준비 실패; 원본/운영 DB 변경 없음"
    native+=(--face-models "$face_models")
    preflight+=(--face-models "$face_models")
    command+=(--face-models "$face_models")
fi
source_client_environment() {
    [[ -f /opt/ros/jazzy/setup.bash && -f "$dsr/install/local_setup.bash" ]] || fail "기존 ROS/DSR setup 파일이 필요합니다. 설치하지 않았습니다."
    set +u
    source /opt/ros/jazzy/setup.bash
    source "$dsr/install/local_setup.bash"
    set -u
    export ROS_DOMAIN_ID="$domain" RMW_IMPLEMENTATION="${LOCKERBOT_LAB_RMW:-rmw_fastrtps_cpp}"
    export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"
    unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_SUPER_CLIENT ROS_DISCOVERY_SERVER
    [[ -z "${LOCKERBOT_LAB_DISCOVERY_SERVER:-}" ]] || export ROS_DISCOVERY_SERVER="$LOCKERBOT_LAB_DISCOVERY_SERVER"
}
if [[ "$mode" == import-check ]]; then
    source_client_environment
    imports=("$python" -B "$root/scripts/lab_stage_preflight.py" --import-check)
    if ((json)); then imports+=(--json); fi
    exec "${imports[@]}"
fi
if [[ "$mode" == live-check ]]; then
    source_client_environment
    exec "$python" -B "$root/scripts/lab_stage_preflight.py" --live-check --python "$python" --dsr-ws "$dsr" \
        --domain-id "$domain" --config "$config" --runtime "$runtime" "${preflight[@]}"
fi
check=("$python" -B "$root/scripts/lab_stage_preflight.py" --check --python "$python" --dsr-ws "$dsr"
       --domain-id "$domain" --config "$config" --runtime "$runtime" --robot-host "$robot_host"
       --driver-mode "$driver_mode" --driver-wait "$driver_wait" "${preflight[@]}")
if ((!model)); then check+=(--no-model-layout); fi
if ((json)); then check+=(--json); fi
set +e
PYTHONDONTWRITEBYTECODE=1 "${check[@]}"
status=$?
set -e
if ((status != 0)); then
    if ((status == 126 || status == 127)); then
        echo "오류: Python/셸 실행 자체 실패(code=$status). interpreter·공유 라이브러리·noexec·경로를 확인하세요." >&2
    else
        echo "정적 사전 점검이 준비 미완료를 보고했습니다. 드라이버/센서/DB는 열지 않았습니다." >&2
    fi
    exit "$status"
fi
[[ "$mode" == execute ]] || exit 0
# 이 아래는 명시 --execute에서만 실행한다. 원본 driver/실행기를 쓰며 설치·pull·sudo는 하지 않는다.
export LOCKERBOT_LAB_PYTHON="$python" LOCKERBOT_DSR_WS="$dsr" LOCKERBOT_LAB_DOMAIN_ID="$domain"
export PYTHONDONTWRITEBYTECODE=1
source_client_environment
"$python" -B "$root/scripts/lab_stage_preflight.py" --import-check || fail "import/ABI 점검 실패; 드라이버 기동/카메라 준비/수납을 시작하지 않았습니다."
readiness_log="$(mktemp "${TMPDIR:-/tmp}/lockerbot-stage-readiness.XXXXXX.log")"
query_driver() {
    "$python" -B "$root/scripts/lab_stage_preflight.py" --live-check --hardware-only --controller-only \
        --connect-timeout 3 --prefix "$prefix" >"$readiness_log" 2>&1
}
if query_driver; then
    echo "기존 controller/TCP/그리퍼 service를 재사용합니다(동작 명령 없음)."
else
    if [[ "$driver_mode" == reuse ]]; then
        cat "$readiness_log" >&2
        fail "기존 드라이버가 준비되지 않았습니다. 새 드라이버를 기동하지 않았습니다."
    fi
    existing=0
    if [[ "${LOCKERBOT_CONTAINER:-}" == 1 ]]; then
        pgrep -f "m0609_rg2_bringup bringup.launch.py mode:=real" >/dev/null 2>&1 && existing=1 || true
    else
        command -v docker >/dev/null 2>&1 || fail "기존 driver 미준비 및 docker 없음(설치하지 않음)."
        if docker container inspect "$driver_name" >/dev/null 2>&1; then
            [[ "$(docker inspect --format '{{.State.Running}}' "$driver_name")" == true ]] || fail "동명 중지 컨테이너 $driver_name 유지 중; 자동 삭제/교체하지 않았습니다."
            existing=1
        fi
    fi
    driver_pid=""
    if ((existing)); then
        echo "기존 드라이버를 유지하며 준비를 기다립니다. 로그: $readiness_log"
    else
        [[ -n "$robot_host" ]] || fail "실물 로봇 IP 미설정: --robot-host 또는 LOCKERBOT_ROBOT_HOST로 확인한 주소를 지정해야 새 드라이버를 시작합니다. 예시 주소로 연결하지 않았습니다."
        [[ "$(basename -- "$dsr")" == ws_dsr ]] || fail "기존 driver 실행기는 */ws_dsr workspace를 요구합니다. 외부 workspace는 수정하지 않았습니다."
        driver_log="$(mktemp "${TMPDIR:-/tmp}/lockerbot-stage-driver.XXXXXX.log")"
        echo "기존 driver 실행기로 기동합니다. 로봇 $robot_host, 로그: $driver_log"
        bash "$root/scripts/start_lockerbot_lab_driver.sh" --robot-host "$robot_host" --ros-domain-id "$domain" \
            --cobot1-root "$(dirname -- "$dsr")" --name "$driver_name" >"$driver_log" 2>&1 &
        driver_pid=$!
    fi
    deadline=$((SECONDS + 10#$driver_wait))
    until query_driver; do
        if [[ -n "$driver_pid" ]] && ! kill -0 "$driver_pid" 2>/dev/null; then
            tail -n 25 "$driver_log" >&2
            fail "드라이버 기동 프로세스 종료. 자동 설치/재기동하지 않습니다."
        fi
        if ((SECONDS >= deadline)); then
            cat "$readiness_log" >&2
            [[ -z "$driver_pid" ]] || tail -n 25 "$driver_log" >&2
            fail "driver 준비 ${driver_wait}초 상한 도달. 기존 드라이버는 정지/삭제하지 않았습니다."
        fi
        sleep 1
    done
fi
# pipeline을 열지 않고 D435i 목록까지 확인한다. 실제 노출/경로 검증은 원래 main/runtime이 담당한다.
"$python" -B "$root/scripts/lab_stage_preflight.py" --live-check --hardware-only --connect-timeout 3 --prefix "$prefix" || fail "연결 조회 실패; 준비 이동/수납을 시작하지 않았습니다."
exec "${command[@]}"
