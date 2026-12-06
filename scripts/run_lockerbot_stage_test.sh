#!/usr/bin/env bash
# 모듈 단독 시험. 기본 점검은 무장비이며 실제 구동은 --execute에서만 허용한다.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
python="${LOCKERBOT_LAB_PYTHON:-$(dirname -- "$root")/lockerbot_checkout/runtime/app/.venv/bin/python}"
dsr="${LOCKERBOT_DSR_WS:-/home/rokey/ws_cobot_pjt/ws_dsr}"
domain="${LOCKERBOT_LAB_DOMAIN_ID:-30}"
if [[ -n "${LOCKERBOT_STAGE_TEST_CONFIG:-}" ]]; then
    config="$LOCKERBOT_STAGE_TEST_CONFIG"
elif [[ -n "${LOCKERBOT_STAGE_CONFIG:-}" ]]; then
    config="$LOCKERBOT_STAGE_CONFIG"
elif [[ -f "$root/config/local/stage-observation-test.json" ]]; then
    config="$root/config/local/stage-observation-test.json"
elif [[ -f "$root/config/lab/stage-observation-test.json" ]]; then
    config="$root/config/lab/stage-observation-test.json"
elif [[ -f "$root/config/local/stage-observation.json" ]]; then
    config="$root/config/local/stage-observation.json"
else
    config="$root/config/lab/stage-observation.json"
fi
runtime="lab_stage_observation.runtime:build"
mode="check"; selected_mode=""
operation="store"; selected_operation=""
model=1; model_explicit=0; json=0
method="center_normal"; drawer_io="controller"; prefix="/dsr01/dsr_controller2"; level=2
driver_mode="reuse"; driver_wait=150
robot_host="${LOCKERBOT_ROBOT_HOST:-}"
driver_name="${LOCKERBOT_DRIVER_CONTAINER:-lockerbot_lab_driver}"
runner_options=(); file_options=()
usage() {
    cat <<'EOF'
사용법: bash scripts/run_lockerbot_stage_test.sh [--check | --import-check | --live-check | --print-command | --execute] [옵션]
  기본/--check: 모듈 전용 파일·의존 점검. ROS source/드라이버/카메라/DB 접속 없음.
  --import-check: 기존 ROS 환경에서 무장비 import/ABI만 검사.
  --live-check: 명시적 읽기 전용 연결 조회. 이동·그리퍼 명령·DB 없음.
  --print-command: 모듈 단독 실행 명령만 출력. 설치·연결·드라이버 실행 없음.
  --execute: 실제 관측 이동과 기존 RG2 초기 준비를 실행.
  --store: 기본 모드. 능동 관측부터 기존 파지·서랍 수납까지 실행. 운영 DB 대신 시험 기록 사용.
  --observe-only: 명시한 경우에만 관측 전용. 파지·서랍·업무 절차 없음.
  --config PATH, --runtime MODULE:FACTORY, --tray-grasp-method center_normal|reflection
  --model-layout(기본) | --no-model-layout
  --teaching/--poses/--calibration/--space-file/--item-weights/--log-dir PATH
  --prefix NAME, --drawer-io controller|tool, --level 1|2, --no-preview
  --python PATH, --dsr-ws PATH, --domain-id N, --json(점검 보고서)
  --driver reuse|auto|start, --robot-host IPv4, --driver-wait SEC
드라이버 재사용이 기본입니다. start도 기존 프로세스/컨테이너를 교체·재시작하지 않습니다.
실행 중인 기존 드라이버는 준비를 최대 driver-wait(기본 150초) 동안 기다립니다.
얼굴·카드·근태·운영 DB와 전체 업무 실행기는 호출하지 않습니다.
EOF
}
fail() { echo "오류: $*" >&2; exit 2; }
value() { [[ $# -ge 2 && -n "$2" ]] || fail "$1 값이 필요합니다."; }
while (($#)); do
    case "$1" in
        --help|-h) usage; exit 0 ;;
        --check|--import-check|--live-check|--print-command|--execute)
            [[ -z "$selected_mode" || "$selected_mode" == "$1" ]] || fail "점검/명령 출력/실행 모드를 동시에 선택할 수 없습니다."
            selected_mode="$1"; mode="${1#--}"; shift ;;
        --observe-only|--store)
            [[ -z "$selected_operation" || "$selected_operation" == "$1" ]] || fail "관측 전용과 수납 모드를 동시에 선택할 수 없습니다."
            selected_operation="$1"; operation="${1#--}"; shift ;;
        --python) value "$@"; python="$2"; shift 2 ;;
        --dsr-ws) value "$@"; dsr="$2"; shift 2 ;;
        --domain-id) value "$@"; domain="$2"; shift 2 ;;
        --config) value "$@"; config="$2"; shift 2 ;;
        --runtime) value "$@"; runtime="$2"; shift 2 ;;
        --tray-grasp-method) value "$@"; method="$2"; shift 2 ;;
        --prefix) value "$@"; prefix="$2"; shift 2 ;;
        --drawer-io) value "$@"; drawer_io="$2"; shift 2 ;;
        --level) value "$@"; level="$2"; shift 2 ;;
        --driver) value "$@"; driver_mode="$2"; shift 2 ;;
        --driver-wait) value "$@"; driver_wait="$2"; shift 2 ;;
        --robot-host) value "$@"; robot_host="$2"; shift 2 ;;
        --model-layout) model=1; model_explicit=1; shift ;;
        --no-model-layout) model=0; model_explicit=1; shift ;;
        --json) json=1; shift ;;
        --no-preview) runner_options+=("$1"); shift ;;
        --teaching|--poses|--calibration|--space-file|--item-weights)
            value "$@"; file_options+=("$1" "$2"); shift 2 ;;
        --log-dir|--contact-z|--card-view-dx|--card-view-tilt)
            value "$@"; runner_options+=("$1" "$2"); shift 2 ;;
        *) fail "지원하지 않는 인자: $1 (--help 참고)" ;;
    esac
done
[[ "$domain" =~ ^[0-9]{1,3}$ ]] && ((10#$domain <= 232)) || fail "domain-id는 0~232 정수입니다."
[[ "$method" == center_normal || "$method" == reflection ]] || fail "파지 방식은 center_normal/reflection입니다."
[[ "$drawer_io" == controller || "$drawer_io" == tool ]] || fail "drawer-io는 controller/tool입니다."
[[ "$level" == 1 || "$level" == 2 ]] || fail "level은 1/2입니다."
[[ "$driver_mode" == reuse || "$driver_mode" == auto || "$driver_mode" == start ]] || fail "driver는 reuse/auto/start입니다."
[[ "$driver_wait" =~ ^[0-9]{1,4}$ ]] && ((10#$driver_wait > 0)) || fail "driver-wait는 양의 초 단위 정수입니다."
[[ "$driver_name" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]*$ ]] || fail "driver container 이름 형식 오류"
if [[ -n "$robot_host" ]]; then
    [[ "$robot_host" =~ ^[0-9]{1,3}(\.[0-9]{1,3}){3}$ ]] || fail "robot-host는 확인한 로봇의 IPv4 주소입니다."
    IFS=. read -r -a octets <<< "$robot_host"
    for octet in "${octets[@]}"; do ((10#$octet <= 255)) || fail "robot-host IPv4 범위 오류"; done
fi
command=("$python" -B -u "$root/scripts/lab_stage_test.py" --execute "--$operation"
         --config "$config" --runtime "$runtime" --tray-grasp-method "$method"
         --drawer-io "$drawer_io" --prefix "$prefix" --level "$level"
         --typed-input --no-voice --no-wall-push "${file_options[@]}" "${runner_options[@]}")
if ((model_explicit)); then
    if ((model)); then command+=(--model-layout); else command+=(--no-model-layout); fi
fi
if [[ "$mode" == print-command ]]; then
    printf '%q ' env "LOCKERBOT_LAB_PYTHON=$python" "LOCKERBOT_DSR_WS=$dsr" "LOCKERBOT_LAB_DOMAIN_ID=$domain" \
        "PYTHONDONTWRITEBYTECODE=1" "${command[@]}"
    printf '\n'
    exit 0
fi
[[ -f "$python" && -x "$python" ]] || fail "선택한 Python을 실행할 수 없습니다: $python (경로/권한/noexec를 확인하세요; 설치하지 않았습니다.)"
checks=(--module-only --python "$python" --dsr-ws "$dsr" --domain-id "$domain"
        --config "$config" --runtime "$runtime" --prefix "$prefix" --robot-host "$robot_host"
        --driver-mode "$driver_mode" --driver-wait "$driver_wait" "${file_options[@]}")
if [[ "$operation" == observe-only ]]; then checks+=(--observation-only); fi
if ((model_explicit)); then
    if ((model)); then checks+=(--model-layout); else checks+=(--no-model-layout); fi
fi
if ((json)); then checks+=(--json); fi
source_client_environment() {
    [[ -f "/opt/ros/jazzy/setup.bash" && -f "$dsr/install/local_setup.bash" ]] || fail "기존 ROS/DSR setup 파일이 필요합니다. 설치하지 않았습니다."
    set +u
    source "/opt/ros/jazzy/setup.bash"
    source "$dsr/install/local_setup.bash"
    set -u
    export ROS_DOMAIN_ID="$domain" RMW_IMPLEMENTATION="${LOCKERBOT_LAB_RMW:-rmw_fastrtps_cpp}"
    export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"
    unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_SUPER_CLIENT ROS_DISCOVERY_SERVER
    [[ -z "${LOCKERBOT_LAB_DISCOVERY_SERVER:-}" ]] || export ROS_DISCOVERY_SERVER="$LOCKERBOT_LAB_DISCOVERY_SERVER"
}
if [[ "$mode" == import-check || "$mode" == live-check ]]; then
    source_client_environment
    exec "$python" -B "$root/scripts/lab_stage_preflight.py" "--$mode" "${checks[@]}"
fi
set +e
PYTHONDONTWRITEBYTECODE=1 "$python" -B "$root/scripts/lab_stage_preflight.py" --check "${checks[@]}"
status=$?
set -e
if ((status != 0)); then
    echo "모듈 사전 점검이 실패했습니다(code=$status). 드라이버/센서/DB를 열지 않았습니다." >&2
    exit "$status"
fi
[[ "$mode" == execute ]] || exit 0
export LOCKERBOT_LAB_PYTHON="$python" LOCKERBOT_DSR_WS="$dsr" LOCKERBOT_LAB_DOMAIN_ID="$domain"
export PYTHONDONTWRITEBYTECODE=1
source_client_environment
"$python" -B "$root/scripts/lab_stage_preflight.py" --import-check --module-only || fail "import/ABI 점검 실패; 준비 동작을 시작하지 않았습니다."
readiness_log="$(mktemp "${TMPDIR:-/tmp}/lockerbot-stage-test-readiness.XXXXXX.log")"
query_driver() {
    "$python" -B "$root/scripts/lab_stage_preflight.py" --live-check --module-only --hardware-only --controller-only \
        --connect-timeout 3 --prefix "$prefix" >"$readiness_log" 2>&1
}
if query_driver; then
    echo "기존 controller/TCP/그리퍼 service를 재사용합니다(동작 명령 없음)."
else
    existing=0
    if [[ "${LOCKERBOT_CONTAINER:-}" == 1 ]]; then
        pgrep -f "m0609_rg2_bringup bringup.launch.py mode:=real" >/dev/null 2>&1 && existing=1 || true
    else
        if ! command -v docker >/dev/null 2>&1; then
            cat "$readiness_log" >&2
            fail "기존 driver 미준비 및 docker 없음(설치하지 않음)."
        fi
        if docker container inspect "$driver_name" >/dev/null 2>&1; then
            if [[ "$(docker inspect --format '{{.State.Running}}' "$driver_name")" != true ]]; then
                cat "$readiness_log" >&2
                fail "동명 중지 컨테이너 $driver_name 유지 중; 자동 삭제/교체하지 않았습니다."
            fi
            existing=1
        fi
    fi
    if [[ "$driver_mode" == reuse && "$existing" == 0 ]]; then
        cat "$readiness_log" >&2
        fail "실행 중인 기존 드라이버가 없습니다. 재사용 모드이므로 새 드라이버를 기동하지 않았습니다."
    fi
    driver_pid=""
    if ((existing)); then
        echo "기존 드라이버를 유지하며 준비를 기다립니다. 로그: $readiness_log"
    else
        [[ -n "$robot_host" ]] || fail "확인한 로봇 IP가 필요합니다: --robot-host 또는 LOCKERBOT_ROBOT_HOST. 예시 주소로 연결하지 않았습니다."
        [[ "$(basename -- "$dsr")" == ws_dsr ]] || fail "기존 driver 실행기는 */ws_dsr workspace를 요구합니다. 외부 workspace를 수정하지 않았습니다."
        driver_log="$(mktemp "${TMPDIR:-/tmp}/lockerbot-stage-test-driver.XXXXXX.log")"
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
"$python" -B "$root/scripts/lab_stage_preflight.py" --live-check --module-only --hardware-only \
    --connect-timeout 3 --prefix "$prefix" || fail "연결 조회 실패; 준비 이동/수납을 시작하지 않았습니다."
exec "${command[@]}"
