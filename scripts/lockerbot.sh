#!/usr/bin/env bash
# Lockerbot 시연을 한 번에 시작한다. clone 한 저장소만 있으면 된다.
# 기본(시연 기준): 노트북에 로지텍 C270 웹캠(마이크)이 연결되고, 태블릿 UI(http://<노트북IP>:8765/)가 준비된 상태.
#   0) 처음 한 번 필요한 것(파이썬 환경, 음성 모델, 로봇 메시지 빌드, 드라이버 이미지)을 자동으로 준비한다
#   1) 로봇 드라이버를 확인한다(호스트 bringup 또는 Docker 드라이버가 이미 떠 있으면 재사용, 아니면 Docker로 시작)
#   2) 태블릿 UI + 로지텍 C270 마이크 + RealSense D435i 로 출근·외출·퇴근·미인증 물체 관리를 실행한다
#   3) 끝나면(Ctrl+C 포함) 이 스크립트가 켠 드라이버를 정리한다
#   lockerbot-lab 컨테이너(docker/lab/run.sh) 안에서는 드라이버를 Docker 대신 같은 컨테이너의 프로세스로 켠다.
#
# 사용법: bash scripts/lockerbot.sh [명령] [옵션] [-- lab_entry 추가 인자]
#   명령  run(기본) | observe(로봇 없이 얼굴·음성·카드 확인) | teach-floor(서랍 바닥 네 점 교시)
#         setup(처음 준비만 하고 끝냄) | check(준비 상태만 표시)
#   시연 모드 옵션
#         (기본)              태블릿 UI + 로지텍 C270 웹캠 마이크 (--ui --ui-mic C270)
#         --laptop-mic        로지텍 웹캠 대신 노트북 내장(기본) 마이크 사용
#         --terminal, --no-ui 태블릿 UI 없이 터미널 모드로만 실행
#         --tablet-mic        태블릿 브라우저 마이크 사용 (HTTPS 인증서 자동 탐색 또는 --ui-cert/--ui-key 지정)
#   실행 옵션
#         --robot-host IP     로봇 IP (기본 192.168.1.100, LOCKERBOT_ROBOT_HOST)
#         --drawer-plan       서랍 빈 자리 계획 사용 / --no-drawer-plan 중앙 슬롯 사용
#                             (생략하면 서랍 바닥 교시가 1·2층 모두 있을 때만 자동으로 계획 사용)
#         --keep-driver       끝나도 드라이버를 끄지 않음      --no-driver  드라이버를 켜지 않음(이미 별도로 실행 중)
#         --driver-wait SEC   드라이버 준비 대기(기본 150)     --dry-run    실행할 명령만 출력
#         그 밖의 옵션은 lab_entry 로 그대로 전달: --typed-input --no-voice --no-preview --level 1
#         --wall-push --no-unknown-scan --no-card-follow --face-camera C270 ...
set -eo pipefail

project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
scripts="$project_root/scripts"
container="${LOCKERBOT_DRIVER_CONTAINER:-lockerbot_lab_driver}"
space_file="${LOCKERBOT_SPACE_FILE:-$project_root/config/lab/lab-drawer-space.json}"
robot_host="${LOCKERBOT_ROBOT_HOST:-192.168.1.100}"
drawer_plan="auto" keep_driver=0 want_driver=1 driver_wait=150 dry_run=0
ui_mode="tablet"      # tablet(기본 시연 기준) | terminal
mic_mode="webcam"     # webcam(로지텍 C270 기본) | laptop | tablet | custom
has_ui_cert=0
command="run"
extra=()

usage() { sed -n '2,25p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }
die() { printf '오류: %s\n' "$*" >&2; exit 2; }

if [[ $# -gt 0 && "$1" != -* ]]; then
    command="$1"; shift
fi
case "$command" in run|observe|teach-floor|setup|check) ;; *) die "알 수 없는 명령: $command (run | observe | teach-floor | setup | check)" ;; esac

while (( $# )); do
    case "$1" in
        -h|--help) usage; exit 0 ;;
        --terminal|--no-ui) ui_mode="terminal" ;;
        --ui|-ui) ui_mode="tablet" ;;
        --laptop-mic) mic_mode="laptop" ;;
        --tablet-mic) mic_mode="tablet"; ui_mode="tablet" ;;
        --ui-mic|--ui-mic=*|--mic|--mic=*)
            mic_mode="custom"
            extra+=("$1")
            if [[ "$1" == "--ui-mic" || "$1" == "--mic" ]] && [[ $# -ge 2 && "$2" != -* ]]; then
                extra+=("$2"); shift
            fi
            ;;
        --ui-cert|--ui-cert=*)
            has_ui_cert=1
            extra+=("$1")
            if [[ "$1" == "--ui-cert" ]] && [[ $# -ge 2 ]]; then
                extra+=("$2"); shift
            fi
            ;;
        --robot-host) [[ $# -ge 2 ]] || die "--robot-host 값이 없습니다."; robot_host="$2"; shift ;;
        --robot-host=*) robot_host="${1#*=}" ;;
        --drawer-plan) drawer_plan="yes" ;;
        --no-drawer-plan) drawer_plan="no" ;;
        --keep-driver) keep_driver=1 ;;
        --no-driver) want_driver=0 ;;
        --driver-wait) [[ $# -ge 2 ]] || die "--driver-wait 값이 없습니다."; driver_wait="$2"; shift ;;
        --dry-run) dry_run=1 ;;
        --) shift; extra+=("$@"); break ;;
        *) extra+=("$1") ;;
    esac
    shift
done
if [[ "$command" == "setup" ]]; then exec bash "$scripts/setup_lab.sh"; fi
[[ "$robot_host" =~ ^[0-9]{1,3}(\.[0-9]{1,3}){3}$ ]] || die "로봇 IP 형식이 올바르지 않습니다: $robot_host"
[[ "$driver_wait" =~ ^[0-9]+$ ]] || die "--driver-wait 는 초 단위 정수여야 합니다."

# 서랍 바닥 교시(1·2층, 영상 클릭으로 저장된 값)가 모두 있는지
space_ready() {
    python3 - "$space_file" <<'PY'
import json, sys
try:
    floors = json.load(open(sys.argv[1])).get("floors", {})
except (OSError, ValueError):
    sys.exit(1)
sys.exit(0 if all(floors.get(str(level), {}).get("source") == "realsense_click" for level in (1, 2)) else 1)
PY
}

camera_present() { lsusb 2>/dev/null | grep -qi "realsense"; }
in_container=0; [[ "${LOCKERBOT_CONTAINER:-}" == "1" ]] && in_container=1
driver_running() {
    if (( in_container )); then
        pgrep -f "m0609_rg2_bringup.*bringup\.launch\.py" >/dev/null 2>&1
    else
        docker ps --format '{{.Names}}' 2>/dev/null | grep -Fxq "$container" \
            || pgrep -f "m0609_rg2_bringup.*bringup\.launch\.py" >/dev/null 2>&1
    fi
}

# 태블릿 마이크 모드에서 인증서 미지정 시 로컬 상태 디렉토리에서 자동 탐색
auto_tls_args() {
    local ip dir
    ip="$(hostname -I 2>/dev/null | awk '{print $1}')"
    for dir in "$HOME/.local/state/lockerbot/ui-tls-${ip}" "$HOME/.local/state/lockerbot/ui-tls"; do
        if [[ -n "$ip" && -f "$dir/server.crt" && -f "$dir/server.key" ]]; then
            printf '%s\n%s\n' "$dir/server.crt" "$dir/server.key"
            return 0
        fi
    done
    return 1
}

plan_args=()
case "$drawer_plan" in
    yes) plan_args=(--drawer-plan) ;;
    auto) if space_ready; then plan_args=(--drawer-plan); fi ;;
esac

# 시연 기준 UI · 마이크 인자 구성
mode_args=()
mode_summary=""
if [[ "$command" == "run" ]]; then
    if [[ "$ui_mode" == "tablet" ]]; then
        mode_args+=(--ui)
        case "$mic_mode" in
            webcam)
                mode_args+=(--ui-mic C270)
                mode_summary="태블릿 UI + 로지텍 C270 마이크"
                ;;
            laptop)
                mode_args+=(--ui-mic default)
                mode_summary="태블릿 UI + 노트북 기본 마이크"
                ;;
            tablet)
                mode_args+=(--ui-mic tablet)
                if (( ! has_ui_cert )); then
                    mapfile -t tls_pair < <(auto_tls_args || true)
                    if [[ ${#tls_pair[@]} -eq 2 ]]; then
                        mode_args+=(--ui-cert "${tls_pair[0]}" --ui-key "${tls_pair[1]}")
                    fi
                fi
                mode_summary="태블릿 UI + 태블릿 마이크"
                ;;
            custom)
                mode_summary="태블릿 UI + 사용자 지정 마이크"
                ;;
        esac
    else
        case "$mic_mode" in
            webcam)
                mode_summary="터미널 단독 + 로지텍 C270(자동) 마이크"
                ;;
            laptop)
                mode_args+=(--mic default)
                mode_summary="터미널 단독 + 노트북 기본 마이크"
                ;;
            custom)
                mode_summary="터미널 단독 + 사용자 지정 마이크"
                ;;
        esac
    fi
elif [[ "$command" == "observe" ]]; then
    if [[ "$mic_mode" == "laptop" ]]; then
        mode_args+=(--mic default)
        mode_summary="관측 모드 + 노트북 기본 마이크"
    else
        mode_summary="관측 모드"
    fi
fi

lab=(bash "$scripts/run_lockerbot_lab.sh")
case "$command" in
    run) lab_args=(--execute --model-layout --drawer-io controller "${plan_args[@]}" "${mode_args[@]}" "${extra[@]}") ;;
    teach-floor) lab_args=(--teach-floor --drawer-io controller "${extra[@]}") ;;
    observe) lab_args=(--observe "${mode_args[@]}" "${extra[@]}"); want_driver=0 ;;
    check) lab_args=() ;;
esac

if [[ "$command" == "check" ]]; then
    echo "== Lockerbot 점검 (장비 접속·이동 없음) =="
    bash "$scripts/setup_lab.sh" --check || true
    echo "== 장비 =="
    camera_present && echo "  [OK] D435i 인식" || echo "  [주의] D435i 가 USB 에 없습니다"
    if space_ready; then echo "  [OK] 서랍 바닥 교시 1·2층 있음 → 기본으로 서랍 자리 계획 사용"
    else echo "  [안내] 서랍 바닥 교시 없음 → 중앙 슬롯 사용 (교시: bash scripts/lockerbot.sh teach-floor)"; fi
    driver_running && echo "  [OK] 드라이버 실행 중" || echo "  [안내] 드라이버 꺼짐(run 이 자동으로 켭니다)"
    exec bash "$scripts/start_lockerbot_lab_driver.sh" --check --robot-host "$robot_host"
fi

echo "== Lockerbot: $command | ${mode_summary:-기본} | 로봇 $robot_host | 서랍 계획: ${plan_args[*]:-중앙 슬롯} =="
if (( dry_run )); then
    (( want_driver )) && echo "[드라이버] bash $scripts/start_lockerbot_lab_driver.sh --robot-host $robot_host   (준비될 때까지 최대 ${driver_wait}초 대기)"
    echo "[실행] ${lab[*]} ${lab_args[*]}"
    exit 0
fi

# 처음 실행이면 필요한 환경을 자동으로 준비한다(이미 되어 있으면 바로 지나간다)
setup_args=(--for run); [[ "$command" == "observe" ]] && setup_args=(--for observe)
[[ " ${extra[*]} " == *" --test-unknown-face "* ]] && setup_args+=(--skip-face-db)
if ! bash "$scripts/setup_lab.sh" --check "${setup_args[@]}" >/dev/null 2>&1; then
    echo "[준비] 처음 실행이거나 빠진 것이 있어 환경을 준비합니다(이미 된 것은 건너뜁니다)."
    bash "$scripts/setup_lab.sh" "${setup_args[@]}" || die "준비가 끝나지 않았습니다. 위 안내를 따른 뒤 다시 실행하세요."
fi

if [[ "$command" != "observe" ]] && ! camera_present; then
    die "D435i 가 USB 에 없습니다. USB3 포트에 직접 연결한 뒤 lsusb | grep -i realsense 로 확인하세요."
fi

driver_pid="" started_driver=0
cleanup() {
    trap - EXIT INT TERM
    if (( started_driver && ! keep_driver )); then
        echo "[드라이버] 정리합니다."
        if (( in_container )); then
            # setsid 로 띄웠으므로 driver_pid 가 프로세스 그룹 번호다. launch 가 노드를 정리하도록 SIGINT 먼저.
            kill -INT -- "-$driver_pid" 2>/dev/null || true
            for _ in $(seq 1 20); do kill -0 "$driver_pid" 2>/dev/null || break; sleep 0.5; done
            kill -KILL -- "-$driver_pid" 2>/dev/null || true
        else
            docker stop -t 10 "$container" >/dev/null 2>&1 || true
        fi
        [[ -n "$driver_pid" ]] && wait "$driver_pid" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM

if (( want_driver )); then
    if driver_running; then
        echo "[드라이버] 이미 실행 중인 드라이버를 재사용합니다."
    else
        log_dir="$project_root/log/lab_driver"; mkdir -p "$log_dir"
        driver_log="$log_dir/driver_$(date +%Y%m%d_%H%M%S).log"
        echo "[드라이버] 시작합니다(로그: $driver_log). 로봇 $robot_host 에 연결합니다."
        if (( in_container )); then
            setsid bash "$scripts/start_lockerbot_lab_driver.sh" --robot-host "$robot_host" >"$driver_log" 2>&1 &
        else
            bash "$scripts/start_lockerbot_lab_driver.sh" --robot-host "$robot_host" >"$driver_log" 2>&1 &
        fi
        driver_pid=$! started_driver=1
        waited=0
        driver_ready() {
            if (( in_container )); then grep -q "Configured and activated dsr_controller2" "$driver_log"
            else docker logs "$container" 2>&1 | grep -q "Configured and activated dsr_controller2"; fi
        }
        until driver_ready; do
            if ! kill -0 "$driver_pid" 2>/dev/null; then
                echo "[드라이버] 도중에 종료되었습니다. 마지막 로그:" >&2; tail -n 15 "$driver_log" >&2; exit 1
            fi
            (( waited >= driver_wait )) && { echo "[드라이버] ${driver_wait}초 안에 준비되지 않았습니다. 로그: $driver_log" >&2; exit 1; }
            sleep 2; waited=$((waited + 2))
        done
        echo "[드라이버] 준비 완료(${waited}초). 실행을 시작합니다."
        sleep 2
    fi
fi

set +e
"${lab[@]}" "${lab_args[@]}"
status=$?
set -e
exit "$status"
