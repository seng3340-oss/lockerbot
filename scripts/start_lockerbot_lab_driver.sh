#!/usr/bin/env bash
# 실험실 실물 M0609 + OnRobot RG2 드라이버 실행기 (로컬 이미지 soeun0127/ros2-robot-dev:jazzy-rs).
#
# 하는 일
#   - 기존 ros2 브링업(m0609_rg2_bringup bringup.launch.py mode:=real)을 그대로 실행한다.
#   - 이 저장소의 ws_dsr/install(bash scripts/lockerbot.sh setup 이 빌드)을 읽기 전용으로 마운트해 쓴다. 전역 pip는 수정하지 않는다.
#   - 이미지의 pymodbus 3.16.2(device_id) 와 overlay 의 onrobot_rg_control(slave=, pymodbus<3.10) 차이는
#     scripts/lab_modbus_compat.py 가 프로세스 메모리에서만 흡수한다(ROS 서비스 /onrobot/sendCommand 등은 그대로).
#   - 호스트 DDS 를 쓰도록 --network host --ipc host 로 띄운다(--ipc host 없이는 호스트 Fast DDS 클라이언트 응답이 오지 않음을 실측).
#     ROS_DOMAIN_ID 기본값은 호스트 값과 같다. 이미지에는 Fast DDS 만 있으므로 호스트 클라이언트도 rmw_fastrtps_cpp 를 써야 한다.
#   - 이미지에 없는 것(Poco/pcre 공유 라이브러리, rviz2)은 호스트 라이브러리 읽기 전용 마운트와
#     컨테이너 안 임시 대체 실행 파일로 메운다(이미지 변경 없음).
#
# lockerbot-lab 이미지(docker/lab) 안에서 부르면(LOCKERBOT_CONTAINER=1) 새 컨테이너를 띄우지 않고 같은 브링업을
# 이 컨테이너의 프로세스로 실행한다. 이미지에 드라이버 빌드·Poco·pcre·rviz2 가 들어 있어 호스트 마운트가 필요 없다.
#
# 실물 로봇 IP 는 반드시 명시한다(--robot-host). --check 는 장비에 접속하지 않고 이동 명령도 보내지 않는다.
set -eo pipefail

project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
compat_file="$project_root/scripts/lab_modbus_compat.py"

usage() {
    cat <<'USAGE'
사용법: start_lockerbot_lab_driver.sh [--check | --print-command] [옵션] [-- ros2 launch 추가 인자...]

필수(실행 시)
  --robot-host IP        실물 로봇(DRCF) IP. 예: 192.168.1.100   [LOCKERBOT_ROBOT_HOST]
                         (--check/--print-command 에서는 생략 가능, 접속은 하지 않음)
옵션
  --robot-port N         로봇 포트 (기본 12345)                    [LOCKERBOT_ROBOT_PORT]
  --ros-domain-id N      ROS_DOMAIN_ID (기본: 호스트의 ROS_DOMAIN_ID, 없으면 0)  [LOCKERBOT_LAB_DOMAIN_ID]
  --rmw NAME             RMW 구현 (기본 rmw_fastrtps_cpp; 이미지에 있는 것만 가능) [LOCKERBOT_LAB_RMW]
  --discovery-server A   Fast DDS Discovery Server 주소(host:port). 기본은 사용 안 함 [LOCKERBOT_LAB_DISCOVERY_SERVER]
  --cobot1-root DIR      ws_dsr/install 이 있는 루트 (기본: 이 저장소)  [LOCKERBOT_COBOT1_ROOT]
  --image NAME           컨테이너 이미지 (기본 soeun0127/ros2-robot-dev:jazzy-rs)   [LOCKERBOT_LAB_IMAGE]
  --name NAME            컨테이너 이름 (기본 lockerbot_lab_driver)
모드
  --check                접속·이동 없이 환경만 점검(이미지, overlay, 라이브러리, 호환 계층, 인터페이스, DDS 설정)
  --print-command        실행할 docker 명령만 출력하고 종료
  -h, --help             도움말
참고
  그리퍼 IP(192.168.1.1)·Modbus unit(65)은 기존 브링업 launch 에 고정되어 있다.
  호스트 DDS 환경변수(ROS_DISCOVERY_SERVER 등)는 컨테이너로 넘기지 않는다. 필요하면 위 옵션으로 명시한다.
USAGE
}

die() { printf '오류: %s\n' "$*" >&2; exit 2; }

mode="run"
robot_host="${LOCKERBOT_ROBOT_HOST:-}"
robot_port="${LOCKERBOT_ROBOT_PORT:-12345}"
domain_id="${LOCKERBOT_LAB_DOMAIN_ID:-${ROS_DOMAIN_ID:-0}}"
rmw="${LOCKERBOT_LAB_RMW:-rmw_fastrtps_cpp}"
discovery_server="${LOCKERBOT_LAB_DISCOVERY_SERVER:-}"
cobot1_root="${LOCKERBOT_COBOT1_ROOT:-$project_root}"
image="${LOCKERBOT_LAB_IMAGE:-soeun0127/ros2-robot-dev:jazzy-rs}"
container_name="lockerbot_lab_driver"
launch_extra=()

while (( $# )); do
    case "$1" in
        --check) mode="check" ;;
        --print-command) mode="print" ;;
        --robot-host) [[ $# -ge 2 ]] || die "--robot-host 값이 없습니다."; robot_host="$2"; shift ;;
        --robot-host=*) robot_host="${1#*=}" ;;
        --robot-port) [[ $# -ge 2 ]] || die "--robot-port 값이 없습니다."; robot_port="$2"; shift ;;
        --robot-port=*) robot_port="${1#*=}" ;;
        --ros-domain-id) [[ $# -ge 2 ]] || die "--ros-domain-id 값이 없습니다."; domain_id="$2"; shift ;;
        --ros-domain-id=*) domain_id="${1#*=}" ;;
        --rmw) [[ $# -ge 2 ]] || die "--rmw 값이 없습니다."; rmw="$2"; shift ;;
        --rmw=*) rmw="${1#*=}" ;;
        --discovery-server) [[ $# -ge 2 ]] || die "--discovery-server 값이 없습니다."; discovery_server="$2"; shift ;;
        --discovery-server=*) discovery_server="${1#*=}" ;;
        --cobot1-root) [[ $# -ge 2 ]] || die "--cobot1-root 값이 없습니다."; cobot1_root="$2"; shift ;;
        --cobot1-root=*) cobot1_root="${1#*=}" ;;
        --image) [[ $# -ge 2 ]] || die "--image 값이 없습니다."; image="$2"; shift ;;
        --image=*) image="${1#*=}" ;;
        --name) [[ $# -ge 2 ]] || die "--name 값이 없습니다."; container_name="$2"; shift ;;
        --name=*) container_name="${1#*=}" ;;
        -h|--help) usage; exit 0 ;;
        --) shift; launch_extra=("$@"); break ;;
        *) die "알 수 없는 옵션: $1 (--help 참고)" ;;
    esac
    shift
done

# ---------------------------------------------------------------- 입력 검증
valid_ipv4() {
    local ip="$1" octet
    [[ "$ip" =~ ^[0-9]{1,3}(\.[0-9]{1,3}){3}$ ]] || return 1
    IFS=. read -ra octets <<< "$ip"
    for octet in "${octets[@]}"; do (( 10#$octet <= 255 )) || return 1; done
}
if [[ -n "$robot_host" ]]; then
    valid_ipv4 "$robot_host" || die "--robot-host 는 IPv4 주소여야 합니다: $robot_host"
elif [[ "$mode" == "run" ]]; then
    die "실물 로봇 IP 를 --robot-host 로 명시하세요(예: --robot-host 192.168.1.100). 기본값은 두지 않습니다."
fi
[[ "$robot_port" =~ ^[0-9]+$ ]] && (( robot_port >= 1 && robot_port <= 65535 )) || die "--robot-port 가 올바르지 않습니다: $robot_port"
[[ "$domain_id" =~ ^[0-9]+$ ]] && (( domain_id <= 232 )) || die "ROS_DOMAIN_ID 는 0~232 정수여야 합니다: $domain_id"
[[ "$rmw" =~ ^rmw_[a-z0-9_]+$ ]] || die "--rmw 형식이 올바르지 않습니다: $rmw"
[[ -z "$discovery_server" || "$discovery_server" =~ ^[A-Za-z0-9._:\;-]+$ ]] || die "--discovery-server 형식이 올바르지 않습니다: $discovery_server"
[[ "$container_name" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]*$ ]] || die "--name 형식이 올바르지 않습니다: $container_name"
[[ "$image" =~ ^[A-Za-z0-9][A-Za-z0-9_./:@-]*$ ]] || die "--image 형식이 올바르지 않습니다: $image"

# ---------------------------------------------------------------- 호스트 사전 검사
failures=0
note() { printf '%s\n' "$*"; }
ok() { printf '  [OK] %s\n' "$*"; }
warn() { printf '  [주의] %s\n' "$*"; }
bad() { printf '  [실패] %s\n' "$*"; failures=$((failures + 1)); }

in_container=0; [[ "${LOCKERBOT_CONTAINER:-}" == "1" ]] && in_container=1
if (( ! in_container )); then
command -v docker >/dev/null 2>&1 || die "docker 명령을 찾을 수 없습니다."
docker info >/dev/null 2>&1 || die "docker 데몬에 접근할 수 없습니다(권한 또는 서비스 상태 확인)."
docker image inspect "$image" >/dev/null 2>&1 || die "로컬에 이미지가 없습니다: $image  → bash scripts/lockerbot.sh setup (또는 docker pull $image)"
[[ -f "$compat_file" ]] || die "호환 모듈이 없습니다: $compat_file"

cobot1_root="$(cd "$cobot1_root" 2>/dev/null && pwd)" || die "ws_dsr 루트를 찾을 수 없습니다: $cobot1_root"
ws_dsr="$cobot1_root/ws_dsr"
overlay_setup="$ws_dsr/install/local_setup.bash"
[[ -f "$overlay_setup" ]] || die "ws_dsr 빌드(overlay)가 없습니다: $overlay_setup  → bash scripts/lockerbot.sh setup"

# overlay 는 symlink-install 이라 다른 경로를 가리킬 수 있다(보통은 이 저장소 안).
# 그 ws_dsr 루트를 같은 경로로 읽기 전용 마운트해야 컨테이너에서 심볼릭 링크가 풀린다.
mount_roots=("$ws_dsr")
while IFS= read -r linked_root; do
    [[ -n "$linked_root" && "$linked_root" != "$ws_dsr" && -d "$linked_root" ]] && mount_roots+=("$linked_root")
done < <(find "$ws_dsr/install" -type l -lname '/*' -printf '%l\n' 2>/dev/null \
            | sed -nE 's#^(/.*/ws_dsr)/(src|build|install)/.*#\1#p' | sort -u)

# 이미지에 없는 공유 라이브러리: dsr_hardware2 가 Poco 와 libpcre 에 의존한다. 호스트(같은 Ubuntu 24.04) 것을 빌려 쓴다.
hostlib_args=()
hostlib_missing=()
for soname in libPocoFoundation.so.80 libPocoNet.so.80 libpcre.so.3; do
    path="$(ldconfig -p 2>/dev/null | awk -v n="$soname" '$1 == n && $NF ~ /^\// {print $NF; exit}')"
    if [[ -n "$path" && -e "$path" ]]; then
        hostlib_args+=(-v "$(readlink -f "$path"):/opt/lockerbot_hostlibs/$soname:ro")
    else
        hostlib_missing+=("$soname")
    fi
done
(( ${#hostlib_missing[@]} == 0 )) || die "호스트에서 필요한 라이브러리를 찾지 못했습니다: ${hostlib_missing[*]} (sudo apt install libpoco-dev libpcre3)"
fi   # (( ! in_container ))

# 컨테이너 안 실행 스크립트(실행/점검 공통). 인자: MODE SETUP ROBOT_HOST ROBOT_PORT [launch 추가 인자...]
read -r -d '' container_script <<'CONTAINER' || true
set +e
mode="$1"; overlay_setup="$2"; robot_host="$3"; robot_port="$4"; shift 4
set +u
mkdir -p "$HOME"
source "$overlay_setup" || { echo "overlay 로드 실패: $overlay_setup" >&2; exit 1; }

# 이미지에 rviz2 가 없으면 launch 전체가 PackageNotFoundError 로 중단된다. 실물 구동에는 불필요하므로
# 컨테이너 임시 영역(/tmp)에 아무 일도 하지 않는 대체 패키지를 만들어 AMENT 경로 맨 뒤에 둔다.
if [ ! -d /opt/ros/jazzy/share/rviz2 ]; then
    stub=/tmp/lockerbot_stub
    mkdir -p "$stub/share/ament_index/resource_index/packages" "$stub/lib/rviz2"
    : > "$stub/share/ament_index/resource_index/packages/rviz2"
    printf '#!/bin/sh\necho "[lockerbot] 이 이미지에는 rviz2 가 없어 건너뜁니다."\nexit 0\n' > "$stub/lib/rviz2/rviz2"
    chmod +x "$stub/lib/rviz2/rviz2"
    export AMENT_PREFIX_PATH="$AMENT_PREFIX_PATH:$stub"
    rviz_note="rviz2 없음 → 임시 대체 실행 파일 사용"
else
    rviz_note="rviz2 사용 가능"
fi

# 호환 계층(sitecustomize 로 자동 적용)과 호스트에서 빌린 공유 라이브러리
export PYTHONPATH="/opt/lockerbot_compat:$PYTHONPATH"
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}/opt/lockerbot_hostlibs"
export PYTHONDONTWRITEBYTECODE=1

if [ "$mode" = "run" ]; then
    echo "[lockerbot] domain=$ROS_DOMAIN_ID rmw=$RMW_IMPLEMENTATION robot=$robot_host:$robot_port ($rviz_note)"
    exec ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real "host:=$robot_host" "port:=$robot_port" "$@"
fi

# ------------------------------------------------------------ --check (접속·이동 없음)
fail=0
ok() { echo "  [OK] $*"; }
bad() { echo "  [실패] $*"; fail=$((fail + 1)); }
warn() { echo "  [주의] $*"; }

echo "컨테이너 환경"
echo "  OS: $(. /etc/os-release; echo "$PRETTY_NAME"), $(python3 --version), ROS_DISTRO=$ROS_DISTRO, uid=$(id -u)"
echo "  DDS: ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-(기본)} ROS_DISCOVERY_SERVER=${ROS_DISCOVERY_SERVER:-(없음)}"
available_rmw="$(ls /opt/ros/jazzy/share | grep -E '^rmw_(fastrtps|cyclonedds|connextdds|zenoh)_cpp$' | tr '\n' ' ')"
echo "  이미지의 RMW 후보: ${available_rmw:-없음}"
case " $available_rmw " in *" $RMW_IMPLEMENTATION "*) ok "선택한 RMW 사용 가능: $RMW_IMPLEMENTATION" ;; *) bad "선택한 RMW 가 이미지에 없습니다: $RMW_IMPLEMENTATION" ;; esac
echo "  $rviz_note"

echo "overlay 패키지(설치된 coop1)"
for pkg in m0609_rg2_bringup dsr_controller2 dsr_hardware2 dsr_msgs2 dsr_description2 dsr_common2 dsr_bringup2 onrobot_rg_control onrobot_rg_msgs controller_manager joint_state_publisher robot_state_publisher tf2_ros xacro; do
    prefix="$(python3 -c "from ament_index_python.packages import get_package_prefix as g; print(g('$pkg'))" 2>/dev/null)"
    if [ -n "$prefix" ]; then ok "$pkg → $prefix"; else bad "$pkg 를 찾을 수 없습니다"; fi
done
for exe in m0609_rg2_bringup/gripper_joint_state_publisher.py onrobot_rg_control/OnRobotRGControllerServer; do
    pkg="${exe%%/*}"
    prefix="$(python3 -c "from ament_index_python.packages import get_package_prefix as g; print(g('$pkg'))" 2>/dev/null)"
    if [ -x "$prefix/lib/$exe" ]; then ok "실행 파일 $exe"; else bad "실행 파일 없음: $prefix/lib/$exe"; fi
done
missing_paths=0
IFS=: read -ra entries <<< "$PYTHONPATH"
for entry in "${entries[@]}"; do [ -n "$entry" ] && [ ! -d "$entry" ] && { echo "    PYTHONPATH 경로 없음: $entry"; missing_paths=$((missing_paths + 1)); }; done
if [ "$missing_paths" -eq 0 ]; then ok "PYTHONPATH 모든 경로 존재(symlink 대상 마운트 확인)"; else bad "PYTHONPATH 에 존재하지 않는 경로 $missing_paths 개"; fi

echo "공유 라이브러리(ldd -r)"
for lib in dsr_hardware2/lib/libdsr_hardware2.so dsr_controller2/lib/libdsr_controller2.so; do
    path="$(python3 -c "from ament_index_python.packages import get_package_prefix as g; print(g('${lib%%/*}'))")/${lib#*/}"
    problems="$(ldd -r "$path" 2>&1 | grep -E 'not found|undefined symbol' | head -5)"
    if [ -z "$problems" ]; then ok "$lib 의존성 모두 해결"; else bad "$lib"; echo "$problems" | sed 's/^/      /'; fi
done

echo "ROS 인터페이스(드라이버가 노출하는 실제 서비스 형식)"
for itf in onrobot_rg_msgs/srv/SetCommand onrobot_rg_msgs/srv/GripperPose onrobot_rg_msgs/msg/OnRobotRGOutput; do
    if ros2 interface show "$itf" >/dev/null 2>&1; then ok "$itf"; else bad "$itf 를 불러올 수 없음"; fi
done
echo "  SetCommand:"; ros2 interface show onrobot_rg_msgs/srv/SetCommand 2>/dev/null | sed 's/^/      /'
served="$(grep -ho "create_service([A-Za-z]*, '[^']*'" "$(python3 -c "import onrobot_rg_control.OnRobotRGControllerServer as m;print(m.__file__)" 2>/dev/null)" 2>/dev/null | tr '\n' ' ')"
echo "  드라이버 소스의 서비스 선언: ${served:-확인 불가}"

echo "launch 인자(실행 없이 표시만)"
if ros2 launch m0609_rg2_bringup bringup.launch.py --show-args 2>&1 | grep -q "'host'"; then ok "bringup.launch.py 인자 mode/host/port 확인"; else bad "bringup.launch.py 인자를 읽지 못했습니다"; fi

echo "pymodbus 호환 계층 (127.0.0.1 가짜 서버만 사용, 장비 접속 없음)"
python3 /opt/lockerbot_compat/lab_modbus_compat.py --self-test --require-overlay || fail=$((fail + 1))
echo "  sitecustomize 경로(노드 프로세스에서 자동 적용): $(python3 -c 'import sitecustomize;print(sitecustomize.__file__)' 2>&1 | tail -1)"
python3 - <<'PY' || fail=$((fail + 1))
import sys
import sitecustomize  # noqa: F401  (컨테이너 마운트본이 선택되는지)
import pymodbus.client.mixin as m
import inspect
active = getattr(m.ModbusClientMixin.write_registers, "_lockerbot_slave_compat", False)
print("  [OK] 일반 python3 프로세스에서도 slave= 별칭 활성" if active else "  [실패] sitecustomize 로 적용되지 않음")
sys.exit(0 if active else 1)
PY

echo "DDS 검색(읽기 전용, 도메인 $ROS_DOMAIN_ID)"
topics="$(timeout 12 ros2 topic list --no-daemon 2>/dev/null | wc -l)"
echo "  보이는 토픽 수: $topics (0이면 같은 도메인에 다른 노드가 없거나 RMW/네트워크가 달라 보이지 않는 것)"

echo
if [ "$fail" -eq 0 ]; then echo "컨테이너 점검 통과"; else echo "컨테이너 점검 실패 항목: $fail"; fi
exit "$fail"
CONTAINER

# ---------------------------------------------------------------- lockerbot-lab 컨테이너 안: 프로세스로 실행
if (( in_container )); then
    [[ -f "$compat_file" ]] || die "호환 모듈이 없습니다: $compat_file"
    overlay_setup="${LOCKERBOT_DSR_WS:-/opt/lockerbot/ws_dsr}/install/local_setup.bash"
    [[ -f "$overlay_setup" ]] || die "이미지에 드라이버 빌드가 없습니다: $overlay_setup (이미지를 다시 빌드하세요)"
    cp "$compat_file" /opt/lockerbot_compat/sitecustomize.py
    cp "$compat_file" /opt/lockerbot_compat/lab_modbus_compat.py
    export ROS_DOMAIN_ID="$domain_id" RMW_IMPLEMENTATION="$rmw" PYTHONUNBUFFERED=1
    export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"
    unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_SUPER_CLIENT ROS_DISCOVERY_SERVER
    [[ -n "$discovery_server" ]] && export ROS_DISCOVERY_SERVER="$discovery_server"
    container_mode="run"; [[ "$mode" == "run" ]] || container_mode="check"
    if [[ "$mode" == "print" ]]; then
        echo "bash -c <container_script> lockerbot-lab $container_mode $overlay_setup ${robot_host:-0.0.0.0} $robot_port ${launch_extra[*]}"
        exit 0
    fi
    if [[ "$mode" == "run" ]]; then
        export ROS_LOG_DIR="$project_root/log/lab_driver"; mkdir -p "$ROS_LOG_DIR"
    else
        export ROS_LOG_DIR=/tmp/lockerbot_ros_log
        note "== Lockerbot 실험실 드라이버 점검 (컨테이너 안, 장비 접속·이동 없음) =="
    fi
    exec bash -c "$container_script" lockerbot-lab "$container_mode" "$overlay_setup" "${robot_host:-0.0.0.0}" \
        "$robot_port" "${launch_extra[@]}"
fi

# ---------------------------------------------------------------- docker 인자
tty_args=(-i)
[[ -t 0 && -t 1 ]] && tty_args=(-it)

docker_args=(
    run --rm --init --pull never "${tty_args[@]}"
    --network host --ipc host
    --user "$(id -u):$(id -g)"
    --name "$container_name"
    -e HOME=/tmp/lockerbot_home
    -e ROS_DOMAIN_ID="$domain_id"
    -e RMW_IMPLEMENTATION="$rmw"
    -e ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"
    -e PYTHONUNBUFFERED=1
    -v "$compat_file:/opt/lockerbot_compat/sitecustomize.py:ro"
    -v "$compat_file:/opt/lockerbot_compat/lab_modbus_compat.py:ro"
)
[[ -n "$discovery_server" ]] && docker_args+=(-e ROS_DISCOVERY_SERVER="$discovery_server")
for root in "${mount_roots[@]}"; do docker_args+=(-v "$root:$root:ro"); done
docker_args+=("${hostlib_args[@]}")

if [[ "$mode" == "run" ]]; then
    log_dir="$project_root/log/lab_driver"
    mkdir -p "$log_dir"
    docker_args+=(-v "$log_dir:/lab_log" -e ROS_LOG_DIR=/lab_log)
else
    docker_args+=(-e ROS_LOG_DIR=/tmp/lockerbot_ros_log)
fi

container_mode="run"
[[ "$mode" == "run" ]] || container_mode="check"
docker_args+=(
    "$image" bash -c "$container_script" lockerbot-lab
    "$container_mode" "$overlay_setup" "${robot_host:-0.0.0.0}" "$robot_port" "${launch_extra[@]}"
)

if [[ "$mode" == "print" ]]; then
    printf 'docker'
    for argument in "${docker_args[@]}"; do
        [[ "$argument" == "$container_script" ]] && argument='<컨테이너 스크립트: 이 파일의 container_script>'
        printf ' %q' "$argument"
    done
    printf '\n'
    exit 0
fi

# 같은 이름의 컨테이너가 이미 떠 있으면 중복 실행을 막는다(같은 로봇에 두 번 접속 방지).
if docker ps --format '{{.Names}}' | grep -Fxq "$container_name"; then
    die "컨테이너 $container_name 가 이미 실행 중입니다. 기존 세션을 종료한 뒤 다시 실행하세요."
fi

if [[ "$mode" == "check" ]]; then
    note "== Lockerbot 실험실 드라이버 점검 (장비 접속·이동 없음) =="
    note "호스트"
    ok "docker 데몬 응답, 이미지 존재: $image"
    ok "overlay: $overlay_setup"
    for root in "${mount_roots[@]}"; do ok "읽기 전용 마운트: $root"; done
    ok "호스트 라이브러리 대여: libPocoFoundation.so.80 libPocoNet.so.80 libpcre.so.3"
    ok "호환 모듈: $compat_file"
    note "  호스트 IPv4: $(hostname -I 2>/dev/null | tr ' ' '\n' | grep -E '^[0-9]+\.' | tr '\n' ' ')"
    note "  호스트 ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-(미설정)} → 사용할 도메인: $domain_id"
    if [[ -n "${ROS_DOMAIN_ID:-}" && "$ROS_DOMAIN_ID" != "$domain_id" ]]; then
        warn "호스트(${ROS_DOMAIN_ID})와 다른 도메인입니다. 의도한 것이 아니면 --ros-domain-id 를 조정하세요."
    fi
    note "  호스트 RMW=${RMW_IMPLEMENTATION:-(기본)}, 컨테이너 RMW=$rmw"
    if [[ -n "${RMW_IMPLEMENTATION:-}" && "$RMW_IMPLEMENTATION" != "$rmw" ]]; then
        warn "호스트($RMW_IMPLEMENTATION)와 컨테이너($rmw) RMW 가 다릅니다. 실측: Cyclone 클라이언트→Fast DDS 서비스는 요청만 가고 응답이 오지 않았습니다."
        warn "이 드라이버를 호출하는 호스트 노드/CLI 는 RMW_IMPLEMENTATION=$rmw ROS_DOMAIN_ID=$domain_id 로 실행하고 CYCLONEDDS_URI(lo 전용)는 해제하세요."
    fi
    if [[ -n "${ROS_DISCOVERY_SERVER:-}" && -z "$discovery_server" ]]; then
        warn "호스트에 ROS_DISCOVERY_SERVER=$ROS_DISCOVERY_SERVER 가 설정되어 있지만 컨테이너로 넘기지 않습니다(필요하면 --discovery-server)."
    fi
    if [[ -n "$robot_host" ]]; then
        ok "로봇 IP 명시: $robot_host:$robot_port (점검에서는 접속하지 않음; 그리퍼 192.168.1.1 도 접속하지 않음)"
    else
        warn "--robot-host 미지정: 실제 실행 때는 반드시 필요합니다."
    fi
    note
fi

exec docker "${docker_args[@]}"
