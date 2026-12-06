#!/usr/bin/env bash
# Lockerbot 시연에 필요한 것을 이 저장소 안에 한 번에 준비한다. (보통 `bash scripts/lockerbot.sh setup` 으로 부른다)
#
#   1) 시스템 도구 확인 — 없으면 설치 명령을 알려 주고 멈춘다(sudo 는 자동으로 쓰지 않는다)
#   2) 파이썬 환경  .venv  + scripts/requirements-lab.txt  (카메라·YOLO·얼굴·음성)
#   3) 한국어 음성 인식 모델 → models/   (용량이 커서 git 에 없음, 처음에 내려받음)
#   4) 로봇 메시지 빌드  ws_dsr/install  (colcon, 처음 한 번 수 분)
#   5) 로봇 드라이버 Docker 이미지 pull
#   6) .env 만들기 (OPENAI_API_KEY 는 선택: 없으면 키워드 해석 + edge-tts 음성으로 동작)
#
# lockerbot-lab Docker 이미지(docker/lab) 안에서는(LOCKERBOT_CONTAINER=1) 1·2·3·4·5 가 이미지에 들어 있으므로
# 이미지의 경로(LOCKERBOT_LAB_PYTHON, LOCKERBOT_ASR_MODEL, LOCKERBOT_DSR_WS)를 확인만 하고, .env·얼굴 DB 만 본다.
#
# 사용법: bash scripts/setup_lab.sh [--check] [--for observe|run] [--skip-face-db]
#   --check          아무것도 설치하지 않고 상태만 표시(준비 안 됐으면 종료코드 1)
#   --for observe    로봇 없이 얼굴·음성·카드 확인만 할 때(ROS·빌드·Docker 항목 생략)
#   --skip-face-db   얼굴 DB 검사를 생략(--test-unknown-face 시험용)
set -eo pipefail

project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
venv="$project_root/.venv"
image="${LOCKERBOT_LAB_IMAGE:-soeun0127/ros2-robot-dev:jazzy-rs}"
asr_name="sherpa-onnx-streaming-zipformer-korean-2024-06-16"
asr_url="https://github.com/k2-fsa/sherpa-onnx/releases/download/asr-models/$asr_name.tar.bz2"
asr_dir="${LOCKERBOT_ASR_MODEL:-$project_root/models/$asr_name}"
asr_files=(encoder-epoch-99-avg-1.int8.onnx decoder-epoch-99-avg-1.onnx joiner-epoch-99-avg-1.int8.onnx tokens.txt)
overlay="${LOCKERBOT_DSR_WS:-$project_root/ws_dsr}/install/m0609_rg2_bringup/share/m0609_rg2_bringup/package.xml"
in_container=0; [[ "${LOCKERBOT_CONTAINER:-}" == "1" ]] && in_container=1
requirements="$project_root/scripts/requirements-lab.txt"
check_only=0 target="run" skip_face_db=0
while (( $# )); do
    case "$1" in
        --check) check_only=1 ;;
        --for) target="${2:-run}"; shift ;;
        --skip-face-db) skip_face_db=1 ;;
        *) echo "알 수 없는 옵션: $1" >&2; exit 2 ;;
    esac
    shift
done
[[ "$target" == "run" || "$target" == "observe" ]] || { echo "--for 는 run 또는 observe" >&2; exit 2; }
robot=1; [[ "$target" == "observe" ]] && robot=0
docker_needed=$(( robot && ! in_container ))   # 컨테이너 안에서는 드라이버를 프로세스로 띄우므로 docker 가 필요 없다

todo=()      # setup 이 해 줄 수 있는 것
manual=()    # 사람이 해야 하는 것
ok() { printf '  [OK] %s\n' "$*"; }
need() { printf '  [필요] %s\n' "$*"; }

# ------------------------------------------------------------------ 1) 시스템
echo "== 1) 시스템 도구 =="
apt_missing=()
command -v python3 >/dev/null && python3 -c 'import sys;sys.exit(0 if sys.version_info>=(3,10) else 1)' && ok "python3 $(python3 -V 2>&1 | cut -d' ' -f2)" || manual+=("python3 3.10 이상 (Ubuntu 24.04 기본)")
python3 -c 'import venv, ensurepip' 2>/dev/null && ok "python3-venv" || apt_missing+=(python3-venv)
if (( in_container )); then
    ok "lockerbot-lab 컨테이너 안 (드라이버는 이 컨테이너의 프로세스로 실행)"
fi
if (( docker_needed )); then
    command -v docker >/dev/null && ok "docker" || manual+=("docker 설치: https://docs.docker.com/engine/install/ubuntu/")
    if command -v docker >/dev/null; then
        docker info >/dev/null 2>&1 && ok "docker 데몬 접근" || manual+=("docker 권한: sudo usermod -aG docker \$USER 후 다시 로그인(또는 sudo systemctl start docker)")
    fi
    [[ -f /opt/ros/jazzy/setup.bash ]] && ok "ROS 2 Jazzy" || manual+=("ROS 2 Jazzy 설치: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html (ros-jazzy-desktop)")
    command -v colcon >/dev/null && ok "colcon" || apt_missing+=(python3-colcon-common-extensions)
    dpkg -s libpoco-dev >/dev/null 2>&1 && ok "libpoco-dev" || apt_missing+=(libpoco-dev)
    dpkg -s libpcre3 >/dev/null 2>&1 && ok "libpcre3" || apt_missing+=(libpcre3)
fi
dpkg -s libportaudio2 >/dev/null 2>&1 && ok "libportaudio2(마이크)" || apt_missing+=(libportaudio2)
command -v ffplay >/dev/null && ok "ffplay(음성 재생)" || apt_missing+=(ffmpeg)
command -v lsusb >/dev/null && ok "lsusb" || apt_missing+=(usbutils)
command -v curl >/dev/null && ok "curl" || apt_missing+=(curl)
command -v bzip2 >/dev/null && ok "bzip2" || apt_missing+=(bzip2)
if (( ${#apt_missing[@]} )); then
    need "sudo apt install ${apt_missing[*]}"
    manual+=("sudo apt install ${apt_missing[*]}")
fi

# ------------------------------------------------------------------ 2) 파이썬
echo "== 2) 파이썬 환경(.venv) =="
req_stamp="$venv/.requirements.sha256"
req_sum="$(cat "$requirements" "${BASH_SOURCE[0]}" | sha256sum | cut -d' ' -f1)"
if (( in_container )); then
    if [[ -x "${LOCKERBOT_LAB_PYTHON:-}" ]] && "$LOCKERBOT_LAB_PYTHON" -c 'import sherpa_onnx, openwakeword, ultralytics, insightface, openai, open3d, plotly, mediapipe' 2>/dev/null; then
        ok "이미지의 파이썬 환경 $LOCKERBOT_LAB_PYTHON"
    else
        manual+=("이미지의 파이썬 환경이 불완전합니다($LOCKERBOT_LAB_PYTHON). 이미지를 다시 받거나 빌드하세요: docker/lab/README.md")
    fi
elif [[ -x "$venv/bin/python" && -f "$req_stamp" && "$(cat "$req_stamp")" == "$req_sum" ]] && "$venv/bin/python" -c 'import open3d, plotly, mediapipe' 2>/dev/null; then
    ok ".venv 준비됨"
else
    need ".venv 만들기·패키지 설치 (처음 수 분, 약 2GB)"; todo+=(venv)
fi

# ------------------------------------------------------------------ 3) 음성 모델
echo "== 3) 한국어 음성 인식 모델 =="
asr_ready=1
for f in "${asr_files[@]}"; do [[ -s "$asr_dir/$f" ]] || asr_ready=0; done
(( asr_ready )) && ok "$asr_dir" || { need "models/$asr_name 내려받기 (약 420MB)"; todo+=(asr); }
[[ -f "$project_root/scripts/voice/hello_rokey_8332_32.tflite" ]] && ok "호출어 모델(저장소 포함)" || manual+=("scripts/voice/hello_rokey_8332_32.tflite 가 없습니다(저장소 파일이 빠졌습니다)")

# ------------------------------------------------------------------ 4) 로봇 메시지 빌드
if (( robot )); then
    echo "== 4) 로봇 메시지·브링업 빌드(ws_dsr/install) =="
    [[ -f "$overlay" ]] && ok "ws_dsr/install" || { need "ws_dsr colcon 빌드 (처음 한 번, 수 분~20분)"; todo+=(overlay); }
fi

# ------------------------------------------------------------------ 5) Docker 이미지
if (( docker_needed )); then
    echo "== 5) 로봇 드라이버 이미지 =="
    if command -v docker >/dev/null && docker image inspect "$image" >/dev/null 2>&1; then ok "$image"
    else need "docker pull $image (약 1.2GB 내려받기, 압축 해제 시 4.7GB)"; todo+=(image); fi
fi

# ------------------------------------------------------------------ 6) .env, 얼굴 DB
echo "== 6) 설정 파일 =="
[[ -f "$project_root/.env" ]] && ok ".env" || { need ".env 만들기(.env.example 복사)"; todo+=(env); }
face_dir="$project_root/training/face_recognition_test"
if (( skip_face_db )); then ok "얼굴 DB 검사 생략(--skip-face-db)"
elif compgen -G "$face_dir/face_db_*.npz" >/dev/null || compgen -G "$face_dir/models/face_db_*.npz" >/dev/null; then ok "얼굴 DB"
else
    need "얼굴 DB: face_db_insightface.npz 를 $face_dir/ 에 복사하세요. 개인 얼굴 특징이라 공개 저장소에 올리지 않고 팀이 따로 공유합니다."
    manual+=("얼굴 DB(face_db_insightface.npz) 복사 → $face_dir/   (시험만 할 때는 실행에 --test-unknown-face)")
fi

echo
if (( check_only )); then
    if (( ${#todo[@]} == 0 && ${#manual[@]} == 0 )); then echo "준비 완료."; exit 0; fi
    (( ${#todo[@]} )) && echo "setup 이 해 줄 수 있는 것: ${todo[*]}   → bash scripts/lockerbot.sh setup"
    (( ${#manual[@]} )) && { echo "직접 해야 하는 것:"; printf '  - %s\n' "${manual[@]}"; }
    exit 1
fi

if (( ${#apt_missing[@]} )); then
    echo "먼저 시스템 패키지를 설치한 뒤 다시 실행하세요:"
    echo "  sudo apt install ${apt_missing[*]}"
    exit 1
fi
if (( docker_needed )); then
    command -v docker >/dev/null || { echo "docker 가 필요합니다."; exit 1; }
    [[ -f /opt/ros/jazzy/setup.bash ]] || { echo "ROS 2 Jazzy 가 필요합니다."; exit 1; }
fi

# ------------------------------------------------------------------ 실행
for step in "${todo[@]}"; do
    case "$step" in
        venv)
            echo "[setup] 파이썬 환경을 만듭니다(.venv)…"
            python3 -m venv "$venv"
            "$venv/bin/python" -m pip install --upgrade pip wheel >/dev/null
            "$venv/bin/python" -m pip install -r "$requirements"
            # openWakeWord 0.6 requires tflite-runtime, which has no Linux Python 3.12 wheel.
            # Its other runtime dependencies are in requirements-lab.txt.
            "$venv/bin/python" -m pip install --no-deps openwakeword==0.6.0
            # mediapipe pulls opencv-contrib-python -> numpy>=2 if installed with deps; keep numpy==1.26.4 intact.
            "$venv/bin/python" -m pip install --no-deps mediapipe==1.3.0
            VIRTUAL_WAKE_MODEL="$project_root/scripts/voice/hello_rokey_8332_32.tflite" "$venv/bin/python" - <<'PY_WAKE'
import os
from pathlib import Path
import sysconfig
from urllib.request import urlopen

from openwakeword import FEATURE_MODELS

shim = Path(sysconfig.get_path("purelib")) / "tflite_runtime"
shim.mkdir(exist_ok=True)
(shim / "interpreter.py").write_text("from ai_edge_litert.interpreter import Interpreter\n")
for feature in ("embedding", "melspectrogram"):
    model = FEATURE_MODELS[feature]
    path = Path(model["model_path"])
    if not path.is_file():
        path.parent.mkdir(parents=True, exist_ok=True)
        with urlopen(model["download_url"], timeout=60) as response:
            payload = response.read()
        path.write_bytes(payload)

from openwakeword.model import Model

Model(wakeword_models=[os.environ["VIRTUAL_WAKE_MODEL"]], inference_framework="tflite")
PY_WAKE
            echo "$req_sum" > "$req_stamp"
            ;;
        asr)
            echo "[setup] 한국어 음성 인식 모델을 내려받습니다…"
            mkdir -p "$project_root/models"
            tmp="$(mktemp -d)"
            trap 'rm -rf "$tmp"' EXIT
            curl -fL --retry 3 -o "$tmp/asr.tar.bz2" "$asr_url"
            members=()
            for f in "${asr_files[@]}"; do members+=("$asr_name/$f"); done
            tar -xjf "$tmp/asr.tar.bz2" -C "$project_root/models" "${members[@]}"
            for f in "${asr_files[@]}"; do [[ -s "$asr_dir/$f" ]] || { echo "음성 모델 파일이 없습니다: $f" >&2; exit 1; }; done
            rm -rf "$tmp"; trap - EXIT
            ;;
        overlay)
            echo "[setup] ws_dsr 를 빌드합니다(처음 한 번, 시간이 걸립니다)…"
            (
                cd "$project_root/ws_dsr"
                # shellcheck disable=SC1091
                source /opt/ros/jazzy/setup.bash
                colcon build --symlink-install --parallel-workers "$(( $(nproc) > 4 ? 4 : $(nproc) ))" \
                    --packages-up-to m0609_rg2_bringup onrobot_rg_control --cmake-args -DCMAKE_BUILD_TYPE=Release
            )
            [[ -f "$overlay" ]] || { echo "ws_dsr 빌드가 끝났지만 m0609_rg2_bringup 이 없습니다." >&2; exit 1; }
            ;;
        image)
            echo "[setup] 로봇 드라이버 이미지를 받습니다…"
            docker pull "$image"
            ;;
        env)
            cp "$project_root/.env.example" "$project_root/.env"
            echo "[setup] .env 를 만들었습니다. 선택: OPENAI_API_KEY 를 넣으면 GPT 의도 해석을 씁니다(없으면 키워드 해석)."
            ;;
    esac
done

echo
recheck=(--check --for "$target"); (( skip_face_db )) && recheck+=(--skip-face-db)
if bash "${BASH_SOURCE[0]}" "${recheck[@]}"; then
    echo "준비 끝. 실행: bash scripts/lockerbot.sh"
else
    echo "위의 [필요] 항목(직접 해야 하는 것)을 끝낸 뒤 다시 실행해 주세요."
    exit 1
fi
