# Lockerbot 출근 시연을 설치 없이 실행하는 이미지 (실물 M0609 + RG2 + D435i + 마이크·스피커).
#
#   빌드:  docker build -f docker/lab/Dockerfile -t soeun0127/lockerbot-lab:jazzy .     (저장소 루트에서)
#   실행:  bash docker/lab/run.sh            → 컨테이너 안에서  bash scripts/lockerbot.sh
#
# 들어 있는 것: ROS 2 Jazzy + 로봇 드라이버 빌드(ws_dsr), 시스템 라이브러리(오디오·카메라·화면·한글 글꼴),
#   파이썬 환경(/opt/lockerbot/venv: scripts/requirements-lab.txt + 호출어 + world/BT), 한국어 음성 인식 모델.
# 들어 있지 않은 것(실행할 때 저장소를 마운트해서 씀): 코드, .env(API 키), 얼굴 DB, 교시 파일, 로그.
# 드라이버(onrobot_rg_control, dsr 패키지)를 고치면 이미지를 다시 빌드해야 한다.
ARG BASE_IMAGE=soeun0127/ros2-robot-dev:jazzy-rs
FROM ${BASE_IMAGE}
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

# ---------------------------------------------------------------- 시스템 패키지
#  python3-venv: 파이썬 환경 | libportaudio2, libasound2-plugins, libpulse0, pulseaudio-utils, alsa-utils: 마이크·스피커
#  ffmpeg: 음성 재생(ffplay) | usbutils: D435i 확인(lsusb) | libpoco-dev, libpcre3: 두산 하드웨어 드라이버
#  libgl1 … libxcb-*: OpenCV 미리보기 창(X11) | fonts-noto-cjk: 화면의 한글
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-venv libportaudio2 libasound2-plugins libpulse0 pulseaudio-utils alsa-utils ffmpeg usbutils \
        libpoco-dev libpcre3 \
        libgl1 libglib2.0-0 libsm6 libxext6 libxrender1 libxkbcommon-x11-0 libxcb-icccm4 libxcb-image0 \
        libxcb-keysyms1 libxcb-randr0 libxcb-render-util0 libxcb-xinerama0 libxcb-xfixes0 libxcb-shape0 \
        libxcb-cursor0 fonts-noto-cjk curl bzip2 procps \
    && rm -rf /var/lib/apt/lists/*
# ALSA 기본 장치를 호스트 PulseAudio/PipeWire 로 보낸다(run.sh 가 소켓을 마운트).
RUN printf 'pcm.!default { type pulse }\nctl.!default { type pulse }\n' > /etc/asound.conf

# ---------------------------------------------------------------- 파이썬 환경 (호스트 .venv 와 같은 버전)
COPY scripts/requirements-lab.txt /opt/lockerbot/requirements-lab.txt
RUN python3 -m venv /opt/lockerbot/venv \
    && /opt/lockerbot/venv/bin/pip install --no-cache-dir --upgrade pip wheel \
    && /opt/lockerbot/venv/bin/pip install --no-cache-dir -r /opt/lockerbot/requirements-lab.txt \
    && /opt/lockerbot/venv/bin/pip install --no-cache-dir --no-deps openwakeword==0.6.0 \
    && /opt/lockerbot/venv/bin/pip install --no-cache-dir --no-deps mediapipe==1.3.0 \
    && /opt/lockerbot/venv/bin/pip install --no-cache-dir owlrl==7.1.4 py-trees==2.6.0 pytest
# openWakeWord 0.6 은 Linux Python 3.12 용 tflite-runtime 이 없어 LiteRT 로 대신한다(scripts/setup_lab.sh 와 같음).
# 특징 추출 모델(embedding, melspectrogram)도 미리 받아 둔다.
RUN /opt/lockerbot/venv/bin/python - <<'PY'
from pathlib import Path
import sysconfig
from urllib.request import urlopen

shim = Path(sysconfig.get_path("purelib")) / "tflite_runtime"
shim.mkdir(exist_ok=True)
(shim / "__init__.py").touch()
(shim / "interpreter.py").write_text("from ai_edge_litert.interpreter import Interpreter\n")
from openwakeword import FEATURE_MODELS
for feature in ("embedding", "melspectrogram"):
    model = FEATURE_MODELS[feature]
    path = Path(model["model_path"])
    path.parent.mkdir(parents=True, exist_ok=True)
    if not path.is_file():
        with urlopen(model["download_url"], timeout=120) as response:
            path.write_bytes(response.read())
PY

# ---------------------------------------------------------------- 한국어 음성 인식 모델 (git 에 없음, 약 135MB)
ARG ASR_NAME=sherpa-onnx-streaming-zipformer-korean-2024-06-16
RUN mkdir -p /opt/lockerbot/models && cd /tmp \
    && curl -fL --retry 3 -o asr.tar.bz2 \
         "https://github.com/k2-fsa/sherpa-onnx/releases/download/asr-models/${ASR_NAME}.tar.bz2" \
    && tar -xjf asr.tar.bz2 -C /opt/lockerbot/models \
         "${ASR_NAME}/encoder-epoch-99-avg-1.int8.onnx" "${ASR_NAME}/decoder-epoch-99-avg-1.onnx" \
         "${ASR_NAME}/joiner-epoch-99-avg-1.int8.onnx" "${ASR_NAME}/tokens.txt" \
    && rm asr.tar.bz2
ENV LOCKERBOT_ASR_MODEL=/opt/lockerbot/models/${ASR_NAME}

# ---------------------------------------------------------------- 로봇 드라이버 빌드 (ws_dsr, symlink 없이 이미지 안에 설치)
COPY ws_dsr/src /opt/lockerbot/ws_dsr/src
RUN source /opt/ros/jazzy/setup.bash && cd /opt/lockerbot/ws_dsr \
    && colcon build --parallel-workers "$(( $(nproc) > 4 ? 4 : $(nproc) ))" \
         --packages-up-to m0609_rg2_bringup onrobot_rg_control --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && rm -rf build log \
    && test -f install/m0609_rg2_bringup/share/m0609_rg2_bringup/package.xml

# ---------------------------------------------------------------- 실행 환경
# 컨테이너는 호스트 사용자 uid 로 실행된다(run.sh). pymodbus 호환 계층은 드라이버 실행 때 이 폴더에 복사된다.
RUN mkdir -p /opt/lockerbot_compat && chmod 1777 /opt/lockerbot_compat
ENV LOCKERBOT_CONTAINER=1 \
    LOCKERBOT_LAB_PYTHON=/opt/lockerbot/venv/bin/python \
    LOCKERBOT_DSR_WS=/opt/lockerbot/ws_dsr \
    LOCKERBOT_VOICE_PYTHON=/opt/lockerbot/venv/bin/python \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    PYTHONNOUSERSITE=1 \
    PYTHONDONTWRITEBYTECODE=1 \
    QT_X11_NO_MITSHM=1 \
    SDL_AUDIODRIVER=pulse
COPY docker/lab/entrypoint.sh /opt/lockerbot/entrypoint.sh
WORKDIR /workspace/lockerbot
ENTRYPOINT ["/bin/bash", "/opt/lockerbot/entrypoint.sh"]
CMD ["bash"]
