#!/usr/bin/env bash
# 얼굴 인식 테스트용 가상환경 설치 (Ubuntu 24.04)
set -e
cd "$(dirname "$0")"
# build-essential/python3-dev: insightface 버전에 따라 설치 중 컴파일이 필요할 때 대비
# fonts-nanum: 화면에 한글 이름 표시
sudo apt-get install -y python3-venv python3-pip python3-dev build-essential libgl1 fonts-nanum
python3 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
pip install numpy pillow onnxruntime insightface pyrealsense2
# 다른 패키지가 화면 없는 버전(opencv-python-headless)을 깔면 창이 안 뜨므로 일반 버전으로 교체
pip uninstall -y opencv-python-headless opencv-python || true
pip install opencv-python
python -c "import cv2, insightface, onnxruntime as ort; print('OpenCV', cv2.__version__, '| insightface', insightface.__version__, '| 실행장치', ort.get_available_providers())"
echo "설치 완료. 매번 실행 전에: source $(pwd)/.venv/bin/activate"
echo "NVIDIA GPU를 쓰려면: pip uninstall -y onnxruntime && pip install onnxruntime-gpu"
