# 음성 판단 웹 데모 (WakeupWord_STT_LLM_v1)

브라우저에서 텍스트나 마이크로 Laya / GPT‑4o 판단을 비교하는 v1 시험 화면입니다. ROS와 연결되지 않고, colcon 설치 대상도 아닙니다.
음성 코드는 `ws_cobot2/src/lockerbot_voice`에 있는 것을 그대로 import하고, 모델은 `models/voice/`에서 읽습니다. 원래 사용법은 [README_original.md](README_original.md)를 보세요.

```bash
cd ~/lockerbot/tools/web_demo
PYTHONNOUSERSITE=1 ../../.venv/bin/pip install websockets==17.4   # 데모에만 필요
PYTHONNOUSERSITE=1 ../../.venv/bin/python server.py                # http://localhost:8765
PYTHONNOUSERSITE=1 ../../.venv/bin/python -m unittest -v test_text_server
```

GPT 비교를 켜려면 이 폴더의 `.env.example`을 `.env`로 복사하고 키를 넣으세요. `.env`는 Git에서 제외됩니다.
