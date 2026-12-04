# lockerbot-lab Docker 이미지 — 설치 없이 출근 시연 실행

호스트에 **Docker만 있으면** 됩니다. ROS 2, 파이썬 패키지, 음성 모델, 로봇 드라이버 빌드가 모두 이미지에 들어 있습니다.
코드는 이미지에 넣지 않고 저장소를 마운트하므로, `git pull` 하면 바로 최신 코드로 실행됩니다.

## 처음 한 번

```bash
git clone https://github.com/seng3340-oss/lockerbot.git && cd lockerbot

# 1) 이미지 받기 (또는 직접 빌드: 아래 "이미지 빌드")
docker pull soeun0127/lockerbot-lab:jazzy

# 2) 팀이 따로 공유하는 파일 두 개 (git 에 없음)
cp <공유받은 파일>/face_db_insightface.npz training/face_recognition_test/
cp .env.example .env        # OPENAI_API_KEY 를 넣으면 GPT 해석 (없으면 키워드 해석으로 동작)
```

## 실행

```bash
bash docker/lab/run.sh                                         # 컨테이너 셸
#   컨테이너 안에서:
#   bash scripts/lockerbot.sh check                            # 점검 (접속·이동 없음)
#   bash scripts/lockerbot.sh                                  # 출근 시연
#   LOCKERBOT_NLU=rules+formalizer bash scripts/lockerbot.sh   # 목표 조건 해석기로

bash docker/lab/run.sh bash scripts/lockerbot.sh               # 바로 시연
```

### 테스트 반복: 기준 DB 불러오기

DB(`lab.sqlite3`)와 서랍 관측 결과는 호스트 `~/.local/state/lockerbot/`에 저장됩니다. 호스트 실행과 같은 DB라서 컨테이너를 꺼도 남습니다.
실패한 테스트가 남긴 기록(위치 미확정, 미완료 표시)을 하나씩 고치지 않도록 "테스트 시작 상태"를 저장해 두고 매번 불러옵니다.

```bash
bash docker/lab/run.sh --save-db                                # 지금 DB 를 기준 DB(lab.sqlite3.baseline)로 저장
bash docker/lab/run.sh --restore-db bash scripts/lockerbot.sh   # 기준 DB 로 되돌린 뒤 시연
```

`--restore-db`는 DB 기록만 되돌립니다. **실물(서랍 속 물품, 출입증)도 기준 상태와 같은 자리에 먼저 놓아 주세요.**
되돌리기 전 DB는 `lab.sqlite3.bak-<시각>`으로 남습니다.

`run.sh`가 연결하는 것:

| 대상 | 방법 |
| --- | --- |
| 저장소 | `-v <저장소>:/workspace/lockerbot` (로그·교시 파일도 여기에 저장) |
| DB·서랍 관측 결과 | `-v ~/.local/state/lockerbot:…/.local/state/lockerbot` (호스트와 같은 DB, 컨테이너를 꺼도 남음) |
| 얼굴 인식 모델 | 호스트 `~/.insightface` (buffalo_l 약 280 MB, 처음 한 번만 받고 다시 받지 않음) |
| 로봇 음성 캐시 | 호스트 `~/.cache/lockerbot` (같은 문장은 음성을 다시 만들지 않음) |
| 로봇(192.168.1.100)·그리퍼(192.168.1.1)·ROS | `--network host --ipc host` |
| D435i 카메라 | `--privileged -v /dev:/dev` |
| 마이크·스피커 | 호스트 PulseAudio/PipeWire 소켓 (`/run/user/<uid>/pulse`) |
| 미리보기 창 | X11 (`DISPLAY`, `/tmp/.X11-unix`, `xhost +SI:localuser:<사용자>`) |
| 파일 소유자 | 호스트 사용자 uid 로 실행 (root 소유 파일이 생기지 않음) |

컨테이너 안에서는 `lockerbot.sh`가 로봇 드라이버를 **Docker 대신 같은 컨테이너의 프로세스로** 켭니다
(`LOCKERBOT_CONTAINER=1`). 드라이버 로그는 호스트와 같이 `log/lab_driver/`에 남습니다.

넘겨줄 수 있는 환경 변수: `LOCKERBOT_NLU`, `LOCKERBOT_ROBOT_HOST`, `ROS_DOMAIN_ID`, `LOCKERBOT_TTS`, `OPENAI_MODEL`,
`VOICE_MIC_DEVICE`, `LOCKERBOT_IMAGE`(다른 이미지 태그).

## 이미지에 들어 있는 것

| 항목 | 내용 |
| --- | --- |
| 바탕 | `soeun0127/ros2-robot-dev:jazzy-rs` (Ubuntu 24.04, ROS 2 Jazzy, ros2_control, RealSense, pymodbus 3.16.2) |
| 시스템 패키지 | python3-venv, libportaudio2·ALSA→Pulse 연결(마이크), ffmpeg(음성 재생), usbutils, libpoco·libpcre3(두산 드라이버), OpenCV 창용 X11 라이브러리, 한글 글꼴 |
| 파이썬 | `/opt/lockerbot/venv`: `scripts/requirements-lab.txt` 전체 + openWakeWord(LiteRT) + owlrl·py-trees·pytest |
| 모델 | 한국어 음성 인식(sherpa-onnx), 호출어 특징 모델 |
| 로봇 드라이버 | `/opt/lockerbot/ws_dsr/install` (`m0609_rg2_bringup`, `onrobot_rg_control` 까지) |

들어 있지 **않은** 것: 코드, `.env`(API 키), 얼굴 DB, 교시·캘리브레이션 결과, 로그. 빌드 컨텍스트는
`Dockerfile.dockerignore`의 허용 목록(요구 패키지 목록, 진입 스크립트, `ws_dsr/src`)뿐이라 비밀 파일이 들어갈 수 없습니다.

## 이미지 빌드 (저장소 루트에서)

```bash
docker build -f docker/lab/Dockerfile -t soeun0127/lockerbot-lab:jazzy .
```

다시 빌드해야 하는 경우: `scripts/requirements-lab.txt`가 바뀌었을 때, **로봇 드라이버(`ws_dsr/src`, 예:
`onrobot_rg_control`)를 고쳤을 때**. 그 밖의 코드(scripts, ws_cobot2)는 마운트라서 빌드가 필요 없습니다.

## 문제 해결

| 증상 | 확인 |
| --- | --- |
| `컨테이너 lockerbot_lab 가 이미 실행 중` | 다른 터미널의 컨테이너. `docker exec -it lockerbot_lab bash` 로 들어가기 |
| 소리가 안 남 / 마이크 무응답 | 호스트에 `/run/user/$(id -u)/pulse/native` 가 있는지. 컨테이너에서 `pactl info` |
| 미리보기 창이 안 뜸 | 호스트에서 `xhost +SI:localuser:$USER`, `echo $DISPLAY`. 창 없이: `bash scripts/lockerbot.sh --no-preview` |
| D435i 없음 | `lsusb \| grep -i realsense` (호스트·컨테이너 둘 다). 카메라를 다른 프로그램/컨테이너가 쓰고 있지 않은지 |
| `서비스에 연결하지 못했어. /onrobot/sendCommand` | `log/lab_driver/` 의 최신 로그에서 `Traceback` 확인 (그리퍼 드라이버가 시작 중에 죽은 경우) |
