# 카드 V5 실행 인계서

## 프로그램

UI에서 **카드 받기**로 표시되는 카드 V5입니다. 프로젝트의 실행 진입점은 `return_selection_dev/card_v5_run.sh`이고 컨테이너에서 실행하는 Python 파일은 `track_card_v5.py`입니다.

D435i 컬러·깊이 영상과 카드 YOLO-seg 모델로 카드의 짧은 변 두 곳의 중앙을 계산합니다. 실기 모드에서는 카메라→플랜지→BASE 변환을 적용하고 그리퍼에서 가까운 쪽을 집기점으로 고릅니다. 기존 교시 자세와 경로 검사를 사용해 접근·집기·복귀를 수행합니다. 이전 시험에서 실제 RGB-D 미리보기를 확인했습니다. 실기에서 RG2가 카드를 확실히 물었는지는 별도 확인이 필요합니다.

## 현재 환경

| 항목 | 설정 또는 경로 |
| --- | --- |
| 프로젝트 | `/home/sohojin/lockerbot_safety_dev/lockerbot`, 로컬 브랜치 `feat/safety-exception` |
| 컨테이너 | 기존 `yolo-detection`, 호스트 네트워크, 장치와 X11 소켓이 연결된 구성 |
| 컨테이너 실행 폴더 | `/tmp/lockerbot-card-v5-check` |
| 컨테이너 파일 | `track_card_v5.py`, `best.pt`, `config/handover_poses_v5.json`, `config/handover_hand_eye.json` |
| ROS | Jazzy, `ROS_DOMAIN_ID=30`, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` |
| 호스트 ROS 오버레이 | `~/cobot2_ws/install/setup.bash` |
| 장비 | 두산 M0609, OnRobot RG2, RealSense D435i |
| 로봇 제어기 | `192.168.1.100`, ROS 접두어 `/dsr01/dsr_controller2` |
| 활성 TCP | `grip`. 플랜지에서 닫힌 손끝까지 250 mm를 앞서 실기에서 확인 |
| 화면 | 데스크톱 터미널의 `DISPLAY`와 읽을 수 있는 `XAUTHORITY` 필요 |

문서 작성 시 `yolo-detection`은 정지 상태였고, 위 컨테이너 파일 네 개는 존재했습니다. 호스트에 별도로 실행 중인 `realsense2_camera`가 발견됐습니다. 카드 V5 미리보기는 D435i 장치를 직접 열기 때문에 카메라를 이미 사용하는 작업이 있으면 그 작업을 종료하거나 사용이 끝난 뒤 시작합니다. 다른 작업자의 프로세스 종료는 먼저 확인합니다.

## 실행 순서

프로젝트 루트에서 아래 명령을 단계별로 실행합니다.

```bash
cd /home/sohojin/lockerbot_safety_dev/lockerbot
bash return_selection_dev/card_v5_run.sh verify
bash return_selection_dev/card_v5_run.sh preview
```

- `verify`는 모델 파일 접근, Python 모듈과 ROS 타입을 검사합니다. 카메라 영상 수신은 `preview`에서 확인합니다.
- `preview`는 영상과 집기 후보를 표시합니다. `Q` 또는 `Esc`로 닫습니다.
- 스크립트가 시작한 컨테이너는 종료할 때 정리합니다. 기존에 실행 중인 컨테이너는 그대로 사용합니다.

**실기 승인과 현장 점검을 마친 뒤에만** 아래 명령을 사용합니다. 로봇 대기·정지 상태와 작업 공간을 확인하고, 같은 로봇에 다른 실기 드라이버가 연결돼 있으면 기존 연결을 우선 확인합니다. `driver`는 제어권을 요청할 수 있습니다. `execute`는 시작할 때 RG2를 열고 기존 대기 자세로 이동합니다.

```bash
# 터미널 1. 호환되는 실기 드라이버가 이미 실행 중이면 이 명령은 생략합니다.
bash return_selection_dev/card_v5_run.sh driver

# 터미널 2. 위 미리보기를 닫고, 실기 구동을 승인받은 뒤 실행합니다.
bash return_selection_dev/card_v5_run.sh execute
```

`execute`는 `/onrobot/sendCommand`의 `onrobot_rg_msgs/srv/SetCommand`와 두산 `STANDBY` 응답을 확인합니다. 집기 전에 등록된 `grip`을 선택하고 다시 조회합니다. TCP가 선택되지 않으면 펜던트의 등록 이름과 활성 상태를 확인합니다. 기존 교시 파일과 카메라 보정값은 현재 설치 기준과 일치해야 합니다.

## OpenCode에 전달할 요약

> 이 인계서와 `return_selection_dev/card_v5_run.sh`를 기준으로 기존 환경을 재사용해 주세요. 먼저 `verify`와 `preview`를 순서대로 실행하고, 명령 결과와 카메라 영상 수신 여부를 보고해 주세요. 카메라 점유나 드라이버 중복이 발견되면 실행 중인 작업의 이름을 확인해 주세요. 실제 로봇 조작은 별도 승인 뒤 진행합니다. 환경 변경이 필요하면 원인과 필요한 변경을 먼저 알려주세요.
