# 학습한 출입증 모델을 사용하는 v5 집기 시험

기본 가중치는 `~/lockerbot/training/card_train/runs/segment/team_card/weights/best.pt`입니다.
소스/설치 위치의 상위에서 `lockerbot` 프로젝트를 찾으므로 Docker의 `/root/lockerbot`도 지원합니다.
다른 위치에서는 `--weights /실제/경로/best.pt`를 지정하세요.

## 실행

ROS/두산 드라이버가 설치된 Docker 컨테이너 안에서:

```bash
cd /root/lockerbot/ws_cobot2
source /opt/ros/jazzy/setup.bash
colcon build --packages-select lockerbot_interfaces lockerbot_perception
source install/setup.bash

# 카메라, 모델, 끝점 좌표 확인. 로봇 서비스 연결이나 이동을 하지 않습니다.
ros2 run lockerbot_perception track_card_v5 --preview

# 한 팀원의 카드만 허용하는 경우
ros2 run lockerbot_perception track_card_v5 --preview --card-label soeun_card

# 기존 v5처럼 세 자세와 관절각 교시
ros2 run lockerbot_perception track_card_v5 --teach

# 교시/보정값을 사용하는 실제 이동, 집기, 복귀, 그리퍼 열기
ros2 run lockerbot_perception track_card_v5 --execute
```

소스 폴더에서는 `python3 track_card_v5.py --preview`로도 실행할 수 있습니다.
`--bundle`, `--colors`는 사용하지 않습니다. 카드명은 학습 모델의 클래스명입니다.
`--device cpu` 또는 `--device 0`, `--conf 0.70`, `--timeout 10`을 지정할 수 있습니다.
Q/ESC로 미리보기를 종료합니다.

## 코드 연결

```text
track_card_v5 (교시·작업 순서·hand-eye·이동·그리퍼)
  └─ handover_perception.BadgePerception
      ├─ adapters.RealSenseCamera + FrameGrabber
      ├─ adapters.YoloSegDetector → vendor.card_seg.run_model / analyze_mask
      ├─ core.run_badge_owner / run_badge_grasp + DetectionConfirmation
      └─ core.badge_edge_geometry (추정 평면 위 카드 사각형 복원, 단위 m)
```

이 함수/클래스들은 `perception_node`와 같은 공통 구현입니다.
v5는 이를 직접 호출하는 단독 시험 프로그램입니다. 별도 `perception_node`나
`realsense2_camera`와 동시에 실행하면 카메라가 중복으로 열릴 수 있으므로 종료 후 실행하세요.
기존 `BADGE_GRASP` 액션의 결과는 계속 카드 중심·카메라 좌표계(m)입니다.
v5는 같은 분석 결과에서 짧은 변 중점을 선택하고, 모션 계층 경계에서 mm로 변환한 뒤
`hand_eye`와 실제 플랜지 자세로 로봇 베이스 좌표를 계산합니다.

공통 카드 자세 검사(깊이, 기울기, 크기, 가림)와 3프레임 연속 확인을 적용합니다.
색상 대신 `hojin_card`, `jihwan_card`, `seungmuk_card`, `soeun_card` 같은 모델 라벨을 사용합니다.
한 장만 허용하며 관측 자세로 이동한 뒤에도 같은 라벨을 새 프레임으로 다시 확인합니다.
미리보기는 집기 좌표 확정 뒤 해당 결과 화면을 유지합니다. 이동 중 목표를 갱신하는 추적은 아닙니다.

## 모션·현장 설정

`vendor/card_motion/track_card*.py`는 기존 시험의 로봇/기구학/경로 검사 코드를
패키지 내부로 옮긴 것입니다. import만 상대 경로로 바꿨습니다.
MoveJ 접근, MoveL 진입·인출, 손목 특이점 검사, 도착 확인과 복귀 후 RG2 열기를 유지합니다.
끝점 선택은 로봇 TCP에서 더 가까운 짧은 변 중점입니다.

제공받은 기존 `poses_v5.json`, `hand_eye.json`을 각각
`config/handover_poses_v5.json`, `config/handover_hand_eye.json`으로 복사했습니다.
`--poses /경로/poses.json --calibration /경로/hand_eye.json`으로 다른 파일을 지정할 수 있습니다.
설치 후 교시 파일을 별도로 관리하려면 `--poses`에 쓰기 가능한 경로를 지정하세요.

필요한 Python 라이브러리는 numpy, scipy, opencv-python(GUI 지원), Pillow, ultralytics,
pyrealsense2입니다. 실기에는 기존 dsr_msgs2와 onrobot_rg_msgs ROS 인터페이스도 필요합니다.
OpenCV 창을 사용하는 Docker의 DISPLAY/X11 설정은 기존 실행 설정을 사용합니다.

## 검증

```bash
python3 -m pytest test/ -q
```

로봇 호출은 Mock으로 대체해 이동 순서/실패 처리를 확인하고, 단위 변환과 평면 복원,
여러 카드/잘못된 라벨/불량 깊이/가림 거절을 확인합니다. 실제 모델의 사진 추론은
별도로 확인하며, 실제 로봇 동작과 RealSense 스트림은 실행하지 않습니다.
