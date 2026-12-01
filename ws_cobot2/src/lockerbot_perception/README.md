# lockerbot_perception (perception_node 기본 틀)

task_manager_node 의 인식 요청을 받는 ROS 2 Jazzy Python 액션 서버입니다.
`ws_cobot2/src/` 에 이 폴더째로 넣고 빌드하면 됩니다. 공용 인터페이스(`lockerbot_interfaces`)는 바꾸지 않았어요.

| 액션 | mode | 하는 일 | 결과 |
|---|---|---|---|
| `/lockerbot/identify_user` (IdentifyUser) | `FACE` | 얼굴 인식 → 등록 직원 | `user_id`, `display_name`, `confidence`, `observed_at` |
| | `BADGE_OWNER` | 카드 세그 클래스(예: `hojin_card`) → 카드 소유자 | 같음 |
| `/lockerbot/detect_items` (DetectItems) | `BADGE_GRASP` | 카드 하나의 집기 위치·기울기 | `items[0].grasp_pose`, `pose_valid`, `valid_until`, `occluded` |
| | `SCAN_TRAY` | 트레이 물품 목록·위치 | `items[]` (`item_id` 는 비움) |
| | `FIND_ITEMS` | 반환 대상 재탐색 | `items[]` + `missing_item_ids` |

FACE 중에는 `/lockerbot/camera/image_raw` 로 원본 미리보기 영상을 보냅니다.

## 실시간 영상 보기

노드가 켜져 있는 동안 계속 `/lockerbot/perception/debug_image` 로 그림을 보냅니다 (기본 15fps).
- 마스크 + 박스 + `이름 conf` (카드·물품), 얼굴 박스 + `이름 점수` (모르는 얼굴은 빨강)
- 위쪽 줄: 현재 모드 | 단계 | 검출 수 (예: `BADGE_GRASP | DETECTING_BADGE | 1 det`)
- 쉴 때는 `idle_detect`(기본 card) 모델을 돌려서 보여 줍니다. 액션이 오면 그 액션의 검출 결과가 그대로 보여요.
- 카메라는 `FrameGrabber` 스레드 하나만 열고, 액션과 미리보기가 그 프레임을 같이 씁니다.

```bash
# 방법 1: rqt (컨테이너 안 다른 터미널)
ros2 run rqt_image_view rqt_image_view /lockerbot/perception/debug_image

# 방법 2: 노드가 직접 OpenCV 창 띄우기
ros2 launch lockerbot_perception perception.launch.py params:=<경로>/perception.yaml show_window:=true
```
창이 안 뜨면 호스트에서 `xhost +local:` 를 하고, 컨테이너가 `-e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix` 로 떠 있는지 확인하세요.
GPU 부담을 줄이려면 `idle_detect:=none` (쉴 때는 원본만), `preview_fps:=10`.
"얼굴 = 출입증 주인" 비교는 문서대로 task_manager 가 합니다 (FACE 와 BADGE_OWNER 결과의 user_id 비교).

## 파일

```
lockerbot_perception/
  perception_node.py   ROS 노드: Goal 검사, BUSY 거절, feedback, 취소, 결과 메시지 변환
  core.py              ROS 없는 판단 로직 (상태 코드, 자세 계산, 연속 확인, FIND_ITEMS 연결)
  adapters.py          카메라/모델 어댑터 (모델 교체는 여기만)
  vendor/card_seg.py   realsense_card_test.py 원본 복사 (run_model, analyze_mask, 병합, 거리 필터)
  vendor/face_rec.py   face_test.py 원본 복사 (InsightFace/SFace, FaceDB, Matcher)
config/perception.yaml 실제 장비용 파라미터
config/mock.yaml       카메라·모델 없이 통신만 확인
config/identities.yaml 얼굴 이름/카드 클래스 → user_id, item_id → 검출 라벨 (예시 값)
launch/perception.launch.py
test/test_core.py      ROS 없이 pytest
```

## 실행 (Docker `soeun0127/ros2-robot-dev:jazzy-rs`)

```bash
cd ~/lockerbot/ws_cobot2            # lockerbot_interfaces 와 같은 src 안에 lockerbot_perception
source /opt/ros/jazzy/setup.bash
colcon build --packages-select lockerbot_interfaces lockerbot_perception
source install/setup.bash

# 1) 카메라·모델 없이 통신만 (task_manager 연동 먼저 할 때)
ros2 launch lockerbot_perception perception.launch.py mock:=true

# 2) 실제 RealSense + 모델 (perception.yaml 의 가중치/DB 경로를 먼저 고치기)
ros2 launch lockerbot_perception perception.launch.py params:=$PWD/src/lockerbot_perception/config/perception.yaml
```

다른 터미널에서 확인:
```bash
ros2 action send_goal --feedback /lockerbot/detect_items lockerbot_interfaces/action/DetectItems \
  "{session_id: s1, task_id: t1, mode: BADGE_GRASP, timeout: {sec: 5}}"
ros2 action send_goal --feedback /lockerbot/detect_items lockerbot_interfaces/action/DetectItems \
  "{session_id: s1, task_id: t1, mode: SCAN_TRAY, location_id: tray:1, timeout: {sec: 5}}"
ros2 action send_goal --feedback /lockerbot/detect_items lockerbot_interfaces/action/DetectItems \
  "{session_id: s1, task_id: t1, mode: FIND_ITEMS, location_id: drawer:1, target_item_ids: [ITEM_HOJIN_CARKEY], timeout: {sec: 8}}"
ros2 action send_goal --feedback /lockerbot/identify_user lockerbot_interfaces/action/IdentifyUser \
  "{session_id: s1, mode: FACE, timeout: {sec: 8}}"
```

필요한 pip 패키지 (이미지에 없으면): `pip install ultralytics` (카드/물품), `pip install insightface onnxruntime-gpu` (얼굴, 안 되면 `face_backend: sface`).
ROS RealSense 노드(realsense2_camera)가 켜져 있으면 카메라를 못 여니 끄고 실행하세요.

## 동작 규칙 (ros_interfaces.md 기준)

- **접수 전 거절**: 잘못된 mode, 빈 session_id/task_id, timeout ≤ 0, FIND_ITEMS 인데 대상 없음/중복, SCAN_TRAY·FIND_ITEMS 인데 location_id 없음, 이미 다른 Goal 처리 중(카메라 하나라 한 번에 하나).
- **상태 코드**: `success` 는 `code == OK` 일 때만 true, 실패는 항상 message 채움.
  - BADGE_GRASP: 유효 자세 → OK / 카드는 있는데 자세 불량(기울기·거리·크기·깊이·가림) → `POSE_INVALID` (카드 정보는 `pose_valid=false` 로 같이 보냄) / 못 찾음 → `NOT_FOUND`
  - SCAN_TRAY: 비어 있어도 `OK + items=[]`
  - FIND_ITEMS: 다 찾음 OK / 일부 `PARTIAL_FAILURE` / 하나도 못 찾음 `NOT_FOUND`. 찾은 관측은 항상 보존
  - FACE/BADGE_OWNER: 미등록·불명확 → `NOT_RECOGNIZED`, user_id 비움
  - 영상을 못 받거나 관측이 덜 끝남 → `TIMEOUT`, 취소 → `CANCELLED`, 모델 로딩 등 예외 → `EXECUTION_FAILED`
- **ROS 종료 상태**: OK → succeed, CANCELLED → canceled, 그 외 → abort (Result 는 항상 채움).
- **오검출 방지**: 같은 물체가 `confirm_frames`(3) 프레임 연속 잡혀야 인정 (팀 코드 DetectionConfirmation). 얼굴은 `face_confirm_frames`(5) 연속 같은 사람.
- **좌표**: `grasp_pose` 는 `camera_color_optical_frame` 기준(m). 위치 = 마스크 깊이 중앙값 중심, 자세 = z축이 카드 평면 법선 반대(접근 방향), x축이 카드 긴 변. 로봇 베이스로 바꾸는 건 TF(hand-eye)에서 합니다.
- `valid_until` = 관측 시각 + `observation_valid_sec`(5초), UTC 벽시계 기준. pose_valid=false 면 0.
- `occluded`: 카드는 마스크가 쪼개져 합쳐졌거나 사각형 대비 채움 비율이 낮을 때, 물품은 더 가까운 다른 물체가 박스를 덮을 때.
- **item_id**: SCAN_TRAY 는 비움. FIND_ITEMS 는 `identities.yaml` 의 `items`(item_id → 라벨), 없으면 `storage_db_path` DB 의 `items.name` → `name_labels` 로 라벨을 찾아, 라벨이 맞는 검출에 붙입니다. 같은 종류 물품을 여러 개 찾으면 영상으로 구분이 안 돼서 item_id 를 비워 둡니다. DB 는 읽기만 합니다.

## 모델 바꾸기

`adapters.py` 에서 `detect(frame) -> list[CardInfo]` 또는 `recognize(frame) -> FaceHit` 모양만 맞추면 됩니다. 파라미터로 고르는 값:
`card_backend: yolo_seg|mock`, `item_backend: yolo_seg|yolo_world|mock`, `face_backend: insightface|sface|mock`, `camera_source: realsense|mock|image:/경로.jpg`.

## 테스트

```bash
cd src/lockerbot_perception && python3 -m pytest test/ -q     # ROS·카메라 없이 13개
```

## 아직 남은 것 (TODO)

- 세션 만료(`SESSION_EXPIRED`) 검사는 perception 이 세션 정보를 몰라서 안 함. 필요하면 task_manager 쪽에서.
- 실제 RealSense + best.pt 로 아직 안 돌려 봄. `max_tilt_deg`, `card_size_tol`, `min_fill_ratio` 는 현장에서 조정 필요.
- 얼굴 진위(사진 들이대기) 방지 없음.
- realsense2_camera ROS 토픽을 구독하는 카메라 어댑터는 없음 (지금은 pyrealsense2 직접).
- 쉴 때 미리보기 검출은 그림용이고 액션 결과로 쓰지 않음.
