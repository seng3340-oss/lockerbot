# 기존 물품 모델로 차키·깊이 좌표 확인

## 터미널에서 별도 카메라 창 열기

호스트 터미널에 처음 한 번 `bash cv_realsense_test/run.sh build-window`로 GUI 전용 이미지를 준비하고 `bash cv_realsense_test/run.sh view`를 실행한다. **브라우저가 아닌 독립 카메라 창**이 바로 열린다. 종료는 창의 Close camera/X 또는 Ctrl+C다. Tk는 Docker에만 설치하며 OpenCV headless 추론 환경은 유지한다. X11 소켓과 현재 사용자의 인증 파일을 전달하고 네트워크는 차단한다. 광범위한 xhost 허용은 사용하지 않는다. 카메라를 단독 사용하므로 `camera` 모드나 다른 카메라 드라이버와 동시에 실행하지 않는다. 로봇 제어 기능은 없다. `view --display-check`는 카메라 없이 창 표시만 검사한다.

2026-11-30 실제 연결 후 60프레임 모두 차키 검출, 59프레임 유효 깊이를 확인했다. 이후 사용자 요청으로 브라우저 미리보기에서 독립 Tk 창으로 변경하고 재연결 후 실제 영상도 확인했다. 읽기 전용 로봇 모니터링을 함께 실행하면 BASE **추정값**과 실제 TCP 오프셋도 표시한다. 홈 이동 후에도 동일 차키의 BASE 추정은 약 [478,5,33]mm였지만 절대 위치 교정이나 파지 성공 검증을 마친 것은 아니다. 아래 초기 준비 결과의 '미연결'은 실측 전 상태다.

`geometry_preview.py`는 관측 시각의 실제 BASE→플랜지 자세와 `calibration/reference_hand_eye.json`의 컬러 광학→플랜지 변환을 합성한다. 사용자가 D435i 장착 위치·브래킷·방향이 같다고 확인하여 `calibration_confirmed=true`로 재사용했다. 원본 mm 평행이동은 설정에서 m로 변환했다. 원본은 12개 샘플, 교차 검증 최대 7.773mm/1.497도이며 현재 작업대 독립 점 정확도 확인을 뜻하지 않는다. `calibration_accuracy_validated=false`와 미확인 파지 프로필은 그대로 유지하여 grip 목표는 null이다. 카드 동작·저장 자세·카드 판별기는 사용하지 않는다. 여러 후보·잘못된 프레임·깊이 없음·오래된 영상·시각 불일치·다른 TCP는 차단한다. 모든 결과의 robot_motion_enabled와 coordinates_are_robot_goals는 false이며 Docker의 좌표·깊이 검사 21개를 통과했다.

카메라 창의 최신 상태/영상은 `output/window/latest_status.json`, `output/window/latest_prediction.jpg`에 저장한다. 과거 60프레임 검증은 `output/live`에 보존했다. 읽기 전용 자세 수신은 다른 호스트 터미널에서 `bash terminal_runtime/run.sh pose-watch 192.168.1.100`으로 시작한다. 실제 로봇 제조사 bringup과 중복 실행하지 않는다.

로봇 빌드·연결·수동 시험을 포함한 전체 명령은 [터미널 실행 안내](../TERMINAL_RUN_GUIDE.md)에 있다. 로봇 이미지는 중단된 빌드를 완료해야 하며, 실제 로봇 launch와 카메라 기반 자동 집기는 미검증·미완성이다.

이 폴더는 **카메라 인식 시험 전용**입니다. ROS·로봇·그리퍼 클라이언트가 없고, 추론 컨테이너는 `--network none`으로 실행합니다. 기존 `rs_dev`, 운영 DB와 로봇 실행 설정은 수정하지 않습니다. 재학습도 하지 않습니다.

## 원본 자료와 환경

- 저장소: `seng3340-oss/lockerbot`, 확인한 `feat/train_card` 커밋 `70b35a4274ba41da35459321654daa803058ad69`
- 모델: `training/object_train/runs/segment/dummy_object/weights/best.pt`
- 모델 크기: 6,038,884 bytes. `assets_manifest.json`의 Git blob 해시와 대조하며, 다운로드된 파일의 SHA256은 `assets/verified.json`에 기록합니다.
- 클래스: `candy_can`, `car_key`, `ear_phone_case`, `lip_balm`
- 체크포인트에 기록된 Ultralytics 버전: `8.4.220`. 같은 버전의 headless 패키지와 PyTorch `2.9.1` / torchvision `0.24.1` CPU 빌드를 별도 가상환경에 설치합니다.
- 원본 카메라 시험 코드는 `assets/reference/realsense_card_test.py`에 보존합니다. 직접 수정하거나 실행하지 않고, 물품 전용 `object_probe.py`로 시험합니다.

원본 다운로드는 고정 커밋의 HTTPS 파일 주소만 사용합니다. `git pull`, checkout, commit 같은 Git 명령은 없습니다. 카메라 추론에 GPU는 필수가 아니며 CPU 처리 속도는 측정 결과로 확인합니다.

## 카드용 설정에서 바꾼 점

| 기존 코드의 가정 | 물품 시험에서 적용 |
| --- | --- |
| 기본 모델 경로가 `runs/segment/card/...` | 해시 확인한 기존 물품 `best.pt`만 사용 |
| 여러 클래스 중 신뢰도가 높은 검출 | `car_key` 클래스만 추론·표시 |
| 카드 86×54mm 크기 제약·조각 합치기 | 카드 크기 가정과 마스크 조각 합치기를 사용하지 않음 |
| RealSense 실패 시 웹캠 자동 대체 | RealSense가 없으면 중단. 웹캠으로 대체하지 않음 |
| 깊이가 없는 2D 결과도 표시 | 2D 결과는 표시할 수 있지만 `depth_valid=false`, XYZ는 null |
| 외곽 사각형 중심으로 위치 계산 | 마스크 내부의 실제 유효 깊이 픽셀을 대표점으로 선택. 차키 고리의 빈 공간 제외 |

RGB와 깊이를 컬러 기준으로 정렬하고, 내부 마스크의 유효 깊이 중앙값과 RealSense SDK 역투영을 사용합니다. 유효 픽셀 20개 미만 또는 내부 유효 깊이 비율 50% 미만이면 XYZ를 제공하지 않습니다. 기본 깊이 범위는 0.1~1.0m이며 시험 거리와 장치 조건에 따라 명시적으로 조정할 수 있습니다.

이 대표점은 물품의 관측 위치 추정치입니다. **검증된 파지점·로봇 목표 자세가 아닙니다.** 여러 차키가 보이면 `ambiguous=true`로 표시하고 자동으로 어느 개인의 물품인지 선택하지 않습니다.

## 실행 순서

호스트에서 먼저 경로를 확인합니다.

```bash
cd ~/lockerbot/return_selection_dev
pwd

# 모델 원본 검증·별도 이미지 준비. 기존 실행 컨테이너는 변경하지 않음
bash cv_realsense_test/run.sh build

# 모델 로딩·클래스·환경 버전 확인. 카메라 스트림 없음
bash cv_realsense_test/run.sh check

# 수치 처리·깊이 없음·카메라 없음·차키 클래스 선택 검사
bash cv_realsense_test/run.sh test

# 저장된 차키 검증 이미지 3장으로 추론. 실제 깊이가 없으므로 XYZ=null
bash cv_realsense_test/run.sh smoke
```

별도 이미지 이름은 `lockerbot-object-cv:cpu`입니다. 호스트와 기존 ROS 컨테이너에 패키지를 설치하지 않습니다. 설치 방법은 [Ultralytics 공식 문서](https://docs.ultralytics.com/quickstart/)의 headless 환경과 [PyTorch 공식 CPU 버전 조합](https://pytorch.org/get-started/previous-versions/)을 사용합니다.

RealSense를 연결한 뒤 차키 하나를 카메라 앞에 두고 실행합니다.

```bash
bash cv_realsense_test/run.sh camera --frames 30
# 여러 대라면 실제 장치 시리얼을 지정
bash cv_realsense_test/run.sh camera --serial 실제시리얼번호 --frames 30
```

USB 버스와 이름에 RealSense가 있는 비디오 장치만 전달합니다. 호스트 네트워크, 전체 `/dev`, privileged 모드, 로봇 프로그램은 사용하지 않습니다. 카메라가 없거나 여러 대인데 시리얼을 지정하지 않으면 종료 코드 2로 중단합니다. 차키나 유효 깊이를 확인하지 못한 시험은 종료 코드 3입니다.

결과는 아래에 저장합니다. 같은 모드의 재시험은 최신 결과를 갱신하므로 보존할 결과는 먼저 다른 폴더에 복사하세요.

- `output/offline/results.json`, `car_key_*_prediction.jpg`: 저장된 검증 이미지 추론
- `output/live/results.json`: 카메라 프레임별 인식·깊이 결과
- `output/live/latest_prediction.jpg`: 마지막 실제 인식 화면
- `output/live/latest_depth_m.npy`: 마지막 실제 정렬 깊이 배열(m)

출력의 `xyz_camera_m=[X,Y,Z]`는 **컬러 카메라 광학 좌표계**, 단위 m입니다. X는 화면 오른쪽, Y는 아래쪽, Z는 카메라 앞쪽입니다. `coordinate_frame`은 결과를 설명하는 라벨이며 ROS TF를 발행하지 않습니다. 모든 결과에는 `robot_motion_enabled=false`, `tcp_used=false`, `coordinates_are_robot_goals=false`를 표시합니다. 저장 이미지의 성공은 현장 인식 성능이나 실시간 깊이 측정 성공을 뜻하지 않습니다.

## 현재 TCP와 z=250의 관계

로봇 실행 설정 `../doosan_driver.json`에는 현재 `frames.controller_tcp_name="grip"`이 들어 있습니다. `DoosanRG2Backend._ready()`는 `get_current_tcp`로 **활성 TCP 이름만** 확인합니다.

- 코드가 TCP 숫자 `[0,0,250,0,0,0]`을 생성·설정하거나 활성 TCP를 자동 변경하지 않습니다.
- 사용자 설명이 플랜지 기준 TCP 오프셋 X=0, Y=0, Z=250mm, 자세=0이라는 뜻이고, 컨트롤러의 `grip` 프리셋에 그 값이 저장되어 활성화되어 있다면, 그 TCP를 사용하는 구조입니다.
- **이름만 같고 내부 숫자가 다른 경우까지 검사하지는 않습니다.** 이번에는 로봇을 조회하지 않았으므로 실제 저장된 오프셋은 확인하지 않았습니다.
- `robot_teaching.json`과 수동 시험의 `tcp_frame`은 아직 미입력입니다. 컨트롤러 TCP 이름과 ROS 프레임 이름이 자동으로 같은 값이 되는 것은 아닙니다.
- URDF의 `tool0` 링크는 모델링 프레임입니다. 그 이름만으로 컨트롤러의 `grip`과 같다고 볼 수 없습니다.
- 티칭할 때 동일한 `grip` TCP로 TCP의 작업 좌표를 기록해야 합니다. **작업 좌표나 카메라 깊이에 250mm를 별도로 더하면 안 됩니다.**

카메라 역투영은 TCP 없이 수행하며 BASE 미리보기는 실제 플랜지 자세와 hand-eye 보정값을 사용합니다. 실제 TCP는 `grip` 이름과 250mm 오프셋을 대조하는 데만 사용합니다. 실제 이송에는 작업대 점 정확도, 파지점·폐쇄 중 간섭, 경로 검증과 개인 물품 ID·트레이·반환 확인을 기존 실행부에 연결해야 합니다.

## 이번 준비·검증 결과

- 기존 `best.pt` 원본 해시 검증·Docker 모델 로딩·4종 클래스 확인 통과
- 저장된 차키 검증 이미지 3장 모두 인식. 모델 신뢰도 약 0.943 / 0.962 / 0.945이며 현장 정확도 평가값은 아님
- 깊이 없음·잘못된 깊이·낮은 유효 비율·마스크 빈 구멍·차키 클래스 선택·카메라 없음 등을 포함한 검사 8개 통과
- 출력 권한 문제를 현재 호스트 사용자·그룹으로 컨테이너를 실행하도록 수정해 이미지·JSON 저장 확인
- 실제 RealSense는 미연결. 미연결 시 종료 코드 2로 중단하는 것까지 확인했으며, **실시간 깊이 좌표는 아직 검증하지 않음**
- 로봇·Git 변경 없음. 보호한 기존 코드·설정 1,499개 해시 변경 없음

요약은 `output/verification.json`, 저장 이미지 결과는 `output/offline/results.json`에서 확인합니다. 카메라 연결 후 `camera` 명령으로 실제 RGB·깊이를 검증해야 합니다.
