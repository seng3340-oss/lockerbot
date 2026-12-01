# 터미널 실행과 별도 카메라 창

현재 요청한 **CV 물품 집기 + 수동 서랍 개폐 + 터미널 A~E 단계 실행**은 [새 단계별 실행 안내](STAGED_ROBOT_TEST_GUIDE.md)를 사용한다. 아래는 기존 미리보기·고정 좌표 시험 경로의 기록이며 새 CV 경로와 혼합 실행하지 않는다.

카메라 미리보기는 **브라우저가 아닌 독립 Tk 창**을 사용하며 호스트 Python에 패키지를 설치하지 않는다. 실제 장치에서 독립 창·차키 검출·depth·실제 로봇 자세 수신을 확인했다. 창의 BASE 값은 아직 실측 교정이 끝나지 않은 도면 기반 추정값이며 자동 집기 목표가 아니다.

로봇용 `lockerbot-robot-terminal:jazzy-rs` 이미지는 빌드 도중 사용자의 중단 요청으로 취소됐다. 아래 로봇 빌드·headless launch는 준비용 경로이며, 최종 빌드와 실물 동작 통과를 확인한 명령으로 표현하지 않는다. 기본 SDK 빌드 대상은 기존 저장소와 같은 DRCF 2다. 다른 제어기 버전이면 대응을 확인해야 한다. 이 문서는 장비를 실행하거나 실행 설정을 켜지 않는다.

**추가 확인:** `~/ws_cobot_pjt/ws_dsr/install`의 기존 설치본을 Docker에 연결해 전체 메시지 import·hardware/controller 라이브러리 로드·launch 인자 검사를 통과했다. 전체 재빌드 대신 `bash terminal_runtime/run.sh existing-shell`을 사용할 수 있다. 기존 코드와 설치본은 읽기 전용이며 실제 드라이버 시작은 별도다. 노션·Git·장치 설정 대조 결과와 카드 자료의 제한된 참고 범위는 [소지품 실물 파지 연결 방향](REAL_GRASP_INTEGRATION_PLAN.md)에 정리했다.

## 1. 호스트 터미널 A — 차키 카메라 창

케이블을 다시 연결한 뒤:

```bash
cd ~/lockerbot/return_selection_dev
docker ps
bash cv_realsense_test/run.sh build-window
bash cv_realsense_test/run.sh view
```

`build-window`는 기존 CV 이미지 위에 Tk를 추가한 `lockerbot-object-cv-window:cpu`를 준비한다. 한 번 성공한 뒤에는 `view`만 실행한다. 이 터미널은 계속 열어 둔다. 다른 카메라 프로그램과 동시에 장치를 열지 않는다. 연결 오류는 창에 표시한다. 창의 Close camera/X 또는 `Ctrl+C`로 종료한다.

## 2. 별도 화면 창과 표시 검사

```bash
bash cv_realsense_test/run.sh view --display-check
```

위 명령은 카메라를 열지 않고 화면 연결만 확인한 뒤 닫는다. 실제 화면은 1번의 `view` 하나로 열린다. 인식 윤곽과 카메라 기준 XYZ(mm)를 표시한다. 이 화면에는 로봇 이동 버튼이나 이동 요청 기능이 없다. 유효 깊이가 없으면 NO VALID DEPTH를 표시한다. 일반 노트북 터미널의 DISPLAY와 XAUTHORITY 인증 파일 및 X11 소켓을 Docker로 전달한다. 광범위한 `xhost +` 설정은 필요 없다.

## 3. 선택 검사

아래 check/test/smoke는 카메라를 사용하지 않는다.

```bash
cd ~/lockerbot/return_selection_dev
bash cv_realsense_test/run.sh check
bash cv_realsense_test/run.sh test
bash cv_realsense_test/run.sh smoke
```

실시간 측정 결과를 저장하려면 먼저 A에서 미리보기를 종료하고 실행한다.

```bash
bash cv_realsense_test/run.sh camera --frames 60
```

결과는 `cv_realsense_test/output/live/results.json`, `latest_prediction.jpg`, `latest_depth_m.npy`다. 같은 모드 재실행 시 최신 파일을 갱신한다.

## 읽기 전용 로봇 자세와 BASE 추정값 같이 보기

로봇 제조사 bringup과 중복 실행하지 않는다. 이 수신 도구는 제어권·서보·안전 상태·TCP·이동을 변경하는 API를 호출하지 않는다. 원래 위치 요청 API의 대기 문제를 실제 모니터링 수신으로 해결했다. TCP 이름은 접속 시 읽으므로 TCP 프리셋을 바꾸면 수신을 종료하고 다시 연결한다.

```bash
# 호스트 터미널 A: 준비된 이미지라면 build-probe는 다시 할 필요 없음
bash terminal_runtime/run.sh build-probe
bash terminal_runtime/run.sh pose-watch 192.168.1.100
```

```bash
# 다른 호스트 터미널 B
bash cv_realsense_test/run.sh view
```

카메라 창에 실제 grip 오프셋과 `BASE estimate / hand-eye`가 같이 표시된다. 창은 `terminal_runtime/output/robot_pose_history.json`의 최근 15초 이력에서 카메라 global timestamp와 0.25초 이내인 수신 자세를 찾는다. SDK 수신 시각은 컨트롤러 내부 측정 시각 자체가 아니며, 현재 검증은 정지한 상태에 한정한다. 장비가 움직이는 동안의 정밀 시간 보정은 별도다. 새 영상/자세가 없거나 시각이 맞지 않으면 BASE 값도 제공하지 않는다.

수신 터미널에서 Ctrl+C로 종료한다. 다른 터미널에서 이번 수신 컨테이너만 멈출 때는 `docker stop --timeout 3 lockerbot_pose_read_only`를 사용한다. 수신이 끝난 뒤에만 제조사 bringup을 실행한다.

설정은 `cv_realsense_test/camera_robot_geometry.json`이다. 사용자의 동일 카메라 장착 확인에 따라 기존 hand-eye 행렬을 재사용하여 `calibration_confirmed=true`다. 카드 실행 코드는 사용하지 않는다. `calibration_accuracy_validated=false`는 현재 작업대 독립 점 정확도가 아직 확인되지 않았음을 뜻한다. 파지 설정도 미확인 상태이므로 실제 grip 목표는 생성하지 않는다. URDF 명목 변환은 참고용으로만 남기고 현재 BASE 계산에는 측정 hand-eye를 사용한다.

TCP 오프셋은 실제 TCP·플랜지 상대 변환에서 약 [0,0,250]mm로 확인했다. 사용자가 알려준 열림 끝 232mm·닫힘 끝 250mm는 파지 프로필에 기록했다. 실제 개방 폭·손끝에서 접촉점까지 깊이·파지 방향은 아직 null이므로 grip 목표는 생성하지 않는다. 18mm는 BASE Z에 무조건 더하지 않고 툴 축 회전을 적용한다. 250mm를 작업 좌표에 다시 더하지 않는다.

창의 최신 관측과 계산 결과는 `cv_realsense_test/output/window/latest_status.json`, 영상은 `latest_prediction.jpg`에 저장한다. 실제 SDK 상태는 SAFE_OFF2에서 사용자 펜던트 홈 이동 후 STANDBY로 변경된 것을 확인했으며 이 도구가 안전 상태를 해제한 것은 아니다. 코드가 자동으로 움직이지 않는다. 좌표·깊이 검사는 Docker에서 21개 통과했다.

## 4. 호스트 터미널 C — 로봇 이미지 빌드

장비 연결 없이 할 수 있다. 로봇·카메라 드라이버를 시작하지 않는다. 최초 빌드에는 다운로드와 컴파일 시간이 필요하다. 호스트에 Modbus/ROS를 설치하지 않는다.

```bash
cd ~/lockerbot/return_selection_dev
bash terminal_runtime/run.sh build
bash terminal_runtime/run.sh status
```

빌드 실패 시 다음 단계로 넘어가지 않는다. 기존 `rs_dev`와 설치 overlay는 수정하지 않는다.

## 5. C — 새 로봇 터미널 컨테이너 접속

```bash
bash terminal_runtime/run.sh shell
```

이후 프롬프트는 컨테이너 내부다. 프로젝트 overlay 뒤에 **전체 dsr_msgs2를 포함한 로봇 overlay**를 source한다. 기존 rs_dev의 최소 메시지 빌드가 전체 드라이버 메시지를 가리지 않도록 분리했다. 두 overlay는 helper가 자동으로 source한다. 추가 pip 설치나 source 명령은 필요 없다.

컨테이너 이름은 `lockerbot_robot_terminal`이다. LAN 통신을 위해 host network를 사용하며 카메라 장치는 이 컨테이너에 전달하지 않는다. 실험 기록만 호스트 `transfer_runs`에 저장하고 소스·설정은 읽기 전용 마운트다.

먼저 설치·설정 점검:

```bash
ros2 pkg prefix dsr_controller2
ros2 pkg prefix dsr_hardware2
python3 manual_robot_test.py
```

현재 JSON 기본값에서는 `ready=false`가 정상이다. 이 명령은 ROS 클라이언트·DB를 만들거나 이동하지 않는다.

## 6. C — 케이블 연결 후 로봇 제조사 드라이버 시작

로봇이 준비되고 작업자가 펜던트로 정지할 수 있는 상태에서 사용한다. 이 명령은 실제 하드웨어/컨트롤러를 시작하며 제조사 드라이버의 제어권·초기화 처리가 있으므로 단순 조회 명령이 아니다. 다른 Doosan 드라이버나 SDK probe와 중복 실행하지 않는다.

```bash
ros2 launch /opt/lockerbot/return_selection_dev/terminal_runtime/robot_headless.launch.py host:=192.168.1.100
```

192.168.1.100은 이전 자료의 주소이며 이번 LAN에서 ICMP·TCP 12345 응답과 실제 TCP/플랜지/관절 모니터링 수신을 확인했다. 위 launch의 실제 장비 정상 시작·호환성은 아직 미검증이다. 읽기 전용 pose-watch를 먼저 종료한다. 로봇의 제어권 요청이 표시되면 현장 절차에 따라 처리한다.

이 launch는 팔 서비스와 팔 모델만 시작한다. RG2·카메라 드라이버나 카메라 TF는 시작하지 않는다. 팔 모델만으로 장착 그리퍼·카메라의 충돌을 검사했다고 판단하지 않는다.

## 7. 호스트 터미널 D — 같은 컨테이너의 상태 조회

```bash
cd ~/lockerbot/return_selection_dev
bash terminal_runtime/run.sh enter
```

이후 컨테이너 내부:

```bash
ros2 node list
ros2 service list
ros2 service call /dsr01/dsr_controller2/tcp/get_current_tcp dsr_msgs2/srv/GetCurrentTcp '{}'
ros2 service call /dsr01/dsr_controller2/system/get_current_pose dsr_msgs2/srv/GetCurrentPose '{space_type: 1}'
ros2 topic list
```

TCP 이름이 `grip`인지 확인한다. 이 이름 조회는 프리셋 내부의 Z=250mm 수치까지 검증하지 않는다. 상태 조회가 실패하면 이동 시험을 진행하지 않는다.

## 8. D — 실제 집기·놓기 시험은 설정을 완료한 뒤

현재 자동 CV 집기 명령은 없다. 고정 위치 시험은 `MANUAL_ROBOT_TEST_GUIDE.md`의 기존 MainExecutor/ItemTransferExecutor 경로를 사용한다. 물품·슬롯·TCP·작업 범위·속도·파지 프로필·실제 피드백·고정 자세 20개가 필요하다. 그리퍼 상태 서버는 현장에서 검증된 경로로 별도 준비해야 한다. `/onrobot/status`가 없으면 시험은 차단된다.

현재 `manual_test.json`은 **서랍에 든 key-1을 트레이로 반환**하는 비활성 템플릿이다. 실제 차키가 트레이에 있다면 그대로 실행할 수 없다. 수납 시험은 `task.operation=STORE`, 물품 `status=ON_TRAY`, `location_id=tray:1`과 서랍의 실제 빈 적치 슬롯을 설정한다. 물품 좌표는 이 수동 모드에서만 직접 티칭하며 CV 자동 집기와 구분한다. 미확인 값을 임의로 채우거나 enabled 플래그만 켜지 않는다.

호스트에서 JSON을 편집한 뒤 아래를 사용한다. `--run-dir`는 컨테이너의 쓰기 가능한 기록 경로를 명시한다.

```bash
python3 check_teaching.py
python3 check_robot_connection.py
python3 check_doosan_driver.py
python3 check_item_transfer.py
python3 manual_robot_test.py
```

실측 설정을 완료하고 검사가 통과했을 때만:

```bash
python3 manual_robot_test.py --run-dir /opt/lockerbot/transfer_runs/manual-fixed-test --initialize
python3 manual_robot_test.py --run-dir /opt/lockerbot/transfer_runs/manual-fixed-test --execute
```

기존 시험 폴더를 덮어쓰지 않으며 작업자 확인을 직접 입력한다. 아직 전체 티칭과 피드백이 없으므로 현재 기본 파일에서는 실행이 차단된다. 기록만 복구할 때:

```bash
python3 manual_robot_test.py --run-dir /opt/lockerbot/transfer_runs/manual-fixed-test --retry-records
```

## 9. 종료

카메라는 창의 Close camera/X 또는 A에서 `Ctrl+C`. 로봇 시험은 완료 또는 실패 결과를 먼저 확인한다. 로봇의 즉시 정지가 필요하면 펜던트/비상정지를 사용한다. CLI `Ctrl+C`는 물리 정지 확인을 대신하지 않는다. C의 드라이버는 동작 종료 후 `Ctrl+C`하고, D에서 `exit`, 마지막 C에서 `exit`하면 임시 컨테이너가 제거된다. 호스트의 설정과 시험 기록은 남는다.

읽기 전용 `pose_probe`의 모니터링 수신은 실제 장비에서 검증했다. 카메라→BASE 추정 계산은 구현했지만 실측 외부 교정과 파지 프로필·실제 실행 연결은 아직 완료되지 않았다.
