# 다른 노트북에서 이어서 작업하기

대상은 Docker와 X11 데스크톱을 사용할 수 있는 Linux x86_64 노트북이다. ROS·PyModbus·PyTorch·카메라 라이브러리는 Docker 안에서 사용한다. 기존 노트북의 `~/ws_cobot_pjt` 설치 폴더를 복사할 필요가 없다.

## 1. Git에서 코드 받기

```bash
git clone --filter=blob:none --sparse --branch feat/rg2-v2-modbus-gripper https://github.com/seng3340-oss/lockerbot.git
cd lockerbot
git sparse-checkout set return_selection_dev ws_cobot2/src/lockerbot_interfaces ws_cobot2/src/lockerbot_storage ws_dsr/src/doosan-robot2/dsr_common2 ws_dsr/src/doosan-robot2/dsr_msgs2 ws_dsr/src/doosan-robot2/dsr_description2 ws_dsr/src/doosan-robot2/dsr_hardware2 ws_dsr/src/doosan-robot2/dsr_controller2 ws_dsr/src/onrobot-ros2/onrobot_rg_msgs ws_dsr/src/onrobot-ros2/onrobot_rg_control
cd return_selection_dev
```

필요한 소스 폴더만 받으므로 대용량 학습 데이터 전체를 내려받지 않는다. 명령은 위에서 아래로 한 줄씩 실행한다. 이미 clone한 저장소라면 변경 중인 파일을 보존하고 해당 PR 브랜치의 최신 커밋을 받는다.

## 2. Docker 이미지 준비

```bash
docker pull soeun0127/ros2-robot-dev:jazzy-rs
bash sessions.sh build
```

이 명령은 프로젝트 ROS overlay → 전체 두산 로봇 overlay → CPU CV 이미지 → 독립 카메라 창 이미지 순으로 만든다. 최초 빌드는 다운로드·컴파일 시간이 필요하다. 로봇 드라이버·카메라·그리퍼를 시작하지 않는다. 노트북에 ROS나 Modbus를 설치하지 않는다.

로봇 빌드는 패키지를 하나씩 처리하고 메시지와 컨트롤러를 별도 단계로 저장해 메모리 사용과 재빌드 부담을 줄였다. 메모리가 부족한 노트북에서는 위 빌드 명령 대신 `LOCKERBOT_BUILD_JOBS=1 bash sessions.sh build`를 사용한다. 재시도할 때도 같은 명령을 사용한다.

최종 로봇 이미지는 `lockerbot-robot-terminal:jazzy-rs`, 카메라 이미지는 `lockerbot-object-cv-window:cpu`다. 학습 가중치·샘플은 `cv_realsense_test/assets_manifest.json`에 고정한 Git 커밋과 해시로 내려받아 검증한다. 대용량 가중치를 중복 커밋하지 않는다. Docker Hub에 새 이미지를 게시한 것은 아니므로 새 노트북에서 위 빌드를 실행한다.

## 3. 현재 작업장의 교시값 가져오기

같은 로봇·TCP·카메라 장착·트레이·서랍 배치를 그대로 사용하는 경우:

```bash
bash sessions.sh init --profile station_profiles/m0609_rg2_20261130.json
bash sessions.sh check
```

현재 입력한 `park`, `transit`, `drawer_view` 값을 보존했다. 가져와도 새 시험 ID와 `setup` 상태로 시작하고, 실행 허용·파지 프리셋 확인·작업 범위는 다시 확인하게 한다. 이전 업무 완료 상태나 운영 DB를 가져와 재실행하지 않는다.

다른 장비·배치라면 프로필 없이 `bash sessions.sh init`을 사용하고 PC 드라이버를 끈 상태에서 `teach park`, `teach transit`, `teach drawer_view`로 실제 교시한다. `init`은 이미 있는 시험 폴더를 덮어쓰지 않는다.

`check`가 `ready=false`로 끝나는 것은 남은 설정을 표시한 것이다. 현재 트레이·서랍 CV 영역과 독립 카메라 기준점 검증은 아직 완료되지 않았다. 이 파일들은 새 노트북에서 현장 확인 후 준비해야 한다.

### 새 노트북의 장비 연결

같은 D435i의 USB와 로봇 장비망 LAN을 새 노트북에 연결한다. 카메라 브래킷·방향은 그대로 유지한다. 프로필의 로봇 IP는 `192.168.1.100`, 그리퍼 Compute Box IP는 `192.168.1.1`이다.

새 노트북의 **유선 IPv4·서브넷 설정도 장비와 통신할 수 있게** 맞춰야 한다. 기존 노트북의 유선 설정을 참고하되, 동시에 연결된 다른 장치와 IP를 중복 사용하지 않는다. 위 두 장비 주소를 노트북 주소로 입력하지 않는다. Git과 Docker 이미지를 받는 것만으로 유선 네트워크 설정이 복사되지는 않는다.

서랍 개폐 기준은 원본 ±155mm이며 추가 5mm 보정은 사용하지 않는다. 현재 연결 확인 순서는 [원본 기준 다음 단계](ORIGINAL_DRAWER_NEXT_STEPS.md)를 참고한다.

## 4. 터미널별 실행

각 터미널에서 `cd ~/lockerbot/return_selection_dev` 후 실행한다. clone 위치가 다르면 경로를 맞춘다.

| 터미널 | 명령 | 역할 |
|---|---|---|
| A | `bash sessions.sh driver` | 실제 로봇 연결·제어권·서보 초기화 |
| B | `bash sessions.sh watch` | 실제 TCP·플랜지 자세 수신 |
| C | `bash sessions.sh camera` | 별도 카메라 창·CV |
| D | `bash sessions.sh surface-drawer` 등 | 최초 영역·보정 설정 후 단계 실행 |
| E | `bash sessions.sh logs` | 한국어 실행 로그 |

B와 D의 장비 조회·실행 명령은 A의 동일 컨테이너 안에서 실행한다. 따라서 ROS 도메인·IPC·ROS 설치본이 서로 달라지는 것을 피한다. 초기화·교시값 입력은 네트워크 없는 별도 Docker에서 처리한다.

**펜던트 교시 중에는 A를 종료해야 한다.** 세부 교시, 영역 선택, 보정, 수납·반환 순서는 [단계별 실행 안내](STAGED_ROBOT_TEST_GUIDE.md)를 따른다. 물품 집기 좌표는 직접 기록하지 않고 매번 CV로 구한다. 서랍 개폐는 10초 이상 대기 후 작업자가 확인한다.

## 5. 현재 남아 있는 문제

- 글자 깨짐·카메라 실패는 `bash sessions.sh camera --display-check`, `bash sessions.sh diagnose`로 구분한다. 기존 한국어 글꼴은 Docker에 읽기 전용으로 연결하며 호스트에 패키지를 설치하지 않는다.
- 이전 노트북에서 `watch`의 `get_current_tcp` 서비스 대기·응답 시간 초과를 재현했다. A의 컨트롤러 활성화까지는 확인했다.
- 이번 이관에서 B/D를 A와 동일 컨테이너에서 실행하도록 통신 구조를 변경했다. **실장비 재검증은 남아 있으며 연결 오류가 해결됐다고 확정하지 않는다.**
- 실제 파지·수납·반환 성공, 제어기 FK·IK 사전 검사는 연결했다. 실제 로봇 성공과 전체 3차원 충돌 회피는 검증 완료로 표시하지 않는다. 표시된 경로는 현장에서 검토해야 한다.
- 현재 새 CV 경로는 차 키 한 개의 현장 시험이다. 운영 DB·음성·인증 전체 업무를 완료했다고 표시하지 않는다.

## 보존·제외한 자료

소스·Docker 빌드 파일·고정 모델 manifest·검사 코드·교시 프로필·검증 요약을 포함한다. 운영 DB, 실행 journal, 카메라 캡처, 임시 로그, 학습 가중치 중복본, 타 브랜치 비교용 복사본은 포함하지 않는다. `feat/safety-exception`은 병합하지 않았다.

## 최신 현장 입력

케이블 연결 이후의 기준 안내는 [현장 준비 순서](ORIGINAL_DRAWER_NEXT_STEPS.md)다. `bash sessions.sh ready`로 누락 항목 전체를 확인하고, `commission`으로 이동 없이 실제 TCP·FK/IK를 조회한다. 1층 서랍의 차 키 한 개 시험이며, 실측 파지 높이·그리퍼 축·작업 범위·카메라 영역/기준점이 필요하다. 기본 서랍 모드는 수동 10초 대기다. 원본 자동 모드를 선택하면 별도 CV 연결 경로까지 검토한다.
