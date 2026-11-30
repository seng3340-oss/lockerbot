# ROKEY 협동2

얼굴과 출입증을 확인하고, 개인 소지품을 보관하거나 음성 요청에 따라 돌려주는 협동로봇 프로젝트입니다.

그리퍼 연결·Docker 실행과 현재 가능한 범위는 [RG2 V2 그리퍼와 Docker 실행](#rg2-v2-그리퍼와-docker-실행)을 먼저 보세요.

- `ws_dsr/` — 두산 M0609 및 OnRobot RG2 장비 워크스페이스
- `ws_cobot2/` — 협동2 ROS 2 패키지를 개발할 워크스페이스
- `docs/` — 설계와 통신 규약
- `scripts/` — 장비 점검과 실행 스크립트
- `training/` — 데이터 수집, 학습, 평가 코드
- `models/` — 로컬 모델 가중치 배치 위치

## 빌드 순서

ROS 2 Jazzy 환경에서 `ws_dsr`을 먼저 빌드하고, 협동2 패키지가 추가되면 해당 환경을 불러온 뒤 `ws_cobot2`를 빌드합니다. 장비 워크스페이스의 구성은 [드라이버 README](ws_dsr/src/README.md)를 참고하세요.

## ROS 2 통신 인터페이스

`ws_cobot2/src/lockerbot_interfaces`에 메시지 타입 8종, 요청/응답 서비스 5종, Goal/Result/Feedback 액션 4종을 정의했습니다. 기본 토픽 연결은 표준 카메라 영상을 포함해 4개입니다. 태블릿·대화·작업관리·인식·로봇 실행·저장 연결을 위한 타입이며 실행 노드는 별도 구현 대상입니다.

이름과 주고받는 데이터는 [쉬운 인터페이스 요약](docs/ros_interfaces_summary.md), 엔드포인트, 필드 의미, 통신 방향, QoS, 저장 API 매핑과 단독 빌드 명령은 [ROS 2 인터페이스 상세 문서](docs/ros_interfaces.md)를 참고하세요. 이 타입 패키지는 장비 드라이버 없이 단독 빌드할 수 있습니다.

## 출입·물품 기록

`ws_cobot2/src/lockerbot_storage`는 ROS 없이 실행 가능한 Python 표준 `sqlite3` 저장 모듈입니다. 사용자·개별 물품 등록, 확정된 출입 이벤트, 물품별 보관·트레이 반환 결과 및 현재 상태·누적 이력을 관리합니다.

저장 API·상태 의미·팀 합의 사항·실행 명령은 [SQLite 기록 관리 문서](docs/sqlite_storage.md)를 참고하세요. 운영 DB는 명시적인 `Storage.initialize()` 호출로만 생성되며, 테스트와 예제는 임시 DB를 사용합니다.

## 외출·퇴근 소지품 반환과 수납 개발 코드

`return_selection_dev/`에 강승묵 담당의 외출·퇴근 반환 대상 선정, 서랍 수색, 소지품 파지·이동·복원 실행 기반을 추가했습니다. 기존 `ws_cobot2/`, `ws_dsr/`, 공용 ROS 타입과 저장 API는 그대로 사용합니다.

### 어떤 일을 하나요?

- **외출**: “차키 줘”처럼 요청한 본인 물품을 선정하며 출입증은 기본적으로 보관합니다.
- **퇴근**: 반환 대상 소지품과 출입증을 확인합니다. 출입증이 누락되면 성공으로 표시하지 않습니다.
- **서랍 수색**: 1·2층을 구분하고, 기본 영상 → 45도 → 60도 측면 관측을 먼저 확인합니다. 그래도 가려져 있으면 확인된 위쪽 물품을 임시 이동하고 대상을 찾은 뒤 원래 물품을 복원합니다.
- **반환·수납 실행 기반**: 최신 인식과 빈 적치 위치, 실제 좌표 변환·경로 검사를 확인한 뒤 파지 → 들어 올리기 → 이동 → 놓기 → 이탈 → 목적지 재인식 순서로 처리합니다.
- **실패 처리**: 이미 성공한 물품의 중복 반환을 막고, DB 저장 실패는 기록만 재시도합니다. 재시작 후 미확정 동작은 자동으로 다시 실행하지 않습니다.

### 로봇 없이 먼저 실행하기

저장소 최상위(`ws_cobot2/`, `ws_dsr/`, `return_selection_dev/`가 있는 위치)에서 실행합니다. Python 3.10 이상이 필요하며 아래 데모는 ROS 없이 동작합니다.

```bash
pwd -P
# 외출: 차키만 반환
python3 return_selection_dev/demo.py --config example_user_config.json --scenario key_only_out
# 퇴근: 차키와 출입증 반환
python3 return_selection_dev/demo.py --config example_user_config.json --scenario key_and_card_home
# 물품이 가려진 서랍 수색·임시 이동·복원
python3 return_selection_dev/drawer_demo.py --scenario occluded_key
# 일반 테스트
bash return_selection_dev/run_tests.sh
```

사용자·물품·실패 조건은 `demo_config.json`, `example_user_config.json`, `two_level_config.json`, `side_view_config.json`에서 바꿀 수 있습니다. 데모는 가짜 인식·가짜 실행부와 별도 테스트 DB를 사용합니다.

### 실제 로봇 연결 상태

M0609/RG2 서비스 호출 코드와 기존 `ExecuteRobotStep`/`ItemResult` 연결을 구현했지만 **기본 실행은 비활성이고 실제 티칭 좌표도 비어 있습니다.** 실제 장비는 이번 검증에서 움직이지 않았습니다. 좌표 입력 외에도 인증·최신 DB 상태·perception_node·TF/TCP 보정·빈 슬롯/적치 확인·직선 경로 충돌 검사·그리퍼 조건 연결과 실물 검증이 필요합니다. perception/STT/LLM 노드와 모델 학습 코드는 이 폴더에서 구현하거나 변경하지 않습니다.

| 문서 | 볼 내용 |
| --- | --- |
| [개발 코드 README](return_selection_dev/README.md) | 파일별 역할, 설정, 정상·누락·부분 실패 예시와 테스트 |
| [소지품 실행·인식 연결 안내](return_selection_dev/ITEM_TRANSFER_GUIDE.md) | 파지·이동·복원, perception 연결 함수, DB 기록과 재시작 복구 |
| [M0609/RG2 연결 안내](return_selection_dev/DOOSAN_DRIVER_GUIDE.md) | 실제 서비스 규격, 도달·파지 확인, 현장 장비 설정 |
| [고정 자세·서랍 연결 안내](return_selection_dev/ROBOT_CONNECTION_GUIDE.md) | 티칭 좌표와 서랍 개폐 실행 조건 |

ROS 2 Jazzy에서 `bash return_selection_dev/run_tests.sh --ros`를 실행하면 원본 인터페이스를 /tmp에 복사해 메시지 타입까지 검증합니다. 실제 로봇 드라이버는 시작하지 않습니다. 설정 검사 도구의 기본 `STATE_UNKNOWN`·종료 코드 1은 미입력·실행 비활성 상태를 정상 차단한 결과입니다.

## 메인 executor로 전체 작업 관리하기

외출·퇴근·수납의 순서와 실패 처리를 `MainExecutor` 한곳에서 관리하도록 정리했습니다. 메인이 “무엇을 어떤 순서로 할지” 정하고, 각 단계에서 기존 선정·관측 검사·서랍 개폐·물품 이동·결과 기록 함수를 호출합니다.

### 전체 구조와 파일 역할

```text
작업관리자가 전달한 요청 + 인증된 사용자 세션
  → MainExecutor.execute_full_task()
      ├─ execute_go_out()       외출
      ├─ execute_check_out()    퇴근
      └─ execute_store()        수납
  → 업무별 steps 목록 → 단계 함수(_do_*)
  → 기존 ItemTransferExecutor → 드라이버 호출·도달/파지/적치 확인
  → 물품별 결과 + 전체 작업 결과
```

| 파일 | 담당 역할 |
| --- | --- |
| [main_executor.py](return_selection_dev/lockerbot_return_selection/main_executor.py) | 전체 순서·조건 분기·현재 단계·복원 대기·성공/실패 관리 |
| [workflow_history.py](return_selection_dev/lockerbot_return_selection/workflow_history.py) | 전체 작업의 중단·재접수 이력 보존 |
| [main_executor_demo.py](return_selection_dev/main_executor_demo.py) | 가짜 인식·로봇 서비스·테스트 DB로 전체 흐름 실행 |
| [main_executor_demo.json](return_selection_dev/main_executor_demo.json) | 임시 사용자·물품·업무·가림·실패 조건 수정 |
| [개발 README](return_selection_dev/README.md) | 함수 연결표, 출력 항목, 업무별 예시와 직접 테스트 |
| [메인 executor 상세 안내](return_selection_dev/MAIN_EXECUTOR_GUIDE.md) | 단계별 동작·기존 실행부 연결·복구 범위·다음 수정 위치 |

### 외출·퇴근·수납은 어떻게 진행하나요?

- **외출**: 요청한 본인 물품 선정 → 해당 층 서랍 열기 → 탐색·반환 → 임시 이동 물품 복원 → 서랍 닫기. 출입증은 기본 보관합니다.
- **퇴근**: 같은 반환 흐름에 출입증 필수 확인을 적용합니다. 출입증이 누락되면 다른 물품이 반환되어도 전체 성공으로 표시하지 않습니다.
- **가림 처리**: 기본 → 45도 → 60도 관측을 먼저 확인합니다. 필요하면 확인된 위쪽 물품을 임시 이동하고 새 영상으로 다시 탐색합니다. 먼저 옮긴 물품은 원래 위치·자세로 역순 복원합니다.
- **수납**: 트레이 물품 확인 → 필요한 층 서랍 열기 → 열린 서랍의 빈 슬롯 확인·계획 → 물품/슬롯 재확인 → 수납 → 서랍 닫기입니다.

전체 순서를 바꾸려면 메인의 `execute_*`에 있는 `steps` 목록과 `_do_*` 단계 함수를 먼저 보면 됩니다. 실제 좌표 이동·그리퍼 제어·개별 동작 완료 확인은 기존 실행부가 담당합니다.

### 로봇 없이 확인하는 명령

저장소 최상위에서 실행합니다. 아래 명령은 가짜 환경만 생성하며 실제 장비에 연결하지 않습니다.

```bash
pwd -P
python3 return_selection_dev/main_executor_demo.py --scenario go_out
python3 return_selection_dev/main_executor_demo.py --scenario check_out
python3 return_selection_dev/main_executor_demo.py --scenario store_level2
python3 return_selection_dev/main_executor_demo.py --scenario occluded_return --replay
python3 return_selection_dev/main_executor_demo.py --scenario record_ack_lost --replay --retry-records
```

`report.stages`는 전체 단계, `report.actions`는 호출한 동작·물품·위치·관측 자세입니다. `completed_item_ids`와 `unresolved_item_ids`는 성공 확인/미완료 대상을 구분합니다. `pending_record_event_ids`는 DB 저장 확인이 필요한 결과이고, `replay_additional_motion_count`는 재시작 재접수 때 추가 이동이 있었는지 보여줍니다.

### 중복 방지와 복구

| 상황 | 처리 |
| --- | --- |
| 같은 작업 ID 재전송 | 보존한 결과만 반환하고 재이동·재기록하지 않음 |
| 같은 ID로 요청 내용 변경 | EVENT_CONFLICT로 거절 |
| 일부 일반 소지품 반환 성공 | 새 반환 요청에서 성공한 물품을 기존 선정 정책으로 제외 |
| 물품 반환 후 DB 저장 실패 | 이벤트 ID·결과·시각·이전 DB 버전을 보존해 기록만 재시도 |
| 중간 종료·파지/위치 불확실 | 전체 흐름을 자동 재실행하지 않고 새 작업 차단 |
| 임시 이동 물품 미복원 | 복원 대기를 보존하고 해당 층 서랍 닫기 차단 |

기록 복구가 끝나도 열린 서랍·미복원 물품이 남은 중단 작업을 자동 완료하거나 물리적으로 재개하지 않습니다.

현재 검증은 가짜 환경 기준입니다. 기존 `robot_executor_node`의 ExecuteRobotStep 서버는 한 단계 요청을 받아 같은 물품 실행부로 연결하며, 메인은 내부 전체 작업 클래스입니다. 실제 작업관리·perception·빈 슬롯·TF/TCP·경로 검사 연결과 현장 검증은 후속 통합 대상입니다. 모든 배포 실행 설정은 비활성이며 실제 로봇을 움직이지 않았습니다.



## RG2 V2 그리퍼와 Docker 실행

현재 **집기·놓기 연결 코드는 준비됐지만, 로봇을 연결하기만 하면 전체 작업이 자동 실행되는 단계는 아닙니다.** 기존 그리퍼 서비스를 재사용하며, 실제 로봇 설정과 인식·좌표 변환 연결은 현장에서 확인해야 합니다.

```text
소지품 실행부 → 기존 /onrobot/sendCommand → OnRobot 드라이버 → RG2 V2
소지품 실행부 ← 새 /onrobot/status ← 실제 폭·동작 중·파지 여부
```

| 지금 준비된 것 | 현장에서 남은 것 |
| --- | --- |
| 기존 그리퍼 서비스로 폭 명령 전송, 실제 파지·개방 완료 확인 | 기존 로봇/그리퍼 드라이버의 실제 연결 확인 |
| PyModbus 3.16.2 호환 수정, 상태 비트 해석 수정 | TCP·작업 범위·티칭 좌표와 속도 설정 |
| 파지 실패·상태 유실 시 후속 이동 차단 | 카메라 깊이 기반 집기 좌표, 카메라→로봇 좌표 변환과 경로 검사 연결 |
| Docker 개발 환경과 가짜 장치 통합 검증 | 물품별 파지 폭·힘, 목적지 물품 확인과 실물 시험 |

ROS 종료 시 남은 콜백과 worker가 끝난 뒤 객체를 정리하도록 보완했습니다. Docker 테스트는 백그라운드 스레드·미회수 Future 예외도 실패로 검사합니다.

배포 JSON은 기본 실행 비활성이며 실제 값은 비어 있습니다. 기본 `robot_executor_node`도 실제 인증·인식·TF·경로 연결 없이는 로봇을 움직이지 않습니다. Docker 이미지 실행만으로 장비가 동작하지 않습니다.

### Docker를 처음 사용하는 조원용

노트북에는 Modbus를 설치하지 않습니다. 아래 명령은 **저장소 최상위**에서 실행합니다. 기존 조원 이미지 `soeun0127/ros2-robot-dev:jazzy-rs`에 설치된 PyModbus 3.16.2를 사용합니다.

```bash
# 1. 우리 코드와 수정한 그리퍼 드라이버가 포함된 로컬 이미지 만들기
bash return_selection_dev/docker_project.sh build

# 2. 장비 연결 없이 이미지 안에서 가짜 장치·ROS 통신 테스트
bash return_selection_dev/docker_project.sh test

# 3. 이미 실행 중인 rs_dev에 준비한 코드를 복사하고 import 확인
bash return_selection_dev/docker_project.sh install-rs-dev

# 4. 코드와 ROS 환경이 준비된 rs_dev 터미널 열기
bash return_selection_dev/docker_project.sh shell
```

로컬 이미지 이름은 **`lockerbot-return-selection:jazzy-rs`**입니다. Docker Hub에는 게시하지 않습니다. `rs_dev`가 있어야 3~4번을 실행할 수 있습니다. 3번은 기존 `/opt/lockerbot`을 덮어쓰지 않고, 이미 있으면 중단합니다. 현재 컨테이너에는 이번 작업에서 반영합니다. 새 컨테이너를 만들었을 때만 다시 설치하세요.

`rs_dev`의 일반 터미널을 사용하는 경우 평소 로봇 워크스페이스를 source한 뒤 아래 명령으로 수정본을 불러옵니다.

```bash
source /opt/lockerbot/setup.bash
cd /opt/lockerbot/return_selection_dev
```

이 이미지는 소지품 실행부, 공용 ROS 타입과 수정한 OnRobot 그리퍼 드라이버를 포함합니다. 로봇팔의 실제 bringup은 기존 장비 워크스페이스를 사용합니다. 실행 중인 드라이버는 빌드/복사만으로 교체되지 않으므로 현장 재실행 시 수정본 환경을 불러와야 합니다.

상세 설정과 연결 위치는 [기존 그리퍼 연결 안내](return_selection_dev/EXISTING_GRIPPER_GUIDE.md)를 참고하세요. 직접 Modbus 연결은 [선택적 직접 연결 안내](return_selection_dev/MODBUS_GRIPPER_GUIDE.md)에 남겨 두었으며, 기본 ROS 드라이버와 동시에 사용하지 않습니다.
