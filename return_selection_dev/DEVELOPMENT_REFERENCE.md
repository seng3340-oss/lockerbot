> 기존 개발 상세 기록입니다. 현재 작업 시작점은 [README](README.md), 다른 노트북 이관은 [새 노트북 안내](NEW_LAPTOP_GUIDE.md), 최신 실기 순서는 [단계별 안내](STAGED_ROBOT_TEST_GUIDE.md)를 따르세요. 아래에는 이전 시험 방법과 누적 설계 설명이 함께 있습니다.

# 소지품 CV 수납·반환 개발과 단계별 시험

## 다른 노트북에서 시작하기

**현재 상태:** 코드·Docker 실행 경로는 준비했지만, `watch`의 `get_current_tcp` 조회 시간 초과 이후 실장비 재검증이 남아 있습니다. 실제 파지·수납 성공으로 표시하지 않습니다.

```bash
git clone --filter=blob:none --branch feat/rg2-v2-modbus-gripper https://github.com/seng3340-oss/lockerbot.git
cd lockerbot/return_selection_dev
docker pull soeun0127/ros2-robot-dev:jazzy-rs
bash sessions.sh build
bash sessions.sh init --profile station_profiles/m0609_rg2_20261130.json
bash sessions.sh check
```

- 기존 노트북의 ROS 설치 경로 없이 Docker 안에 전체 로봇 overlay를 빌드합니다.
- 같은 작업장이라면 현재 입력한 관측 자세 3개를 프로필로 가져올 수 있습니다. 실행 허용·작업 범위·보정은 다시 확인합니다.
- 물품 위치는 매번 CV로 구하고 서랍 개폐만 10초 대기 후 수동으로 진행합니다.
- 펜던트 교시는 PC 드라이버를 끈 상태에서 `teach`로 기록합니다.
- `check`의 `ready=false`는 남아 있는 영역·보정·설정을 표시한 것입니다.

필요한 폴더만 내려받는 빠른 방법은 [새 노트북 안내](NEW_LAPTOP_GUIDE.md), 터미널별 순서는 [단계별 실행 안내](STAGED_ROBOT_TEST_GUIDE.md)를 확인하세요.


## 단계별 Docker 현장 시험: 서랍은 작업자가 조작

현재 로컬 코드를 기준으로 `bash sessions.sh` 실행 도구를 추가했습니다. **최신 CV로 연결·인식 → 집기·수납 → 새로 인식해 반환 → 종료**를 각각 명령으로 실행합니다. 서랍 손잡이는 로봇이 조작하지 않고 대기 위치에서 최소 10초 기다린 뒤 작업자의 개폐 완료 입력을 받습니다. 실제 TCP 도달·파지 상태를 로그에 남기며 중단된 단계는 자동 재실행하지 않습니다.

조원 `soeun0127/ros2-robot-dev:jazzy-rs` 기반 로컬 이미지에서 실행하며 호스트에는 패키지를 설치하지 않습니다. 물품 집기·빈 적치 위치는 원본 물체 마스크·깊이와 실제 플랜지 자세로 매번 계산합니다. 처음에는 관측·중간 이동 자세 3개와 트레이·서랍의 작업 영역, 카메라→BASE 독립 기준점 검증을 준비합니다. 물품 위치를 직접 기록하지 않습니다. 현재 현장 기준점·작업 영역은 미입력이며 실물 성공은 미검증입니다. 터미널 A~E의 명령과 순서는 [단계별 실행 안내](STAGED_ROBOT_TEST_GUIDE.md)를 참고하세요. `feat/safety-exception`은 이번 경로에 합치지 않았습니다.

펜던트 교시는 **PC 드라이버를 종료한 상태**에서 진행합니다. `bash sessions.sh teach park` / `teach transit` / `teach drawer_view`가 묻는 여섯 값에 펜던트의 BASE·grip 작업 좌표(mm·ZYZ)를 입력합니다. 이 기록 기능은 네트워크 없는 Docker에서 실행하며 제어권 요청·장비 조회·이동을 하지 않습니다. 교시를 마친 뒤에만 `driver`를 시작합니다.

## 카메라 인식·물품 파지 검토 상태

기존 검토에서 픽셀/깊이 불일치·물체 영역의 구멍 손실·Docker 실행 코드 불일치를 수정했고, 이후 단계별 CV 실행 연결을 추가했습니다. 현재 실물 파지 성공 기록은 없고 작업 영역·독립 기준점 준비가 남아 있습니다. 이전 검토 당시의 문제와 근거는 [카메라 인식·파지 검토표](CV_GRASP_REVIEW.md), 현재 명령은 위 단계별 실행 안내를 참고하세요.

## 카드 홀더와 소지품 서랍 분리

출입증은 **2층 사물함 상단 카드 홀더**(`badge-slot:<ID>`), 소지품은 **1·2층 서랍 내부**(`drawer:main:level:1/2`)로 구분합니다. 카드만 반환할 때 서랍을 열지 않고, 퇴근 시에는 카드 반환 전용 어댑터와 소지품 반환 결과를 메인 executor가 통합합니다. 카드 수납은 별도 출근 담당 흐름으로 유지합니다.

잘못된 카드 서랍 위치와 미설정 홀더는 이동 전에 차단합니다. 기존 중복 반환 방지·재시작·기록만 복구 기능을 유지하며 기본 실행은 비활성입니다. 설정·담당 연결·가짜 검증 방법은 [카드 홀더 구분 안내](CARD_HOLDER_GUIDE.md)를 참고하세요.

## 첨부한 서랍 좌표로 160mm 개방과 수납점 준비

현재 서랍 기록을 분석해 **BASE X축 +160mm 열기·−160mm 닫기** 계획과 물품 수납점 계산을 추가했습니다. 닫기용 재파지·UP 목표는 원본 155mm 기록보다 +5mm 보정하며 컨트롤러 IK가 필요합니다. 카메라의 바닥 네 모서리 지정 도구와 기존 `STORE_ITEM`용 슬롯 변환도 포함합니다. 실제 바닥 위치와 파지 높이는 아직 미확인이므로 실행은 비활성입니다.

`bash docker_project.sh drawer-preview --level 1 --item car_key`로 장치 연결 없이 확인할 수 있습니다. 좌표 의미, 입력 방법과 실제 연결 범위는 [서랍 수납 가이드](DRAWER_STORAGE_GUIDE.md)를 참고하세요.

## 티칭한 물품 위치로 수동 실물 시험

STT·LLM·CV를 생략하고 사용자·물품 ID와 고정 집기 좌표를 `manual_test.json`에 넣어 기존 메인 executor를 호출할 수 있습니다. 물품 위치·빈 공간·반환 결과는 작업자가 실제로 확인해 입력하며, 기존 집기·놓기와 그리퍼 피드백 검사를 사용합니다. 별도 시험 DB·journal을 사용하고 기본 실행은 비활성입니다. `python3 manual_robot_test.py`는 연결 없는 사전 점검만 합니다.

실측값 입력, 시험 DB 생성, 현장 실행·복구 순서는 [수동 실물 시험 가이드](MANUAL_ROBOT_TEST_GUIDE.md)를 참고하세요. 수동 경로 검토는 작업자가 펜던트에서 경로를 검토하는 방식이며 자동 IK·충돌 검사를 구현한 것은 아닙니다.

## RG2 V2 그리퍼와 Docker 실행

같은 로봇·그리퍼·배선을 사용한다는 확인에 따라 **1차와 같은 DO2 열기·DO1 닫기·0.5초 펄스**를 기본 명령으로 사용합니다. 기존 ROS/Modbus 명령은 선택 모드로 남기고 DO 실패 시 자동 대체하지 않습니다.

```text
소지품 실행부 → 두산 제어박스 DO 출력 → 기존 그리퍼
소지품 실행부 ← 실제 폭·동작 중·파지 상태 피드백
```

DO는 장치에 미리 설정된 동작을 트리거하므로 물품별 폭·힘을 코드에서 자동으로 바꾸지 않습니다. 실제 프리셋을 확인하고, 요청한 목표와 다르면 이동 전에 차단합니다. DO 펄스 응답만으로 파지 성공을 처리하지 않습니다.

**연결만 하면 바로 전체 작업을 실행하는 단계는 아닙니다.** TCP·티칭 좌표·카메라→로봇 변환·경로·물품별 파지 조건·실제 피드백 연결과 현장 시험이 필요합니다. 실행 설정은 비활성이고 미확인 값은 비어 있습니다. 1차의 펜촉 TCP·케이크 좌표는 가져오지 않았습니다.

### Docker 실행

노트북에 Modbus를 설치하지 않습니다. 아래는 이 개발 폴더에서 실행합니다.

```bash
bash docker_project.sh build
bash docker_project.sh test
# 새 rs_dev에 처음 설치할 때만(기존 /opt/lockerbot은 덮어쓰지 않음)
bash docker_project.sh install-rs-dev
# 준비된 컨테이너의 코드 폴더에서 셸 열기
bash docker_project.sh shell
```

이 절의 프로젝트 이미지는 `lockerbot-return-selection:jazzy-rs`입니다. 조원 이미지의 PyModbus 3.16.2를 사용하며 Docker Hub에는 게시하지 않습니다. 최신 단계별 실행은 `bash sessions.sh build`로 로봇 드라이버까지 포함한 `lockerbot-robot-terminal:jazzy-rs`를 만들기 때문에 기존 노트북의 장비 워크스페이스가 필요하지 않습니다.

일반 rs_dev 터미널에서는 기존 로봇 환경을 source한 뒤 아래를 사용합니다.

```bash
source /opt/lockerbot/setup.bash
cd /opt/lockerbot/return_selection_dev
```

- [DO 그리퍼 연결·설정](EXISTING_GRIPPER_GUIDE.md)
- [1차 자료 활용·실물 설정과 시험 순서](FIRST_PROJECT_REUSE_GUIDE.md)
- [선택적 직접 Modbus 연결](MODBUS_GRIPPER_GUIDE.md)

실측 BASE 작업 좌표의 mm·ZYZ → m·쿼터니언 입력 도구는 `convert_taught_pose.py`입니다. 관절각·상대 좌표 입력은 거절하고 파일이나 로봇 설정을 바꾸지 않습니다. ROS 종료는 콜백 배출 → worker 종료 → 객체 해제 순서로 처리하며 테스트는 비동기 스레드/Future 예외도 실패로 검사합니다.

---

기존 ROS 그리퍼 경로로 `/onrobot/sendCommand`와 `/onrobot/status`도 선택할 수 있습니다. 현재 단계별 시험의 기본 명령은 DO1·DO2이며 실제 폭·파지 피드백은 Modbus로 읽습니다. 변경한 드라이버·Docker 빌드·연결 방법은 [EXISTING_GRIPPER_GUIDE.md](EXISTING_GRIPPER_GUIDE.md)를 참고하세요. 실제 장비 실행 설정은 계속 비활성입니다.

## 팀원용 빠른 안내

### 전체 작업을 한곳에서 보는 메인 executor

`lockerbot_return_selection/main_executor.py`의 `MainExecutor`에 외출·퇴근·수납 전체 순서를 묶었습니다. 1차 프로젝트처럼 단계 함수 목록을 순서대로 실행하고, 각 단계에서 기존 선정·관측·서랍/물품 실행·복원 함수를 호출합니다. 개별 동작의 중복 방지와 기록 복구는 기존 실행부를 사용하며, 메인 작업 중단 이력도 같은 journal에 보존합니다. 기본 메인 실행은 비활성이고 아래 CLI는 가짜 환경만 생성합니다.

```bash
python3 return_selection_dev/main_executor_demo.py --scenario go_out
python3 return_selection_dev/main_executor_demo.py --scenario check_out
python3 return_selection_dev/main_executor_demo.py --scenario store_level2
python3 return_selection_dev/main_executor_demo.py --scenario occluded_return --replay
```

전체 순서는 `execute_go_out()`·`execute_check_out()`·`execute_store()`, 가림 수색은 `_find_item()`, 실제 호출은 `_open_drawer()`·`_return_item()`·`_restore_item()` 등에 모여 있습니다. 기존 ROS 서버·데모는 유지합니다. 구조와 검토 방법, 복구 범위는 [MAIN_EXECUTOR_GUIDE.md](MAIN_EXECUTOR_GUIDE.md)를 참고하세요.

#### 메인 executor가 하는 일

예를 들어 사용자가 “외출할 거라 차키 줘”라고 요청하면, STT·LLM과 작업관리자가 해석·인증한 요청을 메인으로 전달합니다. 메인은 어느 함수를 어떤 순서로 실행할지 관리하고, 실제 이동·파지와 완료 확인은 기존 실행부에 맡깁니다.

```text
execute_full_task(요청, 인증된 세션)
  ├─ execute_go_out()       외출: 요청한 본인 소지품 반환
  ├─ execute_check_out()    퇴근: 소지품과 필수 출입증 확인
  └─ execute_store()        수납: 트레이 물품을 확인된 빈 서랍 슬롯에 보관

각 업무의 steps 목록
  → 단계 함수(_do_*)
  → 기존 선정·관측 검사·서랍/물품 실행 함수
  → 물품별 결과와 전체 결과 정리
```

**외출·퇴근 순서**는 인증·설정 확인 → DB 조회·반환 대상 선정 → 해당 층 서랍 열기 → 물품 탐색·반환 → 임시 이동 물품 복원 → 서랍 닫기입니다. 찾는 물품이 안 보이면 기본 → 45도 → 60도 관측을 먼저 하고, 필요한 경우 확인된 위쪽 물품을 옮겨 다시 관측합니다. 45도에서 찾으면 이후 수색은 생략합니다. 먼저 옮긴 물품은 역순으로 복원하며, 그 물품도 반환 대상이면 버퍼에서 반환하고 복원 대상에서 제외합니다.

**수납 순서**는 인증·설정 확인 → 트레이 물품 확인 → 필요한 층 서랍 열기 → 열린 서랍의 빈 슬롯 확인·수납 계획 → 물품과 슬롯 재확인·수납 → 서랍 닫기입니다. 서랍을 열기 전에 내부가 비어 있다고 추정하지 않습니다.

| 관리할 내용 | 먼저 볼 곳 | 기존 호출 대상 |
| --- | --- | --- |
| 업무 순서·현재 단계·실패 분기 | MainExecutor의 execute_* / _do_* | 각 단계 함수 |
| 반환 대상 선정 | _do_select_return_targets | select_from_storage |
| 수납 대상·슬롯 선정 | _do_plan_storage | plan_storage |
| 기본·측면 관측과 가림 수색 | _find_item / _scan | 인식 어댑터와 assess_detection |
| 서랍 개폐·관측 위치 이동 | _open_drawer / _close_drawer / _move_view | ItemTransferExecutor.execute_static |
| 반환·수납·임시 이동·복원 | _return_item / _store_item / _move_blocker / _restore_item | ItemTransferExecutor.execute |
| DB 기록만 재시도 | retry_records | 기존 ItemTransferExecutor.retry_records |

전체 순서를 바꾸려면 우선 메인의 `steps` 목록과 `_do_*`를 수정합니다. 좌표 이동·그리퍼 동작·이벤트 중복 방지·결과 기록 규칙은 해당 기존 실행부에서 관리합니다.

#### 실행 결과 읽기와 실패 시험

| 출력 항목 | 의미 |
| --- | --- |
| report.status | 물품 누락·기록 실패·복원 실패까지 포함한 전체 판정 |
| report.stages | 메인이 진행한 업무 단계 |
| report.actions | 호출한 동작, 물품, 위치, 관측 자세와 결과 |
| completed_item_ids / unresolved_item_ids | 성공 확인 대상 / 미완료 대상 |
| pending_record_event_ids | 아직 DB 저장 확인이 필요한 물품 결과 |
| open_drawer_locations / restore_required_item_ids | 닫기 확인·물품 복원 확인이 남은 대상 |

```bash
# 두 명령 모두 저장소 최상위에서 실행. 실제 로봇 연결 없음.
python3 return_selection_dev/main_executor_demo.py --scenario missing_card
python3 return_selection_dev/main_executor_demo.py --scenario record_ack_lost --replay --retry-records
# 전체 가짜 시나리오와 메인 흐름 테스트
python3 return_selection_dev/main_executor_demo.py --scenario all --replay --retry-records
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s return_selection_dev/tests -p test_main_executor.py -v
```

사용자·물품·실패 조건은 `main_executor_demo.json`에서 바꿉니다. `go_out`, `check_out`, `store_level2`, `side_view_45`, `occluded_return`, `missing_card`, `partial_failure`, `grip_failure`, `record_failure`, `record_ack_lost` 총 10개 예시가 있습니다.

같은 작업 ID 재접수는 기존 결과만 반환하고 추가 이동·기록을 하지 않습니다. 새 작업에서 이미 반환 성공한 일반 소지품은 기존 선정 정책으로 제외합니다. DB 저장 실패는 원본 결과만 다시 저장하며, 물품 위치가 불확실하거나 복원이 남으면 새 전체 작업을 차단합니다. **기록을 복구해도 열린 서랍이 남아 있는 중단 작업을 자동으로 완료 처리하거나 재개하지 않습니다.**

메인 executor는 내부 전체 흐름 클래스이고, `robot_executor_node`는 기존 ExecuteRobotStep 한 단계 요청 서버입니다. 실제 작업관리 노드와 메인의 전체 업무 연결, 조원 인식/빈 슬롯/TF/경로 검사 연결은 후속 통합 대상입니다. STT·LLM·perception_node를 이 코드에서 대신 구현하지 않습니다. 실제 장비 동작과 안전 취소 프로토콜도 별도 검증이 필요하며 현재 실행 설정은 비활성입니다.

메인 정리 당시 새 메인 테스트 29개를 포함한 전체 406개 테스트가 통과했습니다. 10개 가짜 CLI 시나리오의 재시작 재접수·기록 재시도에서도 추가 이동은 모두 0회였습니다. 이후 ROS 종료 경고의 원인을 재현하고 콜백 배출 → worker 종료 → 객체 해제 순서를 보완했습니다. 원인·종료 계약·추가 회귀 검증은 [ROS_SHUTDOWN_GUIDE.md](ROS_SHUTDOWN_GUIDE.md)를 참고하세요. 현재 --ros 테스트 실행기는 비동기 스레드/Future 예외도 실패로 처리합니다.

종료 수정 후 전체 실행에서는 416개 통과·실패 0건이며, 별도 Docker 전용 Modbus 테스트 22개는 의존성 미설치로 건너뛰었습니다. 종료 관련 ROS 회귀 검증은 모두 실행했고 객체 정리 경고·백그라운드 예외는 0건입니다. ROS 실행 노드 검증 5회 반복도 통과했습니다.

이 폴더는 **외출·퇴근 때 돌려줄 물품을 고르고, 1·2층 서랍에서 꺼내거나 수납하는 흐름**을 개발한 별도 Python 코드입니다. 기존 ROS 인터페이스와 SQLite 저장 API를 사용하며, 기존 인식/STT/LLM 노드는 유지하고, 그리퍼 연결에는 기존 장비 워크스페이스의 OnRobot 드라이버를 재사용·보완합니다.

저장소를 받은 팀원은 `lockerbot` 저장소 최상위에서 아래 명령을 실행하면 됩니다. Python 3.10 이상이 필요하고 일반 데모는 ROS 없이 실행됩니다.

```bash
# 현재 위치에 ws_cobot2/, ws_dsr/, return_selection_dev/가 있는지 먼저 확인
pwd -P
python3 return_selection_dev/demo.py --config example_user_config.json --scenario key_only_out
python3 return_selection_dev/demo.py --config example_user_config.json --scenario key_and_card_home
python3 return_selection_dev/drawer_demo.py --scenario occluded_key
bash return_selection_dev/run_tests.sh
```

| 상황 | 동작 예시 |
| --- | --- |
| 외출: “차키 줘” | 본인 차키만 선정하고 출입증은 보관 유지 |
| 퇴근: “나 퇴근할 거야” | 반환 대상 소지품과 출입증을 함께 확인; 출입증을 못 찾으면 성공 처리하지 않음 |
| 찾는 물품이 안 보임 | 기본 영상 → 45도 → 60도 측면 확인 → 필요한 경우 확인된 위쪽 물품을 임시 이동 → 다시 찾기 → 반환 → 먼저 옮긴 물품 복원 |
| 수납 | 트레이의 등록 물품과 실제로 비어 있다고 확인한 1·2층 슬롯을 연결 |
| 일부 반환/기록 실패 | 이미 성공한 물품은 중복 반환하지 않고 실패 종류에 맞춰 처리; DB 실패는 기록만 재시도 |

**데모는 항상 가짜 인식·가짜 실행부와 별도 테스트 DB를 사용합니다.** 실제 M0609/RG2 호출 코드도 포함하지만 기본 실행은 비활성이고 티칭 좌표는 비어 있습니다. 좌표를 넣는 것만으로 전체 로봇 동작이 완성되지는 않습니다.

| 먼저 볼 파일 | 담당 내용 |
| --- | --- |
| demo.py / example_user_config.json | 외출·퇴근, 정상/누락/부분 실패/기록 재시도 예시 |
| drawer_demo.py / two_level_config.json / side_view_config.json | 2층 구조, 측면 관측, 가림 물품 이동·복원 시뮬레이션 |
| store_preview.py / store_preview_config.json | 수납 대상과 빈 슬롯의 선정·준비 판정 |
| lockerbot_return_selection/selection.py / assessment.py | 반환 대상 선정과 선정·인식 통합 판정 |
| lockerbot_return_selection/item_transfer.py | 실제 실행용 파지·이동·복원 순서와 기존 ExecuteRobotStep 연결 |
| lockerbot_return_selection/transfer_journal.py | 중복 실행 방지, 미저장 결과와 임시 이동 원위치 보존 |
| robot_teaching.json / robot_connection.json / doosan_driver.json / item_transfer.json | 실물 설치·동작 설정; 배포값은 미입력·실행 비활성 |

perception_node 조원은 최신 개별 물품 인식과 자세를 기존 DetectItems 규격으로 전달하면 됩니다. 실제 연결 시 인증/DB 조회, 관측 시각의 TF·TCP 변환, 빈 적치 공간 확인, 직선 경로 충돌 검사, 적치 후 재인식을 함께 연결합니다. 공용 ROS 메시지 정의를 새로 만들지 않았습니다.

- [물품 파지·이동·복원 및 perception 연결](ITEM_TRANSFER_GUIDE.md)
- [M0609/RG2 서비스 연결과 완료 확인](DOOSAN_DRIVER_GUIDE.md)
- [고정 위치·서랍 동작 연결](ROBOT_CONNECTION_GUIDE.md)
- [ROS 실행 노드 연결·가짜 서비스 통합 검증](ROBOT_EXECUTOR_GUIDE.md)
- [Docker에서 RG2 Modbus 집기·개방 연결](MODBUS_GRIPPER_GUIDE.md)

RG2를 직접 Modbus/TCP로 제어하는 연결부와 Docker 개발 환경을 추가했습니다.
조원 이미지 `soeun0127/ros2-robot-dev:jazzy-rs`에 이미 설치된 PyModbus 3.16.2를 그대로 사용합니다. 노트북에는 설치하지 않습니다.
기존 실행부에 `gripper_controller`를 연결하면 팔은 기존 ROS 서비스, 그리퍼는 Modbus로 제어합니다.
`modbus_gripper.json`도 기본 실행 비활성이며 IP·unit ID·파지력·개방 폭 등 실제 값은 미입력입니다.
가짜 장치 통신 테스트와 실행 방법은 위 Modbus 안내에 정리했습니다.
최신 조원 이미지의 `rs_setup`에서 ROS와 Modbus를 포함한 전체 **438개 테스트가 모두 통과**했습니다(건너뜀 0개). 새 Modbus 검증 23개를 모두 실행했고, 노트북에는 PyModbus를 설치하지 않았습니다.

`robot_executor_node.py`에 기존 `/lockerbot/execute_robot_step` 액션 서버를 추가했습니다.
요청은 같은 `ItemTransferExecutor.execute_goal()`로 전달하며, 기본 기동은 실행 비활성이고
로봇·그리퍼 클라이언트를 만들지 않습니다. 실제 인증/인식/DB/TF 연결 방법은 팀 협의 후
연결할 함수로 남겼습니다. `bash run_tests.sh --ros`는 테스트 전용 액션 요청과 가짜 ROS
드라이버 서비스를 연결하여 결과·DB 저장·실패·중복·재시작 처리를 검증합니다.
동작 중 취소는 안전 정지/완료 확인 연결 전까지 거절하며 원래 목표의 최종 결과를 반환합니다.
고정 동작도 영속 기록을 사용하여 재시작 후 자동 중복 실행을 차단합니다.
실행 노드 추가 후 ROS 타입·가짜 ROS 서비스 통신을 포함한 전체 **377개 테스트가 통과**했습니다(건너뜀 없음). 실제 장비는 연결하지 않았습니다.

ROS 메시지 호환성까지 검사하려면 ROS 2 Jazzy 환경에서 `bash return_selection_dev/run_tests.sh --ros`를 실행합니다. 인터페이스 소스만 /tmp로 복사하여 빌드하고 가짜 서비스로 시험하며, 실제 로봇 드라이버는 실행하지 않습니다. `python3 return_selection_dev/check_item_transfer.py`의 기본 STATE_UNKNOWN·종료 코드 1은 비활성 상태를 정상 차단했다는 뜻입니다.

기준 저장소는 실행 파일의 위치로 확인합니다. 저장소 안의 `return_selection_dev/` 배치와, 기존 로컬 개발처럼 `lockerbot/` 옆에 두는 배치를 모두 지원합니다. 셸의 현재 디렉토리로 다른 프로젝트를 추정하지 않으며, 기준 경로가 없거나 두 개로 겹치면 중단합니다.

아래는 설정과 각 기능의 상세 설명입니다. 로컬 개발 경로를 사용한 예시는 자신의 저장 위치에 맞춰 읽으면 됩니다.

기존 `lockerbot`의 DB·ROS 규격을 참고하는 별도 구현입니다. 기존 실행 패키지와 인터페이스를 덮어쓰지 않고 별도 디렉토리에 추가합니다. 기본 데모·테스트 DB는 `TemporaryDirectory` 아래에 만들었다가 삭제합니다. 재시작 복구 모드에서는 지정한 테스트 폴더에 DB와 결과 JSON을 유지합니다. 사용자·물품·요청 조건은 `demo_config.json`에서 수정합니다.

반환 대상 선정·인식 확인에 더해 **선택적으로 임시 반환을 실행하고 실행부 소유의 임시 DB에 물품별 결과를 기록**합니다. 실제 로봇 명령과 출입 기록은 수행하지 않습니다. `pre_execution_status`는 선정·인식 판정, `overall_status`와 `overall_success`는 설정한 실행 단계까지 포함한 최종 시뮬레이션 판정입니다.

## 바로 실행

현재 작업 폴더에서:

```bash
pwd -P
python3 return_selection_dev/demo.py --scenario check_out
python3 return_selection_dev/demo.py --scenario all
bash return_selection_dev/run_tests.sh
```

위 명령의 작업 경로는 `~/lockerbot`입니다. 다른 위치에서는 `demo.py`의 절대 경로를 사용해도 됩니다. 기본 JSON과 기존 저장 패키지 위치는 **실행 중인 demo.py의 실제 위치 기준**으로 정해지며, 셸의 현재 경로와 무관합니다. 다른 프로젝트의 저장 모듈이 이미 로드되어 있으면 오류로 중단합니다. 출력의 `config_path`, `reference_path`로 읽은 위치를 확인할 수 있습니다.

ROS 설치·추가 pip 패키지 없이 Python 3.10 이상에서 기본 로직과 데모를 실행할 수 있습니다. 기존 `lockerbot/ws_cobot2/src/lockerbot_storage`는 현재 상대 위치에 있어야 합니다.

## 실제 티칭 좌표 설정

`robot_teaching.json`에 실물 설치 후 측정할 고정 위치를 분리했습니다. **배포 파일에는 기준 좌표계·TCP와 모든 실제 좌표가 null입니다.** 이 파일에 임시 예시 좌표를 채워 넣지 않았습니다. `check_teaching.py`는 파일 검사만 하며 ROS 클라이언트·로봇 드라이버를 생성하지 않습니다.

| 설정 영역 | 필요한 티칭 자세 |
| --- | --- |
| drawers → drawer:main:level:1 / :2 → handle | closed_approach, closed_grasp, open_grasp, open_approach |
| 각 층 → observation | 0(기본 시야), 45, 60 |
| stations → tray:1 | approach, place, retreat |
| stations → buffer:1 | approach, place, retreat |

총 20개 자세입니다. 손잡이의 closed_grasp는 닫힌 상태에서 잡는 TCP 자세, open_grasp는 열린 끝에서 손잡이를 잡고 있는 TCP 자세입니다. 양쪽 approach는 각 상태에서 접근·이탈할 위치입니다. 닫기 계획은 이 자세 순서의 역순으로 읽을 수 있습니다. 실제 그리퍼 개폐·당기기 경로·힘/속도·충돌 검사까지 자동으로 만들어 주는 기능은 아닙니다.

입력할 때는 실제 로봇의 `base_frame`과 `tcp_frame`을 지정합니다. 모든 고정 자세는 **그 base 좌표계에서 표현한 TCP 목표 자세**이며, 위치 단위는 m, 자세는 quaternion [x,y,z,w]입니다. 티칭 장치가 mm나 각도 형식으로 표시하면 해당 제조사 좌표·자세 규약에 맞춰 변환한 뒤 입력해야 합니다. 자동 단위 변환·자동 쿼터니언 보정·다른 층의 좌표 대체는 하지 않습니다.

현재 null인 자세 하나를 입력할 때의 구조는 다음과 같습니다. 아래 예시는 그대로 미티칭 상태이며 실물 좌표를 포함하지 않습니다.

```json
{
  "position": null,
  "orientation": null,
  "taught": false
}
```

실제로 티칭한 position 3개와 단위 quaternion 4개를 입력하고 그 값을 확인한 항목만 taught=true로 표시합니다. taught는 사용자가 티칭 출처를 확인했다는 표시이며, 소프트웨어가 실제 측정의 정확성이나 충돌 가능성을 검증했다는 뜻은 아닙니다. 관측 45/60은 자세 이름으로, quaternion 배열에 45나 60을 직접 입력하는 것이 아닙니다. 카메라가 로봇팔에 장착된 경우에는 그 시야를 만드는 TCP 위치·자세를 티칭하며 카메라와 TCP 사이 보정은 별도입니다.

```bash
cd ~/lockerbot/return_selection_dev
pwd -P
python3 check_teaching.py
python3 drawer_demo.py --scenario occluded_key --teaching-config robot_teaching.json
```

현재 첫 명령은 STATE_UNKNOWN, teaching_complete=false와 미완료 22항목(좌표 20개 + base/TCP)을 출력하고 종료 코드 1을 반환합니다. 이는 미티칭 상태를 의도대로 차단한 결과입니다. 둘째 명령도 첫 OPEN_DRAWER 이전에 차단합니다. 좌표가 없는 경우 0좌표·기본 자세·임시 데이터로 대체해 진행하지 않습니다. 설정 형식 오류·NaN/무한대·잘못된 quaternion·mock_/sim_/synthetic_ 좌표계도 거절합니다.

`lockerbot_return_selection/teaching.py`의 연결 지점은 다음과 같습니다.

- `load_teaching(path)`: 엄격한 JSON 검사와 불변 티칭 자료 생성.
- `require_return_workflow(...)`: 요청 층의 손잡이·기본/측면 관측·트레이·임시 적치 자세를 첫 동작 전에 일괄 검사.
- `drawer_poses(location, opening=True/False)`, `camera_pose(location, angle)`, `station_poses(location)`: 실제 실행부에 전달할 티칭 자세 조회. 누락 시 요청을 반환하지 않음.
- `dispatch(names, move_to_pose, validate_pose=...)`: 전체 설정의 티칭 완료와 목록 전체 좌표를 확인하고, 실행부의 validate_pose 검사도 모두 통과한 후에만 이동 함수 호출. 검사 연결이 없으면 완전한 좌표라도 차단. 부분 입력 또는 뒤 항목의 검사 실패 시 앞 항목도 호출하지 않음.
- `TaughtCameraInput`: 기존 SearchInput 형식 유지. 전체 티칭과 validate_pose 검사 연결이 없으면 카메라 이동 함수에 전달하지 않음.

카메라 named pose는 기존 `camera_main_level_1_view_0/45/60`, `camera_main_level_2_view_0/45/60` 이름과 일치합니다. 기존 ExecuteRobotStep의 MOVE_NAMED_POSE/OPEN_DRAWER/CLOSE_DRAWER 등의 공용 정의는 변경하지 않았습니다. 나중에 robot_executor가 이 설정 조회 결과를 실제 드라이버 명령으로 변환해야 합니다. 관측 만료·세션·TF·로봇 도달 범위와 경로 검사는 실행부에서 별도로 필요합니다.

`--teaching-config`를 생략한 기존 데모는 계속 임시 DB와 가상 로봇으로만 동작합니다. 설정 검사를 통과해도 데모가 실물 로봇 모드로 바뀌지는 않습니다. 티칭 연결부를 실제 드라이버에 연결하는 작업은 남아 있으며, 임시 반환 실행부와 실물 동작을 섞어 실제 성공으로 취급해서는 안 됩니다. 서랍 안의 이동 가능한 물품 좌표와 기존 store_preview의 임시 슬롯 좌표는 고정 티칭 위치로 자동 승격하지 않습니다.

## 로봇 실행 연결 검사

`robot_connection.json`에 실행 활성화와 실측 작업 범위를 분리했습니다. 기본값은 execution_enabled=false, 작업 범위 좌표=null, confirmed=false입니다. 기존 robot_teaching.json은 계속 실제 좌표가 없는 상태로 유지합니다.

```bash
python3 check_teaching.py
python3 check_robot_connection.py
```

두 도구는 로봇 드라이버·ROS 클라이언트를 생성하지 않는 검사 전용입니다. 현재 파일에서 STATE_UNKNOWN과 종료 코드 1은 미입력 상태의 정상적인 차단 결과입니다. 검사 설정을 모두 채워도 checker의 motion_allowed와 robot_motion_executed는 false이며 실물에 명령을 보내지 않습니다.

`lockerbot_return_selection/robot_connection.py`는 기존 ExecuteRobotStep.Goal을 받아 고정 위치 이동·서랍 개폐용 티칭 값을 실행부에 넘기는 연결 경계입니다. 전체 티칭 완료 → m 단위 작업 범위 → 실행 활성화·실행부 연결 → 기준 좌표계/TCP 일치 → 실행부의 모든 단계 TF/IK/경로/현재 상태 검사 순으로 확인합니다. 하나라도 실패하면 첫 실행 함수부터 차단합니다. 동일 단계 ID의 재전송은 같은 인스턴스에서 기존 결과를 반환하며, 동시 요청은 BUSY, 실행 실패·응답 유실·제한 시간 초과 후 새 동작은 보류합니다.

지원하는 고정 단계는 MOVE_NAMED_POSE, OPEN_DRAWER, CLOSE_DRAWER입니다. STORE_ITEM/RETURN_ITEM/TEMP_MOVE_ITEM/RESTORE_ITEM은 이 고정 연결부에서는 거절하며 아래의 별도 ItemTransferExecutor로 처리합니다. 연결 방법과 남은 실물 확인 절차는 ROBOT_CONNECTION_GUIDE.md에 정리했습니다.

## 소지품 파지·이동·복원 실행부

`lockerbot_return_selection/item_transfer.py`에 기존 ExecuteRobotStep의 STORE_ITEM·RETURN_ITEM·TEMP_MOVE_ITEM·RESTORE_ITEM을 처리하는 실행부를 추가했습니다. 최신 인식·인증·DB 버전·서랍 개방·빈 적치 위치·물품별 파지 조건·실제 TF와 경로 검사를 확인한 뒤, 접근 → 파지 확인 → 들기 → 이동 → 해제 → 이탈 → 목적지 재인식 순서로 진행합니다. 목적지에서 물품이 확인되어야 성공입니다.

`item_transfer.json`은 기본 execution_enabled=false이고 실제 접근 높이·허용 각도·적치 오차는 null입니다. 이전 티칭/연결/드라이버 JSON도 그대로 유지했습니다. 실제 로봇에는 접속하지 않았고 가짜 서비스와 /tmp 전용 DB로 검증했습니다.

`transfer_journal.py`에 동작 전 STARTED·확정 결과·임시 이동 원위치를 보존합니다. 재시작 후 같은 요청은 중복 실행하지 않고, DB 실패는 retry_records()로 원본 기록만 재시도합니다. 임시 이동/복원은 최종 STORE/RETURN 이벤트를 만들지 않습니다. 통합 execute_goal은 고정 단계도 전달하되 복원 대기 물품이 있는 층의 CLOSE_DRAWER와 미확정 상태의 새 동작을 차단합니다.

이전 물품 실행부 검증에서는 ROS 메시지 타입을 포함한 전체 **346개 테스트가 통과**했습니다. 당시 새 물품 실행부 테스트 42개는 정상 반환·2층 수납·임시 이동/복원, 파지 실패·유실·만료·적치 확인 실패, DB 응답 유실·기록만 재시도, 재시작 중복 방지, 복원 전 서랍 닫기 차단을 확인했으며 실제 ROS 노드나 로봇은 연결하지 않았습니다. 이후 추가한 실제 ROS 통신과 가짜 서비스 검증 범위는 [실행 노드 안내](ROBOT_EXECUTOR_GUIDE.md)에 정리했습니다.

```bash
python3 check_item_transfer.py
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s tests -p test_item_transfer.py -v
```

첫 명령의 STATE_UNKNOWN·종료 코드 1은 기본 비활성 상태를 정상 차단한 결과입니다. 파일별 역할, perception_node 연결 규약, DB/재시작 복구, 실물 통합에서 남은 작업은 [ITEM_TRANSFER_GUIDE.md](ITEM_TRANSFER_GUIDE.md)를 참고하세요. 이전 drawer_demo.py의 수색은 계속 시뮬레이션이며 실제 task manager/perception_node 연결은 별도입니다.

## 두산 M0609·RG2 실제 드라이버 어댑터

`doosan_driver.py`는 원본에 있는 두산/RG2 ROS 서비스 규격에 맞춘 실제 호출 로직입니다. ROS m/quaternion을 두산 mm/ZYZ 각도로 변환하고, 활성 TCP·로봇 상태·도달 위치·파지/개방 피드백을 확인합니다. `ros_driver_transport.py`는 이미 실행 중인 노드에 명시적으로 연결할 때만 서비스 클라이언트를 생성합니다. 임포트나 기본 생성으로 노드·드라이버·네트워크 연결을 만들지 않습니다.

새 `doosan_driver.json`은 enabled=false이며 실제 TCP 프리셋·이동 속도·허용 오차·그리퍼 피드백 핀은 비어 있습니다. 기존 robot_connection.json의 실행 비활성과 robot_teaching.json의 null 좌표도 유지합니다. 실제 연결에는 세 설정의 유효한 값과 실행 허용, 실제 TF/IK/경로 검사 함수, 호출자가 넘긴 실제 ROS 노드가 모두 필요합니다. 코드의 기본 allow_real_robot=false에서는 클라이언트 생성부터 차단합니다.

```bash
python3 check_doosan_driver.py
```

이 명령은 설정 검사만 합니다. 현재 STATE_UNKNOWN·종료 코드 1·service_clients_created=0·real_robot_connected=false·robot_motion_executed=false가 정상입니다. 설정을 채워 검사에 통과해도 실물 동작은 실행하지 않습니다. 구체적인 연결·완료 확인·그리퍼 규약·남은 현장 설정은 DOOSAN_DRIVER_GUIDE.md에 정리했습니다.

## 수납 준비 판정

`store_preview.py`와 `store_preview_config.json`은 특정 CV 모델·학습 클래스에 의존하지 않는 별도 수납 준비 단계입니다. 임시 트레이 관측과 빈 수납 위치를 받아 **본인 물품 확인 → 트레이 상태·집기 좌표 확인 → 1/2층의 확인된 빈 위치 배정 → 계획 출력**을 수행합니다. 이 단계는 실제 수납이나 STORE 결과 기록을 실행하지 않습니다.

```bash
cd ~/lockerbot/return_selection_dev
pwd -P
python3 store_preview.py --scenario store_two_levels
python3 store_preview.py --scenario store_same_level
python3 store_preview.py --scenario all
```

| 시나리오 | 확인 내용 | 예상 판정 |
| --- | --- | --- |
| store_two_levels | 차키 1층·지갑 2층 | OK, ready_for_execution=true |
| store_same_level | 두 물품을 같은 층의 서로 다른 위치에 배정 | OK, 서로 다른 slot_id |
| missing_tray_item | 트레이에서 지갑 미발견 | NOT_FOUND, 실행 계획 없음 |
| no_empty_slot | 빈 공간 확인이 된 위치 없음 | NOT_FOUND, 실행 계획 없음 |
| already_stored | 이미 보관된 물품을 재수납 요청 | STATE_UNKNOWN, 실행 계획 없음 |
| wrong_owner | 다른 사용자 물품 요청 | NOT_FOUND, 실행 계획 없음 |

새 설정 파일은 `users`, `items`, `slots`, `scenarios`로 구성합니다. `slots`에는 고유 slot_id, 명시적 층 위치, 임시 place_pose의 frame_id/position/단위 quaternion, verified_empty와 valid_for_seconds를 지정합니다. 동일 층에 여러 슬롯을 둘 수 있으며, 같은 슬롯이나 같은 좌표를 중복 배정하지 않습니다. `scenarios.preferred_levels`는 물품별 희망 층(1/2)입니다. 명시한 층의 자리를 먼저 배정하고, 층을 지정하지 않은 물품에는 남은 자리를 배정합니다. 지정한 층에 자리가 없으면 다른 층으로 자동 변경하지 않습니다.

`lockerbot_return_selection/store_planning.py`의 `plan_storage(storage, request, session, tray_batch, slots, now=..., preferred_levels=...)`가 준비 판정 연결 지점입니다. 개별 물품 ID가 확인된 등록 소지품만 다루며, ON_TRAY 상태와 요청 트레이 위치가 일치해야 합니다. 종류 이름만 있는 관측을 개인 물품 ID에 임의로 연결하지 않습니다. UNKNOWN·WITH_USER·STORED 상태, 출입증, 물리 위치/최종 기록 불일치, 원복 미완료는 확인 필요로 처리합니다. 출입증 수납과 미등록 물품 등록은 별도 흐름입니다.

빈 DB나 미검출을 빈 공간의 근거로 사용하지 않습니다. 현재 `verified_empty`는 JSON에서 제공하는 임시 확인값이며, 실제 연동에서는 유효한 빈 공간 확인 결과로 대체해야 합니다. 다른 물품이 있어도 검출되지 않았을 가능성을 이 코드가 판정해 주지는 않습니다. 이 단계의 슬롯 배정은 계획이며 예약·잠금이나 물리적 배치를 뜻하지 않습니다.

출력 `planning_status`와 `ready_for_execution`은 **계획 시각의 준비 판정**입니다. 문제가 하나라도 있으면 `planned_steps`를 비우고 실행을 보류합니다. 성공하면 기존 ROS 단계 이름 OPEN_DRAWER → STORE_ITEM → CLOSE_DRAWER에 맞는 계획과 집기/배치 자세·관측 유효 기한·원본 expected_updated_at을 출력합니다. 새 ROS 메시지나 노드는 만들지 않습니다. 이 내부 수납 요청 DTO를 실제 ExecuteTask/SCAN_TRAY에 연결하는 어댑터와 실행부는 아직 없습니다.

`physical_store_executed=false`, `db_changed=false`로 출력하며, 임시 DB 초기 자료 생성 이후 준비 판정 전후의 DB 파일 내용이 동일하고 물품/출입 이력이 생기지 않았는지 확인합니다. **준비 판정만 통과했다고 물품 상태를 STORED로 바꾸거나 성공 이력을 만들지 않습니다.** 실제 실행 직전에는 세션·DB 버전·빈 공간·관측 만료·TF·접근 가능성을 다시 확인하고, 실제 결과를 받은 뒤에 STORE 결과를 확정해야 합니다. 현재 카메라/그리퍼/수납 실행 및 수납 결과 저장·재시작 복구 기능은 이 새 준비 모듈에 포함하지 않았습니다.

## 1층·2층 서랍과 가림 해소

새 `drawer_demo.py`와 `two_level_config.json`에서 층별 위치와 가림 물품의 임시 이동·원복을 검증합니다. 아래 명령은 return_selection_dev 폴더에서 실행합니다.

```bash
pwd -P
python3 drawer_demo.py --scenario occluded_key
python3 drawer_demo.py --scenario all
```

기본 수색 순서는 **초기 관측 → 45도 측면 관측 → 60도 측면 관측 → 기본 관측 자세 복귀·재관측 → 가림 물품 이동 수색**입니다. 유효한 집기 자세로 대상을 찾으면 이후 측면 관측과 가림 물품 이동을 생략합니다. 대상이 아예 미발견인 경우와 현재 관측에서 `occluded=true`인 경우에 측면 관측을 먼저 시도합니다. 각 서랍의 측면 자세는 한 작업에서 한 번씩 확인하고, 이후 물품 이동마다 기본 시야로 재관측합니다. 목표가 처음부터 정상 관측되면 카메라를 추가로 움직이지 않습니다.

측면 관측 예시는 기존 JSON을 수정하지 않고 새 `side_view_config.json`에 분리했습니다.

```bash
python3 drawer_demo.py --config side_view_config.json --scenario side_45_found
python3 drawer_demo.py --config side_view_config.json --scenario side_60_found
python3 drawer_demo.py --config side_view_config.json --scenario side_views_fallback
python3 drawer_demo.py --config side_view_config.json --scenario all
```

`search`에서 다음 값을 변경할 수 있습니다.

```json
{
  "blockers": {"key-101": ["wallet-101"]},
  "view_angles_degrees": [45, 60],
  "side_visible_at_degrees": {"key-101": 45},
  "temporary_location": "buffer:1"
}
```

`side_visible_at_degrees`는 임시 데이터에서 해당 각도 이상이면 가려진 목표를 볼 수 있게 하는 설정입니다. 60으로 바꾸면 45도에서는 미발견, 60도에서 발견입니다. 해당 항목을 비우면 두 측면 관측 후에도 가려져 있어 기존 임시 이동 수색을 수행합니다. `missing_after_clear`에 지정한 물품은 측면·가림 해소 후에도 미발견입니다. `view_angles_degrees`는 45·60 중 중복 없는 비어 있지 않은 배열이며 `[60]`도 사용할 수 있습니다.

`fail_view_angles_degrees:[45]`는 측면 이동 실패, `[0]`은 기본 관측 자세 복구 실패를 시험합니다. 여기서 0은 기본 자세 식별값이며 서랍 층이 아닙니다. 이동·기본 자세 복구가 확인되지 않으면 물품 이동 수색을 진행하지 않습니다. `view_restore_required_locations`가 남으면 전체 성공과 서랍 닫기를 보류하고 같은 컨트롤러의 다음 수색도 차단합니다. 이미 반환한 물품의 DB 결과는 보존합니다.

현재 카메라 동작은 임시 입력의 `select_view(location_id, angle_degrees, *, now)`와 `MOVE_NAMED_POSE` 동작 로그로만 실행합니다. 실제 카메라나 로봇을 움직이지 않습니다. 미래 어댑터는 카메라 이동 완료를 확인한 뒤 새 관측을 제공해야 하며, `select_view`가 없는 연결에서는 물품 이동으로 건너뛰지 않고 STATE_UNKNOWN으로 보류합니다. 기존 perception_node·STT·LLM과 공용 ROS 정의는 변경하지 않습니다.

45도·60도는 미리 보정할 측면 **관측 위치·자세의 식별값**이며 로봇 관절 각도가 아닙니다. 실제 장비에서는 기준 각도, 카메라 장착 방식, 시선 위치 이동, 층별 가시 범위와 TF를 맞춰야 합니다. 기본 관측 위치 확인 후 작업을 시작하고, 영상을 회전하는 것으로 측면 관측을 대신하지 않습니다. 카메라 자세 상태는 이번 시뮬레이션의 실행 중에 관리하며, 재시작 기록 복구가 실제 카메라 자세까지 확인하거나 복원하는 기능은 없습니다.

기존 DB·ROS 타입을 바꾸지 않고 `ItemState.location`에 층을 명시합니다.

| 위치 문자열 | 의미 |
| --- | --- |
| drawer:main:level:1 | main 서랍의 1층 |
| drawer:main:level:2 | main 서랍의 2층 |
| tray:1 | 반환 트레이. 현재 서랍 층은 없음 |
| buffer:1 | 가림 물품을 놓는 임시 위치. 현재 서랍 층은 없음 |

기존 `drawer:2`는 서랍 식별자로 쓰였으므로 2층으로 자동 해석하지 않습니다. 층 정보가 필요하면 명시적인 새 위치 형식으로 설정합니다. 물품 존재 상태와 층은 구분하며, 위치 불명이면 서랍에 없다고 단정하지 않습니다.

서랍 시뮬레이션 DB에는 로컬 `drawer_physical_positions` 표를 추가합니다. `current_location`, 정수 `drawer_level`(1/2 또는 NULL), 원래 좌표, `needs_restore`를 저장합니다. 기존 `items`와 `item_events`는 최종 보관·반환 업무 기록이고, 새 표는 임시 이동 중의 현재 물리 위치입니다. 가림 물품을 임시로 옮겼다고 보관/반환 성공 이벤트를 만들지 않습니다.

예시 `occluded_key`는 2층 차키가 지갑에 가려진 상황입니다.

1. 2층 서랍 개방·초기 탐색: 차키가 가려져 있음을 확인.
2. 45도·60도 측면에서도 확인. 이 예시는 측면에서도 미발견이므로 기본 관측 자세 복귀 후 새로 관측.
3. 지갑의 원래 층·위치·자세를 보존하고 buffer:1로 임시 이동.
4. 가림 해소 후 새 관측으로 차키를 다시 찾음. 이전 집기 좌표 재사용 안 함.
5. 차키를 트레이로 반환하고 차키의 RETURN 결과만 기록.
6. 지갑을 같은 층의 원래 좌표·자세로 복구한 뒤 서랍 닫기.

가리는 물품이 여러 개면 **한 개 이동 → 서랍 전체 재관측 → 아직 못 찾으면 다음 후보 이동**을 반복합니다. 목표를 발견하면 추가 이동을 멈추고, 반환 뒤 임시 이동 물품을 역순으로 복원합니다. 후보 소진·인식 오류·제한 시간 초과 때도 이미 옮긴 물품은 원복하며, 동일 물품을 두 번 임시 이동하지 않습니다. 현재 시뮬레이션은 후보를 차례대로 임시 위치에 유지했다가 마지막에 역순으로 복원합니다. 후보마다 즉시 원복하는 방식은 아닙니다.

외출은 지정한 소지품을, 퇴근은 기존 선정 규칙에 따라 대상 소지품과 필수 출입증을 확인합니다. 퇴근 중 가리는 지갑도 반환 대상이면 임시 위치에서 다시 관측해 트레이로 반환하고 원래 서랍으로 되돌리지 않습니다. 반환 실패가 `FAILED_UNCHANGED`로 확정된 지갑은 원복합니다. 전체 대상의 유효한 관측이 확인된 후 반환을 시작하므로 출입증 미발견 때는 다른 물품도 반환하지 않고 임시 이동 물품만 원복합니다.

| 시나리오 | 검증 내용 | 결과 |
| --- | --- | --- |
| occluded_key | 2층 차키 탐색·지갑 임시 이동·차키 반환·지갑 정확한 원복 | OK |
| level1_unoccluded | 1층 책만 반환, 2층은 열지 않음 | OK |
| restore_failure | 차키 반환 성공 후 지갑 원복 실패 | PARTIAL_FAILURE, 전체 성공 false |
| target_still_missing | 가림 해소 후에도 차키 미발견 | NOT_FOUND, 지갑 원복, 반환 이벤트 없음 |
| temp_move_failure | 지갑 임시 이동 실패 | EXECUTION_FAILED, 대상 반환 없음 |
| repeated_search | 지갑을 옮겨도 미발견 → 새 관측 → 파우치 이동 → 발견 | OK, 측면·기본 자세 재관측 포함 관측 6회·이동 2회·원복 2회 |
| search_exhausted | 두 후보를 옮겨도 미발견 | NOT_FOUND, 모두 원복·반환 없음 |
| checkout_occluded | 출입증·책·차키·지갑·파우치 반환 | OK, 각 1회 반환·반환 대상은 원복 제외 |
| checkout_missing_badge | 가림 해소 후에도 출입증 미발견 | PARTIAL_FAILURE, 전체 성공 false·반환 없음·원복 수행 |

출력의 `steps`로 동작 순서를, `positions_before`/`positions_after`로 층·현재 위치·원래 좌표 복구를 확인합니다. 원복 실패한 지갑은 실제로 buffer:1에 남고 `drawer_level=NULL`, `in_drawer=false`, `needs_restore=1`입니다. `restore_location`은 원래 2층 보관 위치이며 현재 위치가 아닙니다. 위치가 불명확하면 in_drawer는 null입니다. 복구가 남아 있으면 전체 성공과 서랍 닫기를 생략하고 다음 수색을 보류합니다. 선택 어댑터도 임시 이동 중이거나 현재 위치와 최종 기록이 다른 물품을 UNKNOWN으로 취급해 새 반환을 막습니다.

반환 결과의 `SUCCESS`와 그 결과를 DB에 저장했는지는 구분합니다. 위치 표 저장에 실패해도 이미 반환한 물품을 원복하거나 다시 반환하지 않습니다. `position_record_pending_item_ids`는 **반환은 완료됐으나 위치 기록만 미완료인 물품**, `restore_required_item_ids`는 **실제 원복 확인이 필요한 물품**입니다. 위치 기록 실패 때 `positions_after`의 저장값은 이전 위치일 수 있으므로 현재 실물 위치로 단정하지 않습니다. 이때는 같은 실행부의 `retry_records` 또는 유지한 실행 폴더의 `recover_records.py`로 원본 결과와 위치 기록을 복구합니다. 미저장 결과가 남아 있으면 새 수색·같은 물품의 새 반환을 차단합니다.

실패가 발생하면 다음 기준으로 처리합니다.

| 출력/상황 | 처리 |
| --- | --- |
| NOT_FOUND / 출입증 누락 | 전체 성공 false. 임시 이동 물품 원복 후 인식 입력·대상 ID·서랍 층 확인 |
| POSE_INVALID / 오래된 관측 | 집기 실행 중단. 새 관측과 유효한 자세를 받은 뒤 새 요청으로 확인 |
| TIMEOUT / 인식 연결 끊김 | 후속 반환 중단, 이미 옮긴 물품 원복. 연결과 timeout 설정 확인 |
| position_record_pending_item_ids 존재 | 이미 반환된 물품을 옮기지 않고 기록만 재시도 |
| restore_required_item_ids 존재 | 전체 성공·서랍 닫기·다음 수색 보류. 물리 위치와 원복 상태 확인 |
| view_restore_required_locations 존재 | 기본 카메라 관측 자세 복구·확인 필요. 기록 재시도로 카메라 복구가 완료되지는 않음 |
| UNKNOWN / 반환 결과 불확실 | 자동 재반환·자동 원복을 진행하지 않고 실제 상태 확인 |
| 다른 사용자 물품을 후보로 지정 | 조회 결과에서 제외하며 이동 전에 거절 |

재현 가능한 실패 검증은 `PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s tests -p test_drawer_search.py -v`로 실행합니다. 위치 저장을 연속 두 번 실패시키는 테스트, 저장 실패 후 새 작업이 들어오는 테스트, 별도 프로세스에서 기록을 반복 복구하는 테스트가 포함되어 있습니다. 인식 연결 끊김 테스트는 예외가 호출자에게 전달되는 것과 그 전에 원복되는 것을 확인하며, 실제 ROS 연결 재시도를 구현한 것은 아닙니다.

기록 복구는 기존과 같이 지원합니다. 예를 들어 `--recovery-dir recovery_runs/drawer_test`로 실행한 뒤 원복 미완료 상태에서 기록만 복구하면 `recover_records.py`는 `restore_required_item_ids`를 표시하고 STATE_UNKNOWN으로 유지합니다. 물품을 자동으로 옮기거나 복구하지 않습니다.

JSON의 `search.blockers`는 현재 임시 인식 입력의 후보 순서입니다. 예: `{"key-101":["wallet-101","cover-101"]}`. 이 예시는 두 후보를 옮긴 뒤 목표가 보이게 설정합니다. `missing_after_clear:["key-101"]`를 추가하면 모두 이동해도 미발견입니다. DB 추정 좌표만으로는 집지 않으며, 이번 수색에서 유효한 비가림 집기 자세가 확인된 후보만 이동합니다. 임시 이동 직전 관측한 원래 좌표·자세를 복원용으로 저장합니다. 현재 예시는 소유자와 ID가 확인된 같은 층의 물품만 이동합니다.

### 조원 간 연결 범위

| 담당 | 이 구현과의 연결 |
| --- | --- |
| STT·LLM 담당 | 음성을 변환·해석해 ExecuteTask 규격의 GO_OUT/CHECK_OUT과 include/exclude ID 등을 전달. 사용자 신원은 인증 세션에서 받음 |
| perception_node 담당 | DetectionBatch로 목표 관측을 전달하고, 별도 어댑터에서 현재 보이는 상단 물품 후보와 집기 자세를 연결 |
| 이 로컬 구현 | 대상 선정·1/2층 선택·반복 수색 순서·임시 이동/반환/원복 시뮬레이션·결과 기록과 기록 복구 |

`search_input.py`의 `SearchInput.scan(plan, positions, *, now, moved_item_ids)`가 인식 연결 지점입니다. `positions`는 DB 기반 수색 힌트이며 실제 관측을 대신하지 않습니다. 반환하는 `SearchScan.detections`는 위치별 `(DetectionQuery, DetectionBatch)` 목록, `SearchScan.candidates`는 `(찾는 물품 ID, 서랍 위치, 현재 상단 물품 Observation)`입니다. 매 호출은 전체 서랍과 반환 대상이 놓인 임시 위치를 다시 확인해야 합니다. 기존 `ros_adapter.py`의 DetectItems 변환을 재사용할 수 있습니다.

```python
controller = DrawerSearch(executor, session.user_id, search_input=adapter,
                          clock=lambda: datetime.now(timezone.utc))
report = controller.run(plan, {}, now=datetime.now(timezone.utc))
```

현재 기본 입력은 `MockSearchInput`이며, `adapter`는 조원 결과를 위 구조로 변환하는 연결부를 뜻합니다. 실제 대기 시간이 있는 어댑터는 clock을 연결하고 ROS 요청 자체에도 timeout을 설정해야 합니다. 관측 시각은 해당 수색 시작 이후이고 응답 확인 시각 이하여야 합니다. 이 코드는 perception_node·STT·LLM 노드나 공용 ROS msg/action 정의를 추가·변경하지 않습니다.

기존 `DetectedItem.occluded`만으로는 **무엇이 무엇을 가리는지 또는 다음 수색 후보인지** 알 수 없습니다. 후보 전달 방식은 CV 담당과 합의해 어댑터로 연결해야 하며, JSON을 실제 인식 데이터로 자동 변환하는 기능은 없습니다. 로봇 단계 이름 OPEN_DRAWER/CLOSE_DRAWER/RETURN_ITEM/TEMP_MOVE_ITEM/RESTORE_ITEM은 기존 규격을 재사용합니다. 실제 로봇 실행 연결·층별 서랍 좌표·TF·임시 적치 공간·파지와 충돌 검증은 별도 통합 작업입니다. 수납 시 실제 STORE_ITEM을 실행하는 기능도 이번 반복 수색 변경의 범위에는 포함하지 않았습니다.

서랍 수색 데모는 한 번의 수색·반환·원복과 결과 저장 복구를 다룹니다. 물품 반환 재시도 설정은 기존 demo.py에서 별도로 검증하며, 새 수색 데모에서는 해당 설정을 무시하지 않고 거절합니다. `search`가 포함된 JSON을 기존 demo.py로 실행해 가림 단계를 건너뛰는 것도 거절합니다.

## JSON을 직접 바꿔 테스트하기

`demo_config.json`은 `users`(등록 사용자), `items`(공통 물품), `scenarios`(외출·퇴근 조건)로 구성합니다. `demo.py` 안에 테스트 이름이나 물품 목록을 추가할 필요가 없습니다. JSON 수정 후 다시 실행하면 반영되며, 매번 새 임시 DB를 사용합니다.

직접 수정할 때는 먼저 구현 폴더로 이동하고 경로를 확인합니다. 이 절의 명령은 이 폴더 기준입니다.

```bash
cd -- ~/lockerbot/return_selection_dev
pwd -P
python3 demo.py --list
python3 demo.py --scenario go_out
python3 demo.py --scenario check_out
```

별도 설정 파일을 사용하려면 `demo_config.json`을 복사해 수정하거나 아래 최소 예시를 `my_test.json`으로 저장합니다.

```json
{
  "schema_version": 1,
  "default_scenario": "my_out",
  "users": [
    {"user_id": "employee-001", "name": "강승묵"}
  ],
  "items": [
    {
      "item_id": "badge-001",
      "owner_id": "employee-001",
      "name": "출입증",
      "kind": "ACCESS_CARD",
      "status": "STORED",
      "location": "badge-slot:001"
    },
    {
      "item_id": "key-001",
      "owner_id": "employee-001",
      "name": "차키",
      "kind": "BELONGING",
      "status": "STORED",
      "location": "drawer:1"
    }
  ],
  "scenarios": {
    "my_out": {
      "user_id": "employee-001",
      "task_type": "GO_OUT",
      "return_access_card": false,
      "include_item_ids": ["key-001"],
      "exclude_item_ids": [],
      "mock_detection": {"missing_item_ids": [], "failure_code": null}
    },
    "my_home": {
      "user_id": "employee-001",
      "task_type": "CHECK_OUT",
      "return_access_card": false
    }
  }
}
```

```bash
python3 demo.py --config my_test.json --scenario my_out
python3 demo.py --config my_test.json --scenario my_home
python3 demo.py --config my_test.json --scenario all
```

`--config`의 상대 경로는 항상 **demo.py가 있는 폴더 기준**입니다. 절대 경로도 지원합니다. `--scenario`를 생략하면 JSON의 `default_scenario`를 실행합니다. `--list`는 설정 경로와 사용 가능한 시나리오 이름을 보여줍니다. JSON에는 주석을 넣지 않고 `true`, `false`, `null`을 사용합니다.

| 바꾸는 항목 | 의미 |
| --- | --- |
| `users[].user_id`, `name` | 임시 사용자 ID와 이름. 여러 사용자 등록 가능 |
| `items[].owner_id` | 해당 물품의 소유자. users에 있는 ID여야 함 |
| `items[].item_id`, `name` | 개별 물품 ID와 이름. 같은 이름도 ID가 다르면 별도 물품 |
| `kind` | 일반 소지품 `BELONGING`, 출입증 `ACCESS_CARD` |
| `status`, `location` | `STORED`는 보관 위치 지정. `UNKNOWN`은 위치를 `null`로 지정 |
| `scenarios.<이름>.user_id` | 이번에 요청하는 사용자. users에 등록되어 있어야 함 |
| `task_type` | 외출 `GO_OUT`, 퇴근 `CHECK_OUT` |
| `include_item_ids` | 반환할 소지품 ID. `[]` 또는 생략이면 전체 대상 |
| `exclude_item_ids` | 이번에 반환하지 않을 소지품 ID |
| `return_access_card` | 외출 때 출입증 반환 선택. 퇴근은 false여도 필수 포함 |
| `timeout_seconds` | 탐색 요청에 전달할 제한 시간. 기본 30초 |
| `session.verified`, `expires_in_seconds` | 테스트 인증 여부·남은 세션 시간. 기본 true·300초. 0초는 만료 테스트 |
| `mock_detection.missing_item_ids` | 임시 관측에서 찾지 못한 것으로 처리할 반환 대상 ID |
| `mock_detection.failure_code` | 전체 인식 실패 예: `"TIMEOUT"`. 정상은 `null` 또는 생략 |
| `inventory_item_ids` | 이 시나리오에서 DB에 등록할 공통 물품 ID. 생략하면 공통 items 전부, `[]`면 없음 |
| `additional_items` | 이 시나리오에만 추가 등록할 물품. 공통 items와 같은 필드 사용 |
| `mock_execution.enabled` | 임시 반환 실행 여부. 생략하면 false |
| `mock_execution.target_location` | 임시 반환 트레이 ID. 기본 tray:1 |
| `mock_execution.outcomes` | 물품 ID별 임시 실행 결과·사유. 지정하지 않은 반환 대상은 SUCCESS |
| `mock_execution.retries` | 같은 임시 DB에서 순서대로 실행할 실패 물품 재시도 설정. 기본 [] |
| `mock_execution.record_failures` | 물품 ID별 저장 전 오류·저장 후 응답 유실을 넣을 횟수 |
| `mock_execution.record_retries` | 최초 반환 결과의 DB 기록만 다시 시도할 요청 목록 |

`inventory_item_ids`는 **처음 보관 목록에 무엇이 있는지**, `include_item_ids`는 **그중 무엇을 반환할지**를 정합니다. 공통 items에 새 물품을 추가하면 inventory_item_ids를 생략한 시나리오에 자동 반영됩니다. ID를 변경·삭제하면 시나리오의 관련 ID 참조도 함께 수정하세요. 누락 인식 ID는 실제 반환 대상으로 선정된 ID여야 합니다. 전체 인식 실패와 개별 누락은 동시에 설정하지 않습니다.

잘못된 JSON, 중복 ID, 필드 이름 오타, 없는 사용자, 잘못된 상태·위치는 필드 경로를 포함한 오류로 표시합니다. 예를 들어 문자열 `"false"` 대신 JSON 불리언 `false`를 사용해야 합니다.

아래는 기본 제공 JSON의 시나리오 목록입니다.

| `--scenario` | 확인하는 상황 |
| --- | --- |
| `go_out` | 소지품 반환, 출입증 보관 유지 |
| `go_out_with_card` | 외출하면서 출입증도 반환 |
| `selected_items` | 차키만 선택, 지갑 제외 |
| `check_out` | 출입증 필수 + 보관 소지품 반환 |
| `no_items` | 외출, 등록된 물품 없음 → 인식 요청 생략 |
| `card_only` | 퇴근, 출입증만 있음 → 소지품 단계 생략 |
| `missing_card` | 퇴근, 출입증 미등록 → 전체 선정 성공으로 처리하지 않음 |
| `unknown_item` | 위치 불명 소지품 → 확인 필요, 마지막 위치로 집기 금지 |
| `missing_detection` | DB에는 있으나 임시 영상 결과에는 일부 물품 누락 |
| `cv_timeout` | 인식 시간 초과 → 물품 없음으로 처리하지 않음 |

출력에는 반환 대상, 원래 보관 위치, `expected_updated_at`으로 사용할 원본 시각, 제외 사유, 확인 필요 항목, 위치별 임시 인식 결과가 포함됩니다. `db_unchanged`는 이력까지 포함한 DB 변경 여부이며, 임시 반환을 실행해 기록하면 false입니다. 실제 장비 동작 여부인 `physical_return_executed`는 항상 false입니다.

## 선정·인식 통합 판정

`assessment.py`의 `combine_results(plan, detection_results)`가 선정 결과와 위치별 인식 검사 결과를 합칩니다. **선정에 확인 필요 항목이 없고, 모든 반환 대상의 유효한 인식 결과가 있어야** `overall_success=true`입니다. 어느 위치의 응답이 빠져도 성공으로 간주하지 않습니다.

| 출력 | 의미 |
| --- | --- |
| `overall_scope` | 실행 비활성 시 SELECTION_AND_PERCEPTION, 활성 시 SELECTION_PERCEPTION_AND_SIMULATED_RETURN |
| `overall_status` | 설정한 단계까지 합친 상태 코드 이름 |
| `overall_success` | 설정한 단계를 모두 통과했는지 여부 |
| `overall_message` | 통합 판정 설명. 필수 출입증 미확인 시 퇴근 준비 확인 실패 표시 |
| `recognized_item_ids` | 유효한 관측을 확인한 물품 ID. 반환 완료 물품이라는 뜻은 아님 |
| `unresolved_item_ids` | 현재 판정 범위에서 미완료인 물품 ID. 임시 실행 활성 시 반환을 시도하지 못한 대상도 포함 |
| `overall_issues` | 선정 문제와 인식 문제를 합친 목록 |

`unresolved_item_ids=[]`만으로 성공을 판단하지 않습니다. 출입증 등록 정보 자체가 없거나 인식 서버의 전체 실패 사유가 있는 경우, 특정 물품 ID 없이도 실패할 수 있습니다. 판정은 `overall_success`와 `overall_status`를 확인합니다.

`example_user_config.json`의 상황들을 한 번에 비교할 수 있습니다. 아래 명령은 구현 폴더 기준입니다. 아래 표는 `pre_execution_status`, `pre_execution_unresolved_item_ids`로 출력하는 실행 전 선정·인식 판정입니다.

```bash
python3 demo.py --config example_user_config.json --scenario all
```

| 시나리오 | 선정 | 실행 전 판정 | `pre_execution_success` | 인식 미확인 물품 |
| --- | --- | --- | --- | --- |
| `key_only_out` | OK | OK | true | 없음 |
| `key_and_card_home` | OK | OK | true | 없음 |
| `key_missing_out` | OK | NOT_FOUND | false | key-101 |
| `card_missing_home` | OK | PARTIAL_FAILURE | false | badge-101 |

일부 물품은 확인했지만 다른 필수 대상이나 선정 문제가 남으면 `PARTIAL_FAILURE`입니다. 차키를 확인했더라도 퇴근 필수 출입증을 찾지 못하면 성공으로 표시하지 않습니다. 모든 대상이 누락되면 `NOT_FOUND`, 전부 시간 초과면 `TIMEOUT`으로 표시합니다. 대상이 없는 정상 외출은 OK이며, 필수 출입증 정보가 없는 퇴근은 실패입니다.

실행 전 판정만으로 실제 물품 반환이나 퇴근 업무 완료를 뜻하지 않습니다. 업무 검사 실패도 유효한 데모 결과이므로 JSON으로 출력하며, CLI 종료 코드 대신 `overall_success`로 판정을 확인합니다.

## 임시 반환 실행과 물품별 기록

`simulation.py`의 `SimulatedReturnExecutor`는 기본 모드에서 새 TemporaryDirectory와 DB를 생성하고 닫을 때 삭제합니다. 복구 모드는 새 테스트 폴더를 생성해 DB와 결과를 유지합니다. 기존 DB 경로를 인자로 받지 않으며, 생성한 DB 외의 경로로 바뀌면 실행을 거부합니다. `demo_config.json`의 기존 10개 시나리오는 실행 비활성 상태로 유지하고, `example_user_config.json`의 시나리오들은 실행을 활성화했습니다.

실행은 다음 순서입니다.

1. 선정·인식 통합 판정을 다시 계산합니다. 실패하면 모든 임시 반환·결과 기록을 생략합니다.
2. 실제 실행 시각 기준 관측 유효 기한과 DB의 상태·위치·updated_at을 다시 검사합니다.
3. 물품별 임시 결과를 생성하고 기존 `Storage.record_item_result(action="RETURN", ...)`로 각각 기록합니다.
4. 개별 결과와 저장 성공 여부를 종합해 최종 시뮬레이션 판정을 출력합니다.

| 임시 결과 | DB 현재 상태 | 기록·후속 처리 |
| --- | --- | --- |
| SUCCESS | ON_TRAY, 지정한 트레이 위치 | 반환 성공 이력 추가. 사용자 수령을 뜻하지 않음 |
| FAILED_UNCHANGED | 상태·위치·updated_at 유지 | 미이동 확인 실패 이력 추가. 다음 물품 처리 계속 |
| UNKNOWN | UNKNOWN, 현재 위치 NULL | 마지막 확인 정보 보존·불명 이력 추가. 이후 물품 처리 보류 |

실패·불명 결과에는 `reason`이 필요합니다. 물품별 기록은 독립적이므로 일부 실패가 앞선 성공을 취소하지 않습니다. 기록 자체가 실패하면 해당 물품의 `record_success=false`와 저장 오류를 보고하고 이후 동작을 보류합니다. 같은 작업 ID·같은 입력을 다시 호출하면 기존 결과를 반환하여 임시 동작과 이력 추가를 반복하지 않습니다. 같은 작업 ID의 결과 설정을 바꾸면 EVENT_CONFLICT입니다.

예를 들어 퇴근 때 출입증 반환만 실패시키려면 시나리오에 다음을 설정합니다.

```json
"mock_execution": {
  "enabled": true,
  "target_location": "tray:1",
  "outcomes": {
    "badge-101": {
      "outcome": "FAILED_UNCHANGED",
      "reason": "임시 파지 실패: 이동하지 않았음을 확인"
    }
  }
}
```

지정하지 않은 차키는 SUCCESS로 시뮬레이션합니다. 아래 명령은 구현 폴더 기준입니다.

```bash
python3 demo.py --config example_user_config.json --scenario key_and_card_home
python3 demo.py --config example_user_config.json --scenario return_partial_failure
python3 demo.py --config example_user_config.json --scenario card_missing_home
```

| 상황 | 실행 전 판정 | 임시 실행 | DB 결과 | 최종 판정 |
| --- | --- | --- | --- | --- |
| 정상 퇴근 | OK | 출입증·차키 성공 | 두 물품 ON_TRAY, 성공 이력 각각 1건 | OK / true |
| 출입증 반환 실패 | OK | 출입증 실패·차키 성공 | 출입증 STORED 유지·실패 이력, 차키 ON_TRAY·성공 이력 | PARTIAL_FAILURE / false |
| 출입증 인식 누락 | PARTIAL_FAILURE | 전체 생략 | 모든 상태·이력 유지 | PARTIAL_FAILURE / false |

출력의 `simulation.item_results`에서 물품별 `outcome`과 `record_status`/`record_success`를 구분합니다. 저장 성공이 물품 반환 성공을 뜻하지 않습니다. `db_before`, `db_after`, `item_history`에서 전후 상태와 실제 임시 DB 이력을 확인할 수 있습니다. FAILED_UNCHANGED만 기록했더라도 이력은 추가되므로 `db_unchanged=false`입니다. `pre_execution_success=true`여도 임시 실행 실패가 있으면 최종 `overall_success=false`입니다.

통합 판정이 실패하면 반환 대상 전체가 미완료이므로 실행 단계의 `unresolved_item_ids`에 인식에 성공했지만 반환을 시도하지 않은 물품도 포함합니다. 인식만의 미확인 목록은 `pre_execution_unresolved_item_ids`에서 따로 확인합니다.

기본 실행은 새 임시 DB에서 시작하며 종료 후 삭제됩니다. 복구 모드는 아래의 --recovery-dir로 별도 선택합니다. 실제 장비 동작은 없으며 `physical_return_executed=false`입니다. 출입/퇴근 기록도 자동으로 생성하지 않습니다.

## 실패한 물품만 재시도

`SimulatedReturnExecutor.retry()`는 같은 컨텍스트 안에서 기록한 부모 작업을 찾아 **기록이 확정된 FAILED_UNCHANGED 물품만** 다시 시도합니다. 이미 SUCCESS인 물품은 새 관측·반환·이력 추가 대상에서 제외합니다. 임의의 대상 목록이나 다른 실행부의 결과를 받아 재시도하지 않습니다.

재시도는 이전 실행 이후의 새 관측을 받아 선정·인식 검사를 통과해야 하며, DB 현재 상태와 최신 이력도 다시 확인합니다. UNKNOWN, 저장 성공 여부 불명, 실행하지 않은 물품은 자동 재시도하지 않습니다. 이전 성공 물품이나 실패 물품의 DB 상태가 외부에서 바뀌어도 새 반환을 시작하지 않습니다.

부분 실패 후 출입증만 재시도해 성공시키는 설정 예시입니다. `outcomes`에 없는 재시도 대상은 SUCCESS입니다.

```json
"mock_execution": {
  "enabled": true,
  "target_location": "tray:1",
  "outcomes": {
    "badge-101": {
      "outcome": "FAILED_UNCHANGED",
      "reason": "최초 파지 실패: 미이동 확인"
    }
  },
  "retries": [
    {
      "retry_id": "retry-1",
      "outcomes": {},
      "mock_detection": {"missing_item_ids": [], "failure_code": null}
    }
  ]
}
```

`retry_id`는 같은 시나리오 안에서 서로 달라야 합니다. 각 재시도에는 새로운 작업 ID·결과 이벤트 ID·발생 시각을 사용하고, 기존 실패 이력을 보존한 채 새 결과를 추가합니다. 현재 DB의 updated_at을 다시 읽으며, 이전 실패가 FAILED_UNCHANGED라면 토큰 값 자체는 이전과 같을 수 있습니다. 동일 재시도 ID와 동일 설정을 API에서 재전송하면 기존 결과를 반환하고 관측·반환·기록을 반복하지 않습니다. 같은 ID의 부모 작업이나 결과 설정을 바꾸면 EVENT_CONFLICT입니다.

기본 제공 예시는 다음과 같습니다. 작업 경로는 이 구현 폴더입니다.

```bash
python3 demo.py --config example_user_config.json --scenario return_partial_failure
python3 demo.py --config example_user_config.json --scenario return_retry_success
python3 demo.py --config example_user_config.json --scenario return_retry_failure
```

| 시나리오 | 출입증 이력 | 차키 이력 | 최종 판정 |
| --- | --- | --- | --- |
| return_partial_failure | FAILED_UNCHANGED 1건 | SUCCESS 1건 | PARTIAL_FAILURE / false |
| return_retry_success | FAILED_UNCHANGED → SUCCESS | SUCCESS 1건 유지 | OK / true |
| return_retry_failure | FAILED_UNCHANGED → FAILED_UNCHANGED | SUCCESS 1건 유지 | PARTIAL_FAILURE / false |

세 명령은 각각 독립 테스트입니다. 재시도가 들어 있는 시나리오는 **한 번의 명령 안에서 최초 실행과 재시도가 같은 임시 DB를 공유**합니다. 별도 명령으로 기존 시나리오를 실행한 뒤 다른 명령으로 그 DB를 이어받는 방식은 아닙니다. 설정한 retries 배열만큼만 실행하며 무한 자동 재시도는 하지 않습니다.

출력에서 `simulation`은 최초 실행 결과, `retry_attempts`는 재시도별 결과입니다. 각 재시도의 `target_item_ids`는 실패 대상, `skipped_completed_item_ids`는 이미 성공해서 건너뛴 대상입니다. `retry_attempts[].simulation.status`는 그 시도만의 결과이며, `workflow_status`와 최상위 `overall_status`는 이전 성공을 합친 전체 결과입니다. 출입증 재시도 자체가 EXECUTION_FAILED여도 앞서 차키가 성공했다면 전체 결과는 PARTIAL_FAILURE입니다.

`db_after_initial_execution`과 최종 `db_after`, `item_history`로 전후 상태와 누적 이력을 비교할 수 있습니다. 재시도까지 성공하면 출입증 이력은 2건, 차키 이력은 1건입니다. 초기 통합 판정 실패로 반환을 시작하지 않았다면 재시도도 생략하고 `retry_skipped_reason`에 사유를 출력합니다. 이미 전부 성공한 작업에 새 재시도를 요청해도 추가 이력 없이 종료합니다.

## DB 기록만 재시도

`executor.retry_records(session_id, task_id, request_id="save-1")`는 해당 시도에서 저장 확인을 받지 못한 **원본 반환 결과만** 다시 전송합니다. 반환 실행·물품 탐색·반환 재시도를 호출하지 않습니다. `event_id`, `occurred_at`, `expected_updated_at`, 물품 ID, 결과, 위치, 사유를 모두 그대로 보존합니다.

DB 저장 전 오류라면 보존된 결과를 저장하고, 저장은 됐으나 응답만 유실됐다면 기존 Storage API가 같은 이벤트를 찾아 반환합니다. 후자의 경우 DB 현재 토큰이 바뀌었더라도 원본 토큰을 새 값으로 바꾸지 않습니다. 기존 저장 API가 중복 이벤트 확인을 상태 검사보다 먼저 처리하므로 이력이 추가되지 않습니다.

기록을 재전송하는 요청에는 `request_id`를 사용합니다. 같은 요청 ID를 반복하면 저장 호출도 다시 하지 않고 기존 응답을 반환합니다. 다시 저장을 시도하려면 새 요청 ID를 사용하되, **반환 결과 이벤트 ID는 그대로 유지**합니다. 동일 요청 ID에 다른 작업을 지정하면 EVENT_CONFLICT입니다.

예를 들어 차키 결과의 저장 전 오류를 1회 넣은 뒤 기록만 복구하려면:

```json
"mock_execution": {
  "enabled": true,
  "outcomes": {},
  "record_failures": {
    "key-101": {"before_save": 1, "after_save": 0}
  },
  "record_retries": [
    {"request_id": "save-1"}
  ]
}
```

`before_save`는 DB 확정 전 오류 횟수, `after_save`는 DB 저장 후 응답 유실 횟수입니다. 두 값은 0 이상의 정수이며 해당 임시 실행부에서만 소비합니다. 기록 재시도도 다시 실패하게 하려면 before_save를 2로 지정합니다. 이어서 한 번 더 기록하려면 record_retries에 새로운 요청 ID인 `save-2`를 추가합니다.

구현 폴더에서 실행할 수 있는 세 예시입니다.

```bash
python3 demo.py --config example_user_config.json --scenario record_retry_success
python3 demo.py --config example_user_config.json --scenario record_retry_ack_lost
python3 demo.py --config example_user_config.json --scenario record_retry_still_fails
```

| 상황 | 최초 결과 | 기록 재시도 | 차키 반환 실행 횟수 | 최종 차키 이력 | 최종 판정 |
| --- | --- | --- | --- | --- | --- |
| 저장 전 오류 1회 | STORAGE_ERROR | 저장 성공 | 1회 유지 | SUCCESS 1건 | OK |
| 저장 후 응답 유실 1회 | STORAGE_ERROR | 기존 이벤트 확인 | 1회 유지 | SUCCESS 1건 유지 | OK |
| 저장 전 오류 2회 | STORAGE_ERROR | 다시 저장 실패 | 1회 유지 | 아직 없음 | STORAGE_ERROR |

`simulation`은 최초 반환 시도 당시의 결과이고, `record_retry_attempts`에는 기록만 재시도한 결과가 담깁니다. `record_success`는 DB 저장 확인 여부, `workflow_success`는 저장된 물품별 결과까지 합친 업무 시뮬레이션 판정입니다. FAILED_UNCHANGED나 UNKNOWN 결과를 정상 저장해도 반환 성공으로 바꾸지 않습니다.

각 기록 재시도에는 `return_executed=false`, `return_counts_before`, `return_counts_after`를 출력합니다. 최상위 `simulated_return_counts`는 실제 임시 반환 시도 횟수, `record_attempt_counts`는 이벤트별 저장 호출 횟수입니다. 저장을 두 번 호출했더라도 차키 반환은 1회이며, 저장 후 응답 유실도 차키 DB 이력은 1건입니다. `db_after_initial_execution`, `db_after_record_retries`, 최종 `db_after`, `item_history`로 전후 상태를 비교할 수 있습니다.

기록 재시도는 보존된 결과만 저장합니다. 저장 오류 때문에 후속 물품을 아직 반환하지 않았다면 그 물품을 실행하거나 성공 결과를 만들어 넣지 않습니다. 이런 경우 기록 자체는 복구돼도 전체 업무는 미완료입니다. 원본 결과가 오래된 상태와 충돌하면 값을 바꿔 강제 저장하지 않고 STALE_STATE 등으로 보고합니다. 이미 존재하는 과거 이벤트를 확인했어도 이후 외부 상태 변경이 있으면 전체 완료로 판정하지 않습니다.

JSON 데모의 순서는 최초 반환 → record_retries로 기록 복구 → retries로 확인된 물리 실패 물품 재시도입니다. 저장 성공 여부가 불명확한 결과는 물품 반환 재시도로 넘기지 않습니다. Python API는 별도의 반환 재시도에서 발생한 저장 오류도 해당 시도 task_id를 지정해 기록만 복구할 수 있습니다. 기본 모드의 메모리 결과·요청 캐시는 종료 시 정리되며, 재시작 복구는 다음 절의 파일을 사용합니다.

## 종료 후 재시작: 결과 파일로 기록만 복구

새 복구 모드는 **기존 테스트 DB + 결과 JSON 1개**만 유지합니다. 전체 실행부나 재시도 작업 상태를 다시 만드는 기능은 추가하지 않았습니다. 실행 폴더의 `run.lock`은 실행과 복구가 동시에 진행되는 것만 막습니다.

먼저 구현 폴더를 확인하고, 아직 없는 복구 폴더 이름으로 실행합니다.

```bash
cd -- ~/lockerbot/return_selection_dev
pwd -P
python3 demo.py --config example_user_config.json --scenario record_retry_success \
  --recovery-dir recovery_runs/restart_demo --stop-after-return
```

이 예시는 저장 오류 직후 후속 재시도를 생략하고 종료합니다. `recovery_runs/restart_demo` 아래에 `simulation.sqlite3`와 `return_results.json`이 남습니다. 터미널을 닫았다가 새 프로세스에서 다음을 실행해도 됩니다.

```bash
python3 recover_records.py --run-dir recovery_runs/restart_demo
python3 recover_records.py --run-dir recovery_runs/restart_demo
```

첫 복구는 보존된 결과를 기록합니다. 두 번째 복구는 이미 확인된 결과를 건너뛰므로 추가 이력이 없습니다. 출력의 `scope=RECORD_RECOVERY_ONLY`, `return_executed=false`, `additional_return_count=0`을 확인합니다. 이는 **보존된 결과의 기록 복구 판정**이며, 아직 반환하지 않은 물품까지 처리하거나 전체 퇴근을 완료했다는 뜻은 아닙니다.

복구 폴더는 `return_selection_dev/recovery_runs` 아래에서 사용합니다. 테스트용 /tmp 경로도 지원하며, 상대 경로는 현재 셸 위치와 무관하게 스크립트 폴더 기준입니다. 같은 폴더로 demo.py를 다시 실행하면 새 반환을 차단하고 복구 명령을 안내합니다. 새 테스트는 다른 새 폴더 이름으로 시작합니다. DB가 없거나 결과 파일이 손상됐으면 새 DB를 생성하거나 사용자를 재등록하지 않고 오류를 표시합니다.

결과 JSON의 표식은 세 가지입니다.

| 표식 | 의미 | 재시작 후 동작 |
| --- | --- | --- |
| STARTED | 실행 시작은 남았지만 최종 결과가 없음 | STATE_UNKNOWN으로 표시·자동 반환과 성공 기록 생략 |
| READY | 최종 결과를 파일에 보존했지만 DB 확인이 안 됨 | 원본 이벤트를 그대로 기록 재시도 |
| RECORDED | DB가 원본 결과를 확인함 | 건너뜀 |

실행 시작 표식을 먼저 디스크에 확정하고, 반환 결과를 파일에 확정한 뒤 DB에 기록합니다. JSON은 임시 파일 쓰기·동기화·원자적 교체로 저장합니다. DB 저장 직후 종료되어 READY가 남아도 기존 이벤트 ID를 그대로 보내므로 DB 이력은 중복되지 않습니다. 결과까지 파일에 남기 전에 종료된 경우에는 반환 성공을 추정하거나 동작을 반복하지 않습니다. 모든 복구는 기록 전용이며 실제 장비는 움직이지 않습니다.

## 적용한 선정 규칙

- 사용자 ID는 `ExecuteTask.Goal`이 아닌 **작업관리자가 확인한 인증 세션**에서 받습니다. 인증 여부·세션 ID·만료 시각을 확인한 뒤 DB를 조회합니다. 데모 세션만 테스트를 위해 직접 생성합니다.
- `GetItems(stored_only=false)` 또는 `Storage.list_items(user_id, stored_only=False)`로 전체 상태를 조회합니다. 등록 사용자에게 물품이 없는 경우와 사용자 조회 실패를 구분합니다.
- 빈 `include_item_ids`는 본인의 전체 대상 소지품을 뜻합니다. 포함·제외 조건, 중복·교집합·본인 목록 밖의 ID를 검사합니다. 타인 소유 ID는 본인 목록에 없으므로 `NOT_FOUND`로 거절하며 다른 사용자의 정보를 추가 조회하지 않습니다.
- 외출 출입증은 `return_access_card`로 결정합니다. 퇴근은 이 값과 관계없이 출입증을 필수로 포함합니다. 출입증을 포함·제외 배열에 직접 지정하면 거절합니다.
- `STORED`만 물리 반환 대상으로 선정합니다. 범위에 포함된 `UNKNOWN`은 확인 필요 항목으로 남깁니다. `last_confirmed_location`을 현재 위치로 추정하지 않습니다. 명시적으로 제외한 일반 소지품은 확인 필요 대상에서도 제외합니다.
- 일반 소지품의 `WITH_USER`, `ON_TRAY`는 새 반환 대상에서 제외하되 사용자 수령 완료로 바꾸지 않습니다. **필수 출입증이 STORED가 아니라면 ON_TRAY도 포함하여 재확인 필요**로 표시합니다. 이 단계는 출입증 최종 전달을 확인할 수 없기 때문입니다.
- DB에는 사용자당 출입증 하나라는 제약이 없습니다. 여러 출입증이 등록되어 있다면 모두 반환 대상으로 취급하고 임의로 하나를 선택하지 않습니다.
- 확인 가능한 대상과 확인 필요 항목이 함께 있으면 `PARTIAL_FAILURE`로 반환하며, 확인 가능한 대상 목록은 보존합니다. 대상이 없어도 필수 출입증 정보가 없으면 실패입니다.

`ReturnPlan.targets`는 선정 후보입니다. `ReturnPlan.issues`가 남아 있으면 자동으로 전체 성공 처리하거나 실행을 시작하지 말고 확인 흐름으로 넘겨야 합니다.

## 기존 DB와 연결

라이브러리를 사용하는 프로세스의 `PYTHONPATH`에 이 폴더와 기존 저장 패키지를 추가합니다. 데모·테스트 실행기는 해당 경로를 자동으로 설정합니다.

```python
from lockerbot_storage import Storage
from lockerbot_return_selection import (
    AuthenticatedSession, ReturnRequest, select_from_storage,
    detection_queries, mock_detection, assess_detection,
)

# now와 expires_at은 시간대가 있는 datetime. 세션은 실제 인증 관리자가 제공.
session = AuthenticatedSession(session_id, verified_user_id, expires_at, verified=True)
request = ReturnRequest(session_id, task_id, "CHECK_OUT")
db = Storage(existing_db_path)  # initialize()를 호출하지 않음
plan = select_from_storage(db, request, session, now=now)

# 아래는 로컬 테스트용이며 실제 영상 대신 임시 관측을 사용.
for query in detection_queries(plan):
    batch = mock_detection(query, now=now, missing_item_ids=())
    check = assess_detection(query, batch, now=now)
```

`Storage()` 기본 운영 경로를 데모·테스트에서 사용하지 않습니다. 선정은 저장 API의 조회 함수만 호출합니다. 실제 물품 배치가 확인된 이후에만 후속 실행부가 기존 `RecordItemResult` 규약으로 결과를 저장해야 합니다.

## ROS 인터페이스 연결

`lockerbot_return_selection/ros_adapter.py`는 기존 생성 타입을 그대로 사용합니다. 새 `.msg`, `.srv`, `.action`이나 이름이 다른 대체 규격을 만들지 않았습니다.

| 함수 | 기존 규격과의 연결 |
| --- | --- |
| `request_from_goal(goal)` | `ExecuteTask.Goal` → 선정 요청 |
| `get_items_request(session.user_id)` | `GetItems.Request`, `stored_only=false` |
| `select_from_get_items_response(goal, session, response, now=now)` | `GetItems.Response.items: ItemState[]` → 선정 결과 |
| `detect_goal(query)` | 위치별 `DetectItems.Goal`, `mode=FIND_ITEMS` |
| `detection_from_result(result)` | `DetectItems.Result` → 관측 확인용 데이터 |
| `mock_result_message(batch)` | 임시 데이터를 실제 `DetectItems.Result` 타입으로 변환 |
| `mock_item_result_message(payload)` | 임시 반환 결과를 기존 `ItemResult` 타입으로 변환. 발행·운영 DB 저장 없음 |
| `selection_feedback(plan)` | `ExecuteTask.Feedback`, 완료 수 0, 진행률 -1 |

작업관리자에서는 유효 세션을 확인하고 `GetItems` 응답을 받은 뒤 선정 함수를 호출합니다. 이어서 서랍 개방·카메라 이동 후 위치별 `DetectItems` 요청을 보내고, 해당 요청의 결과를 `assess_detection()`에 전달하면 됩니다. 기존 규약에 `GetItems.Response.user_id` 필드는 없으므로 응답을 요청한 인증 사용자와 연결하는 책임은 서비스 클라이언트에 있습니다.

관측 검사는 물품 ID 연결, 누락·중복, 비중첩, 자세 유효 여부, 관측 기한, 유한한 좌표, 단위 쿼터니언을 확인합니다. 같은 라벨을 개별 물품 ID로 추정하지 않습니다. 실제 TF 변환·도달 범위·IK·파지 성공 검증은 로봇 실행부의 후속 작업입니다. 임시 좌표는 `mock_camera_frame`의 예제이며 실제 로봇 명령을 생성하는 코드는 없습니다.

ROS 서비스·액션 서버와 실제 DDS 연결은 이번 범위에 포함하지 않았습니다. 선정만으로 `ExecuteTask.Result`나 물품 성공 `ItemResult`를 만들지 않습니다.

## 실제 CV를 연결할 때

JSON은 테스트 사용자·보관 상태·요청 조건용입니다. 학습 이미지나 모델 가중치를 JSON에 넣는 방식은 아닙니다. 학습이 완료되면 인식 실행부가 영상을 처리하여 기존 `DetectItems.Result`를 반환하도록 연결하고, `mock_detection()` 대신 `detection_from_result()`로 그 결과를 받아 `assess_detection()`에 전달합니다. 외출·퇴근의 선정 규칙은 그대로 재사용할 수 있습니다.

그때 확인할 항목은 검출 라벨과 개별 물품 ID 연결, 물품 좌표·자세와 시각, 실제 카메라/로봇 좌표계 변환·보정, 작업 범위·IK, 서랍·집기·배치 실행부입니다. 모델 파일이나 학습 자료만 도착했다고 실물 로봇이 바로 동작하는 상태는 아니며, 위 연결과 장비 검증이 필요합니다.

## 검증

기본 테스트에서는 ROS 생성 타입이 없는 경우 ROS 어댑터 테스트 10개를 건너뜁니다. 실제 타입 빌드·직렬화까지 검사하려면 ROS 2 Jazzy 환경에서:

```bash
bash return_selection_dev/run_tests.sh --ros
```

이 명령은 원본 인터페이스를 `/tmp`로 복사하여 `colcon` 빌드하고, 모든 테스트를 실행한 뒤 임시 빌드 폴더를 지웁니다. 원본 워크스페이스에 `build/install/log`를 만들지 않습니다. Fast DDS를 이 테스트 프로세스에서만 사용합니다.

구현 파일: `selection.py`(업무 규칙), `storage_adapter.py`(기존 DB 조회), `perception.py`(탐색 요청·임시 관측), `assessment.py`(선정·인식 통합 판정), `simulation.py`(임시 실행·DB 기록), `ros_adapter.py`(실제 ROS 타입 변환), `demo_config.py`(JSON 읽기·검증), `demo_config.json`/`example_user_config.json`(편집할 테스트 데이터).

2026-11-29 층별 반복 수색 적용 후 검증: **실제 ROS 타입·직렬화 검증을 포함한 201개 테스트 모두 통과**(건너뜀 없음). 기본 환경에서는 191개 통과·ROS 테스트 10개 건너뜀입니다. 반복 수색 전용 테스트는 30개이며, 재관측·후보 소진·조기 발견·상단 물품 자세 오류·이전 관측 재사용 차단·시간 초과·퇴근 필수 출입증 누락·반환 대상인 가림 물품·정확한 원복·중복 반환/기록 방지를 확인했습니다. 임시 이동했던 반환 대상의 반환 직후 별도 프로세스를 os._exit로 종료하고 기록 복구를 두 번 실행해도 반환 횟수와 DB 이벤트 수가 늘지 않는 것도 확인했습니다. 기존 재시도·재시작 복구 테스트도 통과했습니다. 실제 장비·DDS 노드 간 통신은 검증하지 않았습니다.

추가 장애 검증: 위치 저장 오류가 실행부 밖으로 전파되어 기록 재시도를 막던 문제와 사용자별 위치 조회 범위 문제를 수정했습니다. 위치 저장 연속 실패·재시작 복구·이미 반환된 물품의 원복 차단·미저장 결과가 있는 새 작업 차단·다른 사용자 물품 이동 차단을 회귀 테스트에 추가했습니다. 기존 JSON 20개 시나리오와 층별 수색 JSON 9개 시나리오도 실행했습니다.

측면 관측 추가 검증: 신규 테스트 14개로 45도 발견·60도 발견·물품 이동 전 기본 자세 재관측·미지원 어댑터·이동/복구 실패·오래된 좌표·무효 집기 자세·층별 관측·JSON 설정 오류를 확인했습니다. 기존 29개 시나리오의 최종 상태가 유지되며, 신규 측면 관측 시나리오 6개를 더한 총 35개를 검증했습니다.

수납 준비 추가 검증: 기존 ROS 포함 201개 테스트를 먼저 통과한 뒤 읽기 전용 수납 계획 모듈을 추가했습니다. 새 테스트 18개를 포함한 전체 219개 테스트와 기존 35개 + 수납 준비 6개 = 총 41개 시나리오를 검증했습니다. 기존 CV 자료·학습 모델은 사용하지 않았습니다.

티칭 설정 추가 검증: ROS 인터페이스를 /tmp에서 새로 빌드한 뒤 전체 238개 테스트가 통과했습니다. 새 티칭 테스트 19개로 좌표/프레임 누락·taught 미확인·부분 입력·단위/수치/자세 오류·잘못된 이름·목록 사전 검사·이동 실패 후 중단·첫 동작 이전 차단을 확인했습니다. 기존 41개 시나리오 결과도 유지됩니다. 배포용 robot_teaching.json의 실물 좌표는 모두 null이며, 입력 완료 시험은 /tmp의 가짜 좌표와 기록용 가짜 이동 함수로만 수행했습니다. 실제 로봇 이동은 실행하지 않았습니다.

로봇 연결 경계 추가 검증: ROS 포함 전체 266개 테스트와 기존 41개 시나리오가 통과했습니다. 좌표 미입력·부분 입력·형식/단위/쿼터니언 오류·NaN/무한대·작업 범위 밖·taught 미확인 등 12개 오류 주입 사례에서 실행부 이동 호출이 모두 0회였습니다. 정상 데이터도 /tmp의 가짜 좌표와 기록용 가짜 실행부로만 확인했습니다. 실제 로봇·그리퍼·에뮬레이터·액션 클라이언트는 기동/연결하지 않았습니다. 기존 robot_teaching.json은 그대로 미티칭 상태이며, 새 robot_connection.json의 실행도 false입니다.

M0609/RG2 드라이버 어댑터 검증: 원본 서비스 타입을 /tmp에서 생성한 전체 304개 테스트가 통과했습니다. 새 드라이버 테스트 38개는 정상 이동/서랍 개폐, 비활성 시 클라이언트/서비스 호출 차단, 도달 미확인, TCP 불일치, 파지 실패·유실, 응답 유실·정지 요청, 중복 단계 차단, 메시지 단위/ZYZ 변환과 직렬화를 확인했습니다. 기존 41개 시나리오 상태도 유지됩니다. 실제 노드/드라이버/그리퍼/에뮬레이터를 기동하거나 연결하지 않았고, 정상 연결 경로도 /tmp의 가짜 설정과 FakeNode/FakeDriverServices로만 시험했습니다. doosan_driver.json과 기존 robot_connection.json은 실행 비활성 상태이고 실제 티칭 값도 비어 있습니다.
