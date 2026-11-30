# 음성·CV 없이 티칭 좌표로 실물 동작 시험

STT·LLM·perception_node 없이 **고정된 위치의 물품을 실제 로봇으로 집어 반환하는 코드**를 시험하는 모드입니다. 기존 `MainExecutor` → `ItemTransferExecutor` → 두산·그리퍼 실행부를 사용합니다. 이번 개발·검증에서는 실제 장비를 연결하거나 움직이지 않았습니다. 기본 설정은 비활성이고 실제 좌표도 비어 있습니다.

## 동작 순서

```text
JSON에서 시험 사용자·외출 요청 지정
 → 시험 DB에서 물품·보관 층 확인
 → 작업자가 이동 경로 검토 → 서랍 열기 / 관측 위치 이동
 → 작업자가 티칭 위치의 실제 물품 확인
 → 작업자가 트레이의 빈 공간 확인
 → 작업자가 집기·놓기 경로 검토
 → 기존 실행부로 집기·트레이 이동·놓기
 → 작업자가 트레이에서 같은 물품 확인
 → 시험 DB에 결과 기록 → 서랍 닫기
```

확인 화면에서 `확인` 또는 `아니오`를 직접 입력합니다. 무응답·다른 문자열을 동의로 처리하지 않습니다. 그리퍼의 실제 파지·개방 피드백과 로봇 도달 검사도 유지합니다. 물품·빈 공간·반환 확인은 **작업자가 실제 상태를 보고 입력한 증거**이며 가짜 인식 성공을 자동 생성하지 않습니다. 확인 시각과 유효 시간이 있습니다. 계획만으로 물품 위치를 갱신하지 않습니다.

수동 경로 검토 화면에는 직선 이동 좌표·자세·파지 유지 여부가 나옵니다. **자동 IK·충돌 검사를 구현한 것은 아닙니다.** 작업자가 현재 로봇 자세부터 접근·집기·여유높이·적치·퇴각 경로의 도달 가능성과 간섭을 티칭 펜던트에서 검토하는 제한된 시험입니다. base/TCP·작업 범위·속도·그리퍼 검사는 유지합니다.

물품을 못 찾으면 기존 흐름에 따라 측면 관측을 시도할 수 있습니다. 이 모드는 가림 관계를 추정하지 않습니다. 첫 시험은 물품 하나를 겹치지 않게 고정 배치하세요. 기존 실환경 연결부와 공용 ROS 타입은 바꾸지 않았으며, 추후 CV가 준비되면 기존 `LiveWorkflowRuntime`을 사용합니다.

## 1. 위치와 준비 상태 확인

```bash
cd '/home/rokey/Documents/ChatGPT/ROKEY 협동로봇 2 2/return_selection_dev'
pwd
python3 manual_robot_test.py
```

이 명령은 연결 없는 사전 점검만 합니다. `ready=false`·종료 코드 1은 설정 미완료라는 뜻입니다. ROS 클라이언트나 DB를 만들지 않고 로봇을 움직이지 않습니다. 준비가 완료되어도 `--execute` 없이는 실행하지 않습니다.

Docker 안에서는 최신 코드가 있는 패키지 디렉토리에서 같은 명령을 사용합니다. 실제 제조사 bringup·네트워크는 현장 구성을 따르며, 이 도구가 제조사 노드를 시작하지 않습니다. `docker_project.sh test`는 장비 없는 가짜 검사만 합니다. 기존 실행 컨테이너는 이번 작업에서 업데이트하지 않았습니다.

## 2. 티칭 값과 파지 조건 입력

| 설정 파일 | 입력할 내용 |
| --- | --- |
| `robot_teaching.json` | 1·2층 손잡이, 기본·45도·60도 관측, 트레이·임시 적치 자세 |
| `robot_connection.json` | 실제 base 기준 작업 범위 |
| `doosan_driver.json` | 실제 ROS namespace·TCP 프리셋·속도·가속도·오차·현재 배선에 맞는 그리퍼 명령·피드백 |
| `item_transfer.json` | 파지·적치 여유높이, 자세 허용 범위, 적치 오차 |
| `manual_test.json` | 시험 사용자·요청·물품 집기 자세·슬롯 적치 자세·물품별 파지 조건 |

`manual_test.json`에서는 아래 항목을 채웁니다.

| 항목 | 의미 |
| --- | --- |
| `user_id` | 별도 시험 DB의 사용자 ID |
| `session_id`, `task.task_id` | 같은 업무 재접수 시 유지할 ID. 새 업무는 새 task_id |
| `base_frame`, `tcp_frame` | 실제 티칭·드라이버 설정과 같은 이름 |
| `task.operation` | `GO_OUT`, `CHECK_OUT`, `STORE` |
| `task.item_ids` | 예: `["key-1"]` |
| `items.key-1.location_id` | 예: `drawer:main:level:1` |
| `items.key-1.position`, `orientation` | 직접 측정한 **TCP의 집기 자세**, `taught=true` |
| `items.key-1.close_command` | 확인한 파지 명령 문자열, `grasp_profile_confirmed=true` |
| `slots.tray-slot-1.position`, `orientation` | 직접 측정한 TCP의 트레이 적치 자세, `taught=true` |

좌표는 **m**, 자세는 **quaternion_xyzw**입니다. mm·ZYZ 각도를 그대로 넣지 마세요. 기존 `teaching_conversion.teaching_entry_from_dsr()`가 BASE 절대 작업 좌표 `[X_mm,Y_mm,Z_mm,A_deg,B_deg,C_deg]`를 이 형식으로 변환합니다. 관절각은 사용할 수 없습니다. 물품 실행부가 `clearance_m`만큼 위쪽 접근·퇴각 좌표를 계산하므로 이 경로도 검토해야 합니다.

좌표·파지 조건·경로를 확인한 다음에만 `operator_path_review_confirmed=true`, `execution_enabled=true`와 기존 연결·드라이버·물품 실행 허용을 설정합니다. 이번 작업에서는 활성화하지 않았습니다. 기존 그리퍼가 제어박스 DO 방식이면 실제 프리셋과 피드백·닫힘 목표를 유지하세요. 수동 시험 코드가 명령 방식을 자동 변경하지 않습니다.

## 3. 별도 시험 DB를 한 번 생성

`user_id`와 `items`의 이름·종류·초기 상태·위치를 채운 뒤 실행합니다. 초기화에는 실제 좌표가 아직 없어도 됩니다.

```bash
python3 manual_robot_test.py --initialize
```

시험 사용자·폴더 확인에 `확인`을 입력하면 `transfer_runs/manual-fixed-test` 아래에 시험 전용 `manual_test.sqlite3`와 기존 중복 방지·복구용 `item_transfers.sqlite3`가 생성됩니다. 실행 시 작업자 확인은 `manual_confirmations.jsonl`에 남습니다. **기존 운영 DB는 열거나 초기화하지 않습니다.** 동일한 원본 `lockerbot_storage.Storage` API를 사용합니다.

이미 있는 시험 폴더는 덮어쓰지 않습니다. 반복 시험에는 같은 DB·journal을 유지합니다. 독립된 초기 배치를 만들려면 `--run-dir transfer_runs/다른시험이름`을 지정해 새 폴더를 명시적으로 생성하세요.

## 4. 현장 설정 후 실행

같은 환경에서 기존 로봇·그리퍼 드라이버를 준비합니다. 현재 기본값으로는 아래 명령도 설정 부족으로 차단됩니다.

```bash
python3 manual_robot_test.py
# ready=true와 현장 설정을 확인한 뒤, 작업자가 보는 터미널에서:
python3 manual_robot_test.py --execute
```

파이프 입력이나 자동 `yes`로 실물 실행할 수 없습니다. 사용자 확인 뒤 경로·물품·빈 공간·반환 상태를 직접 확인합니다. 확인 유효 시간이 지나면 동작을 강행하지 않습니다. 실행 중 설정을 편집하지 마세요. 같은 세션·task_id 재접수는 기존 결과를 돌려주며 물품을 다시 반환하지 않습니다.

- **퇴근:** `task.operation="CHECK_OUT"`. 출입증은 `kind="ACCESS_CARD"`, `status="STORED"`, `location_id="badge-slot:001"`처럼 **2층 사물함 상단 카드 홀더**로 등록하고 실제 집기 좌표를 넣습니다. `robot_teaching.json`의 stations에도 해당 홀더 자세가 필요합니다. 카드만 반환할 때 서랍을 열지 않으며, 카드 수납은 별도 담당 흐름입니다. 물품별로 다른 빈 트레이 슬롯이 필요합니다. 출입증을 못 확인하면 전체 성공이 아닙니다. [카드 홀더 안내](CARD_HOLDER_GUIDE.md)를 참고하세요.
- **수납:** 물품을 `status="ON_TRAY"`, `location_id="tray:1"`로 등록하고 트레이 집기 자세를 넣습니다. `task.operation="STORE"`, 필요하면 `task.preferred_levels={"key-1":2}`를 지정하고 `slots`에는 해당 서랍의 빈 적치 자세를 넣습니다.

JSON 초기 목록을 바꿔도 기존 DB 상태는 자동으로 덮어쓰지 않습니다. 다른 초기 상황을 시험하려면 별도의 `--config`와 새 `--run-dir`를 사용하세요.

## 5. 저장 실패 후 복구

같은 설정·시험 폴더로 실행합니다.

```bash
python3 manual_robot_test.py --retry-records
```

이 명령은 **ROS를 시작하지 않고 원래 event_id·payload의 기록만 복구**합니다. 이미 저장된 결과도 중복 기록하지 않습니다. 서랍 개방·중단·미확정 이동이 남았으면 기록 복구 후에도 실물 확인이 필요하다고 표시합니다. 반환 확인을 거절하거나 실행이 중단되면 자동 재반환·자동 정상 완료하지 않습니다. Ctrl+C는 물리적 비상정지를 대신하지 않습니다. 중단된 업무는 journal을 보존하고 실물 상태를 확인해야 합니다.

`--config`, `--settings-dir`, `--run-dir`는 절대 경로를 권장합니다. 상대 경로는 이 개발 패키지 디렉토리 기준이고 출력에 실제 경로가 표시됩니다. Git 명령은 사용하지 않습니다.
