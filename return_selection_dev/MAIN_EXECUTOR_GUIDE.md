# 메인 executor 검토 안내

이번 작업은 1차 프로젝트의 `execute_full_task → 단계 함수 → 실제 동작 함수` 구조를 참고했습니다.
메인에서 외출·퇴근·수납 전체 흐름을 읽고 수정할 수 있으며, 각 단계는 기존 선정·관측 검사·물품 실행 함수를 호출합니다.
기본 실행은 비활성입니다. 데모는 /tmp에 만든 가짜 설정·DB·실행 기록과 메모리 로봇 서비스만 사용합니다.

## 먼저 볼 부분

`lockerbot_return_selection/main_executor.py`의 `MainExecutor`에서 다음 세 메서드를 확인하면 됩니다.

```text
execute_full_task(request, session)
  ├─ execute_go_out()       외출
  ├─ execute_check_out()    퇴근
  └─ execute_store()        수납
```

외출·퇴근은 반환 대상을 고르는 조건이 다르고 나머지 반환 흐름을 공유합니다.
각 단계는 아래처럼 `(단계 이름, 호출할 함수)` 목록으로 묶여 있습니다.

```python
steps = (
    ("VALIDATING", self._do_validate),
    ("SELECTING_ITEMS", self._do_select_return_targets),
    ("OPENING_DRAWERS", self._do_open_drawers),
    ("FINDING_AND_RETURNING", self._do_find_and_return_items),
    ("RESTORING_ITEMS", self._do_restore_items),
    ("CLOSING_DRAWERS", self._do_close_drawers),
)
```

`_execute()`가 목록을 순서대로 실행하면서 현재 단계, 성공 물품, 미완료 물품, 열린 서랍, 복원 대기와 오류를 관리합니다.

## 전체 동작

```text
외출·퇴근
  인증·설정 확인
  → DB 조회·반환 대상 선정
  → 해당 층 서랍 열기
  → 물품 찾기·반환
      기본 관측 → 45도 → 60도 → 기본 위치 복귀
      → 확인된 위쪽 물품 임시 이동 → 다시 기본 위치에서 관측
      → 대상 반환·목적지 확인
  → 임시 이동 물품을 역순 복원
  → 서랍 닫기
  → 전체 결과

수납
  인증·설정 확인
  → 트레이 물품 확인
  → 필요한 층 서랍 열기
  → 각 열린 층 관측·빈 슬롯 확인·수납 계획
  → 물품·슬롯 재확인 후 수납
  → 서랍 닫기
  → 전체 결과
```

기본 관측에서 찾으면 바로 반환하며, 45도에서 찾으면 60도 관측과 가림 물품 이동은 생략합니다.
가림 관계는 인식 어댑터가 확인한 후보만 사용하고 이동 횟수를 제한합니다. DB 위치만으로 보이지 않는 물품을 집지 않습니다.
임시 이동 물품 자체도 반환 대상이면 버퍼에서 반환하고 복원 대기에서 제외합니다.
수납은 해당 서랍을 연 뒤 빈 공간을 확인합니다. 이전 계획의 트레이 관측과 슬롯은 실제 수납 전에 재확인합니다.
트레이·버퍼를 관측할 때는 설정된 station approach 자세를 사용하며, 그 자세에서 실제 관측이 가능한지는 새 인식 결과로 확인합니다. 현장 티칭 시 시야도 함께 확인해야 합니다.

## 실제 동작 함수 연결

| 메인 함수 | 호출하는 기존 기능 |
| --- | --- |
| `_do_select_return_targets()` | `select_from_storage()` |
| `_do_plan_storage()` | `plan_storage()` |
| `_scan()` | 인식 어댑터 `scan()` + `assess_detection()` |
| `_open_drawer()` / `_close_drawer()` / `_move_view()` | 기존 `ItemTransferExecutor.execute_static()` |
| `_return_item()` / `_store_item()` | 기존 `ItemTransferExecutor.execute()` |
| `_move_blocker()` / `_restore_item()` | 기존 TEMP_MOVE_ITEM / RESTORE_ITEM 실행 |
| `retry_records()` | 기존 `ItemTransferExecutor.retry_records()` |

메인의 동작 함수는 순서와 입력을 관리합니다. 실제 파지·이동·개방 확인, TF/경로 검사와 개별 동작 중복 방지는 기존 실행부가 담당합니다.
기존 DB와 공용 ROS 인터페이스는 변경하지 않았습니다. 기존 `robot_executor_node`는 개별 ExecuteRobotStep 서버로 유지합니다.

## 파일 역할

| 파일 | 역할 |
| --- | --- |
| lockerbot_return_selection/main_executor.py | 세 업무의 순서·분기·상태·기존 함수 호출을 관리하는 메인 |
| lockerbot_return_selection/workflow_history.py | 기존 journal의 SQLite 안에 전체 작업 이력을 보존 |
| lockerbot_return_selection/fake_main_runtime.py | 실제 네트워크가 없는 가짜 로봇·인식·테스트 DB 연결 |
| main_executor_demo.py | 메인 실행 결과를 보여주는 CLI |
| main_executor_demo.json | 임시 사용자·물품·업무·가림·실패 조건 |
| tests/test_main_executor.py | 메인을 거친 DB 상태·실행 순서·중복 방지·복구 검증 |

기존 데모, 수색 시뮬레이터, 실행부·드라이버·ROS 서버 파일은 유지합니다. 새 메인 데모는 별도의 실행 흐름입니다.

## 직접 확인

```bash
cd "/home/rokey/Documents/ChatGPT/ROKEY 협동로봇 2 2/return_selection_dev"
pwd -P

# 외출: 차키 반환, 출입증 유지
python3 main_executor_demo.py --scenario go_out

# 퇴근: 1층 차키 + 상단 카드 홀더의 출입증 반환(2층 서랍 개폐 없음)
python3 main_executor_demo.py --scenario check_out

# 트레이의 이어폰을 2층에 수납
python3 main_executor_demo.py --scenario store_level2

# 45도 관측으로 찾는 경우 / 가림 물품을 이동하고 복원하는 경우
python3 main_executor_demo.py --scenario side_view_45
python3 main_executor_demo.py --scenario occluded_return

# 재시작 후 동일 작업 재전송: 추가 이동 0회
python3 main_executor_demo.py --scenario occluded_return --replay

# DB 응답 유실: 재시작 후 기록만 재시도, 추가 이동 0회
python3 main_executor_demo.py --scenario record_ack_lost --replay --retry-records

PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s tests -p test_main_executor.py -v
bash run_tests.sh --ros
```

출력의 `report.stages`는 메인 단계, `report.actions`는 실제 호출한 동작·대상·위치·관측 자세입니다.
`completed_item_ids`는 물리적으로 성공을 확인한 대상이고, `pending_record_event_ids`는 아직 DB 저장 확인이 필요한 결과입니다.
`status`는 전체 판정이므로 물품 하나가 성공해도 다른 물품 누락·DB 실패·복원 실패가 있으면 전체 성공으로 바꾸지 않습니다.

JSON의 `user`, `items`, 각 시나리오의 `include_item_ids`, `preferred_levels`, `blockers`, `faults`를 수정해 시험할 수 있습니다.
실제 티칭/장비 JSON에는 가짜 좌표나 실행 허용을 저장하지 않습니다.

## 중복 방지와 복구 범위

- 같은 세션·작업 ID를 다시 보내면 보존한 전체 결과를 반환합니다. 인식·이동·DB 기록을 다시 실행하지 않습니다.
- 같은 ID의 요청 내용을 바꾸면 EVENT_CONFLICT입니다. 실패한 대상만 새로 실행할 때는 새 작업 ID와 최신 상태·관측을 사용합니다.
- 이미 성공해 ON_TRAY인 일반 소지품은 기존 선정 함수가 새 반환 대상에서 제외합니다. 기존 퇴근 출입증 필수 정책도 유지합니다.
- 개별 동작의 실행 전 표식, 이벤트 중복 방지, 미확정 차단, 임시 이동 원위치는 기존 TransferJournal을 그대로 사용합니다.
- 전체 작업도 첫 동작 전에 RUNNING을 저장하고 단계/동작 뒤마다 상태를 저장합니다. 중단된 전체 작업은 자동으로 첫 단계부터 재실행하지 않습니다.
- 물리 상태가 알려진 실패는 보존한 원위치로 복원하고 서랍을 닫아 마무리합니다. 미확정/미저장 결과가 있으면 자동 정리를 중단합니다.
- 복원 실패를 자동으로 반복하지 않고 복원 대기를 남깁니다. 열린 서랍·복원 대기·미확정 작업이 있으면 새 전체 작업을 차단합니다.
- DB 기록만 재시도한 뒤에도 전체 작업이 중단된 상태면 STATE_UNKNOWN으로 남깁니다. 예를 들어 물품 기록이 복구돼도 열린 서랍을 자동으로 닫지는 않습니다.
- 전체 작업의 물리 재개, 실물 대조 후 복구 승인, 안전 취소/정지 프로토콜은 이번 초기 메인 구조에 추가하지 않았습니다. 기록 파일을 지워 재실행하는 방식으로 우회하면 안 됩니다.

## 다음 수정 지점

이번 검증은 새 메인 흐름 29개를 포함한 전체 406개 테스트 통과입니다. 10개 CLI 시나리오에서도 재시작 재접수와 기록 재시도의 추가 이동은 모두 0회였습니다.
샌드박스에서 DDS 소켓이 차단되어 최초 ROS 통신 검증 1건이 실패했고, localhost 가짜 통신이 허용된 환경에서 전체를 다시 실행해 통과했습니다.
당시 실행 종료에서 rclpy 객체 정리 경고가 출력됐습니다. 이후 콜백과 내부 알림 객체의 해제 순서 경합을 재현해 보완했으며, 추가 회귀 검증과 종료 계약은 [ROS_SHUTDOWN_GUIDE.md](ROS_SHUTDOWN_GUIDE.md)에 정리했습니다. 실제 장비는 접속하거나 움직이지 않았습니다.

작업 순서를 바꾸려면 세 업무의 `steps` 목록과 `_do_*`를 우선 검토하면 됩니다.
물품 수색 순서는 `_find_item()`, 실제 동작 호출은 `_open_drawer`부터 `_transfer`까지 모여 있습니다.
세부 좌표·파지·재기록 처리는 기존 실행부를 수정할 필요가 있는 경우에만 다룹니다.

이번 버전은 검토 가능한 메인 구조와 가짜 통합 환경입니다. 실제 연결에서는 작업관리자가 인증된 요청으로 MainExecutor를 호출하도록 연결하고,
같은 로봇에 하나의 메인/물품 실행부/journal을 사용해야 합니다. 메인 작업 중 별도의 진입점에서 개별 동작을 끼워 넣지 않습니다.
실제 인식·빈 슬롯·좌표 변환·경로 검사는 기존 연결 함수와 일치하는 증거를 제공해야 하며, STT/LLM/perception 노드 구현과 실제 로봇 동작은 수행하지 않았습니다.
