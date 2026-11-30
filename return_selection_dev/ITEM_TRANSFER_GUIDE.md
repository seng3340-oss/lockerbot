# 소지품 파지·이동·복원 실행부

같은 로봇·그리퍼·배선을 사용한다는 확인에 따라 **DO2 열기·DO1 닫기·0.5초 펄스**를 기본 명령 경로로 연결했습니다. 실제 폭·힘 프리셋과 파지 피드백은 별도 확인하며, 요청 폭이 확인한 DO 프리셋과 다르면 이동 전에 차단합니다. 실행 설정은 계속 비활성입니다. [그리퍼 연결 안내](EXISTING_GRIPPER_GUIDE.md), [실물 설정·시험 순서](FIRST_PROJECT_REUSE_GUIDE.md)를 참고하세요.

현재 기본 연결은 기존 프로젝트의 `/onrobot/sendCommand`와 `/onrobot/status`를 사용하는 방식입니다. 별도 Modbus 세션이나 디지털 입력 핀 설정 없이 같은 OnRobot 드라이버를 재사용합니다. 변경한 드라이버·Docker 빌드·연결 방법은 [EXISTING_GRIPPER_GUIDE.md](EXISTING_GRIPPER_GUIDE.md)를 참고하세요. 실제 장비 실행 설정은 계속 비활성입니다.

작업 위치는 `/path/to/lockerbot/return_selection_dev`입니다.
기존 `lockerbot/`, Git, 다른 조원의 perception/STT/LLM 구현과 공용 ROS 정의는 수정하지 않았습니다.
현재 배포 설정은 실행 비활성이고 실제 좌표가 없습니다. 검증은 가짜 서비스와 `/tmp`의 전용 DB·실행 기록만 사용합니다. 새 [ROS 실행 노드 검증](ROBOT_EXECUTOR_GUIDE.md)은 실제 ROS 통신으로 테스트 전용 가짜 서비스를 호출하며 장비 드라이버를 기동하지 않습니다.

## 구현한 동작

| 기존 ExecuteRobotStep.operation | 이동 | 최종 ItemResult |
| --- | --- | --- |
| RETURN_ITEM | 해당 층 서랍 → 트레이, 또는 임시 적치된 본인 물품 → 트레이 | RETURN |
| STORE_ITEM | 트레이 → 확인된 1층/2층 빈 수납 위치 | STORE |
| TEMP_MOVE_ITEM | 해당 층 서랍의 가리는 물품 → 임시 적치 위치 | 없음; 원래 위치와 자세 보존 |
| RESTORE_ITEM | 임시 적치 위치 → 보존한 원래 위치·자세 | 없음; 복원 대기 해제 |

모든 이동은 **개별 등록 물품 ID와 연결된 최신 관측**이 필요합니다. 클래스명만으로 소유 물품을 정하거나 DB 좌표로 안 보이는 물체를 집지 않습니다.
실행부가 독자적으로 가림을 추정하거나 수색 순서를 결정하지 않습니다. 기존 수색 로직/향후 task manager가 측면 관측 후 가리는 물품을 선택하여 TEMP_MOVE_ITEM을 요청합니다.

물품 한 개의 실행 순서는 다음과 같습니다.

1. 실행 활성화·전체 티칭·드라이버 설정·인증·소유권·DB 버전·해당 층 개방·관측 유효 기간을 확인합니다.
2. 집기와 놓기 자세를 실제 base/TCP 자세로 변환합니다. 물품별 파지 폭, 수직 파지 조건, 빈 적치 위치를 확인합니다.
3. 집기 접근·집기·들어 올리기·적치 접근·놓기·이탈 자세 전체와 **실제 직선 경로**를 검사합니다.
4. 영속 기록에 STARTED를 저장한 후 그리퍼 열기 → 접근 → 집기 위치 이동 → 닫기 및 파지 신호 확인을 진행합니다.
5. 파지를 계속 확인하면서 들어 올리기 → 적치 접근 → 적치 위치로 이동합니다.
6. 목적지 확인 유효 기간을 확인하고 그리퍼를 열어 개방 피드백을 확인한 뒤 위로 이탈합니다.
7. **해제·이탈 후 새 영상에서 목적지의 동일 물품을 확인**해야 SUCCESS입니다. 열기 명령 응답만으로 성공 처리하지 않습니다.
8. 실행 결과를 먼저 영속 기록에 저장하고, 최종 STORE/RETURN만 기존 DB 규격으로 기록합니다.

자세의 위치는 m, 방향은 단위 quaternion `[x,y,z,w]`입니다. 접근·들어 올리기·이탈은 base의 +Z 방향으로 설정 높이만큼 이동합니다.
이 기하가 맞는 설치인지, 툴 축과 수직 파지 조건, 물체 크기·그리퍼 형상·서랍 벽·현재 출발점까지 포함한 충돌 여부는 실제 경로 검사부에서 확인해야 합니다.
고정 트레이 중심을 무조건 놓기 위치로 쓰지 않습니다. 트레이와 임시 적치 공간도 현재 빈 슬롯 증거가 필요합니다.

## 파일 역할

| 파일 | 역할 |
| --- | --- |
| lockerbot_return_selection/item_transfer.py | 동작 검증·파지/이동 순서·ROS 목표/결과 변환·결과 기록 재시도 |
| lockerbot_return_selection/transfer_journal.py | 단계 ID/이벤트 ID 중복 방지, STARTED/확정 결과/임시 이동 원위치의 영속 보존 |
| item_transfer.json | 실행 허용과 실측 접근 높이·수직 파지 허용 각도·목적지 허용 오차 |
| check_item_transfer.py | 설정만 검사; ROS 클라이언트·동작 없음 |
| tests/test_item_transfer.py | 가짜 두산/RG2 서비스, 테스트 DB, 재시작, 실제 ROS 메시지 직렬화 검증 |

기존 `doosan_driver.py`의 서비스 호출·도달 확인·그리퍼 신호·정지 요청을 재사용합니다.
서랍 손잡이용 파지 폭과 소지품용 파지 폭을 분리하기 위해, 그리퍼 내부 함수에 선택적인 `close_command` 인자만 추가했습니다.
기존 고정 동작과 물품 동작은 **동일 driver 인스턴스의 잠금**을 공유합니다.

## 기본 설정

`item_transfer.json`의 기본값은 다음과 같습니다. 실물 값이 없어 임의 값을 채우지 않았습니다.

```json
{
  "schema_version": 1,
  "execution_enabled": false,
  "clearance_m": null,
  "max_vertical_tilt_degrees": null,
  "placement_tolerance_m": null
}
```

실행하려면 이 설정, robot_connection.json, doosan_driver.json의 실행 허용과 전체 robot_teaching.json이 모두 유효해야 합니다.
설정만 채워도 움직이지 않습니다. 아래 실제 연결 함수들과 명시적인 연결 허용이 필요합니다.
물품별 close_command는 확인한 파지 폭 문자열(0.1mm 단위 0~1100) 또는 `c`이며, force_limit_confirmed와 grasp_profile_confirmed도 필요합니다.
이 표시는 현장 확인 사항이지 실제 힘 측정값이 아닙니다. 기존 SetCommand에는 힘을 지정하는 필드가 없어 소프트웨어가 물품별 파지력을 자동 설정하지 않습니다.

## perception_node와 연결할 부분

공용 DetectItems/DetectedItem/ExecuteRobotStep/ItemResult는 변경하지 않았습니다.

- `detection_from_result(result)`로 기존 DetectItems 결과를 Observation으로 변환합니다.
- `TransferStep`은 기존 ExecuteRobotStep.Goal의 물품 이동 필드를 그대로 표현합니다. `transfer_step_from_goal(goal)`이 변환합니다.
- `ItemTransferExecutor.execute_goal(goal)`은 기존 ExecuteRobotStep.Result를 반환합니다. 결과가 확인되지 않은 채 실행된 최종 동작은 UNKNOWN ItemResult를 포함합니다.
- TEMP_MOVE/RESTORE는 최종 ItemResult를 만들지 않습니다.
- 같은 execute_goal 진입점에서 MOVE_NAMED_POSE/OPEN_DRAWER/CLOSE_DRAWER도 기존 고정 연결부로 전달합니다. 미확정/미저장 단계가 있으면 차단하고, 해당 층에 복원 대기 물품이 있으면 CLOSE_DRAWER를 차단합니다.
- `robot_executor_node.py`의 액션 서버가 이 진입점을 사용합니다. 고정 단계 시작/결과도 같은 영속 journal에 저장하여 재시작 후 중복 실행과 중단 단계 재실행을 차단합니다. 인증·인식·DB 등 조원별 실제 연결 방법은 협의 후 주입합니다.
- reached_pose_valid는 false입니다. 물품 이동 성공을 임의의 reached_pose로 꾸미지 않습니다.

다음 연결 함수는 조원 노드와 실제 환경이 준비되면 task manager/robot executor에서 제공합니다.

| 연결 함수 | 해야 하는 일 |
| --- | --- |
| resolve_context(step) | 최신 인증 세션, 기존 DB의 본인 물품 상태, 요청 source_location의 인식, 목적지 빈 슬롯, 실제 서랍 개방 상태, 확인한 파지 폭을 TransferContext로 반환 |
| transform_pose(pose, base_frame, tcp_frame) | 관측 시각의 TF와 카메라 보정·그리퍼 TCP 보정을 적용해 base에서 표현한 TCP 자세를 반환; 시각 유지 |
| validate_path(step, commands) | 실제 현재 위치부터 넘겨받은 직선 경로 전체의 권한·TF·IK·충돌·파지 조건 확인; OperationStatus 반환 |
| verify_placement(step, since, timeout) | 요청 target_location에서 since 이후 새로 촬영한 동일 물품의 Observation 반환; 작업 시간 제한 준수 |
| record_result(**payload) | 기존 Storage.record_item_result 또는 동일 규격의 기록부 호출 후, 원본 필드가 일치하는 저장 확인 이벤트 반환 |

resolve_context와 경로 검사는 이동을 발생시키면 안 됩니다. 외부 콜백은 제한 시간 내 완료해야 합니다.
실행부는 계획 후/집기 직전에 문맥을 다시 읽고, 각 이동 직전에 남은 경로를 다시 검사합니다.
집은 뒤에는 집기 영상의 유효 기간 대신 실제 파지 피드백을 확인하며, 해제 직전에는 적치 공간 증거·인증이 유효한지 확인합니다.

`context_from_storage(...)`가 기존 `list_items(user_id, stored_only=False)`를 읽는 기본 어댑터입니다.
인증을 먼저 확인한 뒤 DB를 조회하고, 임시 이동된 물품의 현재 위치는 journal의 이력으로 보완합니다.
인식 결과에 위치 필드가 따로 없으므로 요청한 서랍/트레이/버퍼의 결과인지 확인하여 전달하는 책임은 호출자에게 있습니다.
빈 슬롯은 `PlacementSlot(verified_empty=True, ...)`로 전달하되 물품 검출이 없다는 이유만으로 빈 공간을 확정하지 않습니다.
각 재조회에서 같은 확정된 관측·슬롯을 유지하고, 조건이 바뀌면 새 목표를 계획해야 합니다.

이미 준비된 실행부를 조립하는 형태는 다음과 같습니다. 함수 이름들은 실제 구현을 연결할 자리이며 성공을 무조건 반환하는 기본 함수는 없습니다.

```python
executor = ItemTransferExecutor(
    driver,                         # 고정 동작과 공유할 M0609/RG2 backend
    transfer_policy,
    journal=journal,                # TransferJournal: 동일 로봇에 하나의 지속 기록 사용
    resolve_context=resolve_live_context,
    transform_pose=transform_to_robot_tcp,
    validate_path=validate_actual_linear_paths,
    verify_placement=observe_destination_after_release,
    record_result=storage.record_item_result,
)
# 향후 기존 ExecuteRobotStep 서버의 콜백에서 호출:
result = executor.execute_goal(goal)
```

실제 ROS 클라이언트 생성까지 포함한 선택적 조립 함수는 `connect_item_executor(...)`입니다.
기본 allow_real_robot=false이고, 모든 설정·필수 연결·영속 기록·미확정 상태 검사를 통과하기 전에는 클라이언트를 만들지 않습니다.
노드 생성·spin·서버 시작·하드웨어 실행을 자동으로 하지 않습니다. 서비스 응답을 처리할 별도 executor thread와 callback group 구성은 기존 DOOSAN_DRIVER_GUIDE.md를 따릅니다.
이 함수는 이번 검증에서 실제 ROS 노드로 호출하지 않았습니다.

## 재시작·기록 재시도·복원

TransferJournal은 개발 폴더의 transfer_runs 아래 또는 /tmp 아래의 **새 폴더**로만 생성합니다.
기존 폴더는 create=False로 열며, 실행 기록이 없으면 재생성하지 않습니다. 원본 DB·Git 경로는 지정할 수 없습니다.
프로세스 잠금으로 동일 기록 폴더의 동시 사용을 차단합니다. 실제 통합에서는 같은 로봇에 계속 동일한 기록 폴더와 단일 서버/driver를 사용해야 합니다.

- 실행 전에 STARTED를 저장합니다. 중간 종료 후 이 표식만 있으면 같은 ID와 새 ID 모두 동작을 차단합니다. 기록 파일을 지워서 재실행하지 않고 실물 상태를 대조해야 합니다.
- 확정 결과가 남아 있으면 같은 단계 재전송은 그 결과만 반환합니다. replayed=true, started=false이며 새 조회·이동·DB 기록을 하지 않습니다.
- 같은 단계 ID의 내용 변경 또는 다른 단계의 결과 이벤트 ID 재사용은 거절합니다.
- DB 저장 실패 시 결과·이벤트 ID·발생 시각·expected_updated_at을 보존합니다. `executor.retry_records()`는 기록만 재시도합니다.
- DB 반영 후 응답이 유실되어도 원본 DB의 이벤트 중복 방지와 정확한 원본 재전송으로 기록을 한 건만 유지합니다.
- UNKNOWN 결과가 DB에 기록되어도 미확정 동작은 해소되지 않습니다. 기록 재시도도 STATE_UNKNOWN을 반환하고 새 동작은 계속 차단합니다.
- 파지 실패·통신 유실·떨어뜨림·적치 재인식 실패는 UNKNOWN으로 처리하며 자동 재집기·자동 해제·자동 복원을 하지 않습니다. 팔 정지 요청은 응답 여부를 보고하며 물리 정지 완료로 간주하지 않습니다.
- 해제 후 이탈에 실패하여 목적지 영상 확인을 못 한 경우도 UNKNOWN입니다. 실제로 놓였을 가능성이 있으므로 다시 반환하지 않습니다.
- TEMP_MOVE 성공 시 원래 층·위치·base/TCP 자세를 보존합니다. RESTORE는 그 자세에만 허용하며 원래 자리가 현재 비어 있다는 새 증거도 필요합니다.
- 임시 적치된 물품 자체가 반환 대상이면 버퍼에서 RETURN_ITEM으로 반환할 수 있습니다. 성공하면 복원 대기에서 제거합니다.
- `journal.pending_restorations()`로 미복원 물품을 확인할 수 있습니다. 통합 서버는 위의 execute_goal을 통해 서랍 동작도 전달하여 복원 대기/미확정 차단을 우회하지 않아야 합니다.

기존 recover_records.py는 **이전 시뮬레이터 전용**입니다. 이 실행부의 SQLite journal은 ItemTransferExecutor.retry_records()로 복구합니다.
재시작 시 드라이버 없이 기록만 복구하려면 인식/TF 연결을 생략하고 비활성 설정으로 생성해도 retry_records()를 사용할 수 있습니다. driver는 생성만으로 통신하지 않는 기존 DoosanRG2Backend 객체를 전달합니다.

## 직접 검증

```bash
cd "/path/to/lockerbot/return_selection_dev"
pwd -P
python3 check_item_transfer.py
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s tests -p test_item_transfer.py -v
bash run_tests.sh --ros
```

기본 checker의 STATE_UNKNOWN·종료 코드 1은 비활성/미입력 상태를 정상 차단한 결과입니다.
일반 테스트의 ROS 타입 미설치 skip은 --ros 검증에서 실제 생성된 메시지 타입으로 검사합니다.
--ros는 원본 인터페이스 소스와 새 실행 노드를 /tmp에 복사해 빌드합니다. 테스트 요청·실행 노드·가짜 서비스 노드 간 localhost ROS 통신도 검증합니다. 실제 로봇 드라이버를 시작하거나 장비에 연결하지 않습니다.

실물 통합에는 실제 TF/경로 검사·신선한 개별 물품 인식·빈 슬롯/적치 확인·물품별 파지 조건·장비 설정과 현장 동작 검증이 남아 있습니다.
좌표만 입력하면 전체 자동 반환이 검증된 상태는 아닙니다.
