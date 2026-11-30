# 메인 executor와 실제 환경 연결부

이 연결부는 **외출·퇴근·수납을 관리하는 메인 executor와 기존 잡기·놓기 코드를 한 경로로 묶습니다.** 기본값은 실행 비활성입니다. 이번 검증은 임시 DB와 가짜 ROS 서비스만 사용했습니다.

## 동작 순서

```text
task_manager의 인증된 요청
  → LiveWorkflowRuntime.execute_full_task()
    → MainExecutor: 외출 / 퇴근 / 수납의 전체 순서 관리
      → ROS GetItems: 사용자 물품과 1·2층 위치 조회
      → ItemTransferExecutor.execute_static(): 서랍 열기 / 카메라 관측 자세 이동
      → ROS DetectItems: 해당 위치의 물품 확인
      → ItemTransferExecutor.execute(): 기존 실제 집기·이동·놓기·복원 함수
        → DoosanRG2Backend → 기존 두산 ROS 서비스
        → 기존 /onrobot/sendCommand → 기존 OnRobot 드라이버 → RG2
        ← 기존 /onrobot/status: 실제 개방 폭·busy·grip 확인
      → ROS DetectItems: 놓은 뒤 목적지에서 같은 물품을 새로 확인
      → ROS RecordItemResult: 물품별 확정 결과 저장
      → 필요한 물품 복원 / 서랍 닫기 / 전체 결과 반환
```

메인과 물품 실행부는 **같은 인스턴스·같은 영속 journal**을 공유합니다. 새로운 Modbus 연결이나 별도 집기 코드를 추가하지 않았습니다. 서비스 응답이 성공이어도 실제 파지·도달·목적지 인식이 확인되어야 물품 반환 성공입니다.

### 외출: “차키 줘”

1. 신뢰할 수 있는 세션 저장소에서 현재 사용자 인증을 확인합니다.
2. DB에서 차키가 본인 물품이며 1층에 보관 중인지 확인합니다.
3. 1층 서랍을 열고 기본 관측 위치에서 차키를 찾습니다.
4. 가려졌으면 45도 → 60도 관측을 먼저 수행합니다.
5. 그래도 없으면 기본 위치로 돌아와, 확인된 위쪽 물품을 빈 임시 적치 공간으로 옮깁니다. 다시 관측하고 차키를 찾습니다.
6. 기존 파지 실행부가 차키를 집어 빈 트레이 공간에 놓고, 트레이에서 차키를 다시 확인합니다.
7. 차키의 `RETURN / SUCCESS`를 DB에 기록하고, 먼저 옮긴 물품을 복원한 뒤 서랍을 닫습니다.

### 퇴근: “퇴근할 거야”

선정 정책에 따라 출입증도 반환 대상에 포함합니다. 출입증은 2층 사물함 상단의 `badge-slot:<ID>` 카드 홀더 전용 어댑터로 반환하고, 소지품만 DB의 1·2층 정보를 따라 서랍을 개폐합니다. 카드만 반환할 때는 서랍을 열지 않습니다. 차키를 반환했더라도 **출입증을 못 찾으면 전체 성공이 아닙니다.** 설정과 담당 경계는 [카드 홀더 안내](CARD_HOLDER_GUIDE.md)를 참고하세요.

### 수납: 트레이의 이어폰을 2층에 보관

본인 소지품이 트레이에 실제로 있는지 확인한 뒤, 2층 서랍을 열고 비어 있는 슬롯 증거를 받습니다. 트레이 물품과 빈 공간을 새로 확인하고 기존 집기·놓기 실행부로 이동합니다. 목적지 인식까지 성공하면 `STORE / SUCCESS`와 2층 위치를 DB에 기록한 뒤 서랍을 닫습니다.

## 파일 역할

| 파일 | 역할 |
| --- | --- |
| `live_workflow.json` | 전체 실행 허용 여부와 기존 DB·인식 ROS 연결 이름. 기본 `false` |
| `lockerbot_return_selection/live_workflow.py` | 메인·물품·드라이버를 한 번 조립하고 인증·동시 실행·기록 복구를 관리 |
| `lockerbot_return_selection/ros_workflow_transport.py` | 기존 DB 서비스와 DetectItems action을 호출하고 이번 업무의 인식·빈 공간 증거를 공유 |
| `lockerbot_return_selection/main_executor.py` | 기존 외출·퇴근·수납 순서와 측면 관측·가림 물품 이동·복원 |
| `lockerbot_return_selection/item_transfer.py` | 기존 실제 집기·이동·놓기 실행 및 중복 방지. 이번에 드라이버 없는 기록 복구도 지원 |
| `lockerbot_return_selection/ros_driver_transport.py` | 기존 두산 서비스와 OnRobot 명령·상태 연결 |
| `tests/test_live_workflow.py` | 실제 ROS 타입을 사용하는 가짜 서비스 기반 전체 업무 검사 |
| `check_live_workflow.py` | ROS를 시작하지 않는 기본 비활성 확인 도구 |

기존 `lockerbot`, 공용 ROS 메시지·서비스·action, perception_node, LLM, STT는 수정하지 않았습니다.

## 조원 코드와 연결할 곳

기존 공용 연결 이름은 다음과 같습니다. 이름이 다르면 `live_workflow.json`에서 변경합니다.

| 연결 | 타입 / 기본 이름 |
| --- | --- |
| 사용자 물품 조회 | `GetItems` / `/lockerbot/storage/get_items` |
| 물품 결과 기록 | `RecordItemResult` / `/lockerbot/storage/record_item_result` |
| 물품 인식 | `DetectItems` / `/lockerbot/detect_items` |
| 로봇·그리퍼 | 기존 `doosan_driver.json`의 namespace·service·status 설정 |

`DetectItems`의 현재 공용 타입에는 빈 슬롯과 가림 물품 관계가 없습니다. 따라서 해당 필드를 임의로 추가하지 않고 아래 내부 함수를 주입합니다. **미검출 결과만으로 빈 공간을 만들거나 물품 종류로 개인 물품 ID를 추정하면 안 됩니다.**

| 주입 함수 | 입력 → 반환 |
| --- | --- |
| `session_provider(session_id)` | task_manager의 현재 세션 → `AuthenticatedSession`. 해제·만료 세션 거절 |
| `slot_provider(session, locations, item_id=..., preferred_pose=...)` | 요청 위치 → 실제로 비어 있음이 확인된 `PlacementSlot` 목록. 관측 시각·유효 기간 포함 |
| `blocker_provider(query, batch)` | 현재 인식 요청·결과 → 확인된 위쪽 물품의 `SearchCandidate` 목록. 근거가 없으면 빈 목록 |
| `grasp_profile(item)` | DB의 `ItemSnapshot` → `(close_command, confirmed)`. 물품별 파지 폭·조건을 확인해야 함 |
| `transform_pose(pose, base_frame, tcp_frame)` | 카메라 집기 자세 → 실측 TF로 변환한 `Pose`. 관측 시각 유지 |
| `validate_path(step, commands)` | 실제 명령 경로 전체 → `OperationStatus`. 현재 로봇 상태·권한·TF·IK·충돌 확인 |

인식 노드에는 물품별 고유 ID, 유효한 집기 자세, 관측 시각·유효 기간이 필요합니다. 라벨만 받는 경우 그 결과를 그대로 집기 명령으로 사용하지 않습니다. 빈 공간과 가림 증거가 준비되지 않았으면 실행을 연결하지 않거나, 증거가 없다는 결과를 반환해 차단합니다.

### task_manager에서 호출하는 형태

아래 코드는 연결 지점을 보여주는 예시입니다. `registry`, `perception_bridge`, `robot_bridge`는 조원 코드가 제공해야 하는 객체이며, 이 프로젝트에서 가짜 구현을 실제 연결 기본값으로 넣지 않습니다.

```python
from lockerbot_return_selection.live_workflow import LiveWorkflowRuntime, load_live_workflow_settings
from lockerbot_return_selection.selection import ReturnRequest
from lockerbot_return_selection.store_planning import StoreRequest

runtime = LiveWorkflowRuntime(
    node,
    settings=load_live_workflow_settings(config_root / "live_workflow.json"),
    teaching=teaching, connection_policy=connection_policy,
    driver_settings=driver_settings, transfer_policy=transfer_policy,
    journal=journal,
    session_provider=registry.get_verified_session,
    slot_provider=perception_bridge.confirmed_empty_slots,
    blocker_provider=perception_bridge.visible_top_objects,
    grasp_profile=robot_bridge.confirmed_grasp_profile,
    transform_pose=robot_bridge.transform_pose,
    validate_path=robot_bridge.validate_path,
    allow_real_robot=False,  # 배포 기본값. 현장 준비가 끝나기 전 변경하지 않음
)

# 기존 task_manager worker에서 호출. ROS executor는 별도 스레드에서 spin 중이어야 함.
report = runtime.execute_full_task(
    ReturnRequest(session_id, "outing-001", "GO_OUT", ("key-1",), timeout_seconds=60.)
)
report = runtime.execute_full_task(
    ReturnRequest(session_id, "checkout-001", "CHECK_OUT", ("key-1",), timeout_seconds=90.)
)
report = runtime.execute_full_task(
    StoreRequest(session_id, "store-001", ("ear-1",), timeout_seconds=60.),
    preferred_levels={"ear-1": 2},
)
```

각 요청 예시는 독립적인 상황을 가정합니다. 퇴근 직전에 이미 트레이로 반환한 차키를 서랍에서 다시 집는 동작은 실행하지 않습니다. 결과는 `report.status`, `completed_item_ids`, `unresolved_item_ids`, `item_results`, `open_drawer_locations` 등으로 확인합니다.

이 클래스는 조원 task_manager가 호출할 연결 객체이며 새 전체 업무 action 서버를 자동으로 띄우지 않습니다. 기존 `ExecuteTask`의 외출·퇴근 goal은 `ros_adapter.request_from_goal()`로 바꿔 전달할 수 있습니다. 공용 `ExecuteTask`에는 `STORE`가 없으므로 수납은 위의 내부 `StoreRequest` API로 호출하고, 외부 수납 요청의 공용 타입은 팀에서 합의해야 합니다. 기존 `CHECK_IN` 의미를 임의로 바꾸지 않았습니다.

동일 로봇에 별도 활성 `RobotExecutorServer`를 띄워 이 메인을 우회하면 안 됩니다. 한 로봇은 메인·물품 실행부·journal을 하나씩 공유합니다. 호출 스레드 외에 ROS 콜백을 처리할 worker를 충분히 둬야 합니다. 이 연결부는 `rclpy.init()`, spin, 제조사 bringup을 대신하지 않습니다.

## 비활성 및 좌표 검사

- `live_workflow.json`의 `execution_enabled=false`이면 ROS 클라이언트를 하나도 만들지 않습니다.
- 전체 실행 설정뿐 아니라 기존 `robot_connection.json`, `doosan_driver.json`, `item_transfer.json`의 실행 허용과 명시적 `allow_real_robot=True`가 모두 필요합니다.
- 1·2층 손잡이·기본/45도/60도 관측·트레이·임시 적치 자세, base/TCP, 작업 범위, 속도, 파지 조건이 미완료면 차단합니다.
- 기존 OnRobot 서비스·상태 방식을 사용하며, 직접 Modbus 연결로 자동 전환하지 않습니다.
- 코드 연결을 마쳤다는 뜻이지 실물 검증을 마쳤다는 뜻은 아닙니다. 실제 TF·경로·빈 슬롯 증거·파지 조건과 제조사 드라이버 확인이 필요합니다.

## 저장 실패와 재시작

정상 실행 중에는 `runtime.retry_records(session_id)`가 기존 journal의 **동일 event_id·동일 payload**만 재전송합니다. 성공한 물품을 다시 잡지 않습니다. 저장은 됐는데 응답만 유실된 경우도 기존 저장 노드의 event_id 중복 검사로 기록을 한 번만 남깁니다.

프로그램을 다시 시작했을 때 미저장 결과가 있으면 일반 실행 연결은 막힙니다. 같은 영속 journal을 열고 **기록 복구 전용** 연결을 만들 수 있습니다.

```python
recovery = LiveWorkflowRuntime(
    node,
    settings=load_live_workflow_settings(config_root / "live_workflow.json"),
    journal=journal,  # 이전 실행과 같은 경로, TransferJournal(..., create=False)
    session_provider=registry.get_verified_session,
    record_only=True,
)
status = recovery.retry_records(session_id)
```

이 모드에는 로봇·그리퍼·인식 action 연결이 없습니다. 전체 동작 API와 물품 실행부를 직접 호출해도 이동은 차단합니다. 다른 사용자의 미저장 결과는 현재 사용자 인증으로 저장할 수 없습니다. 서랍 개방·복원 대기·중단 상태가 남았으면 기록 복구 후에도 `STATE_UNKNOWN`으로 유지하며 실물 확인 없이 자동 재개하지 않습니다.

journal은 최초 한 번만 명시적으로 생성하고, 재시작 때 같은 경로로 다시 엽니다. 운영에서는 재부팅으로 지워질 수 있는 `/tmp` 대신 이 개발 패키지의 `transfer_runs` 아래 영속 경로를 사용하세요. 연결부는 운영 DB를 직접 열거나 초기화하지 않습니다.

종료할 때는 새 요청 수락을 먼저 멈추고, 진행 중인 전체 업무와 ROS 콜백을 기존 draining executor로 종료한 다음 `runtime.close()` → 노드/컨텍스트 → journal 순서로 정리합니다. 실행 중 `close()`는 거절됩니다.

## 직접 확인하기

터미널에서 먼저 위치를 확인합니다.

```bash
cd '/home/rokey/Documents/ChatGPT/ROKEY 협동로봇 2 2/return_selection_dev'
pwd
python3 check_live_workflow.py
```

기본 결과는 `execution_enabled=false`, `service_clients_created=0`, `robot_motion_executed=false`입니다. 이 확인 도구는 설정이 바뀌어 있어도 실제 연결을 시작하지 않습니다.

ROS 통합 검사는 다음과 같습니다.

```bash
bash run_tests.sh --ros
```

원본 공용 타입은 `/tmp` 복사본에서 빌드하며 테스트 서비스는 무작위 `/test_live_*` 이름만 사용합니다. 실제 로봇·그리퍼·카메라 노드를 띄우지 않습니다. ROS를 source하지 않은 일반 Python 검사에서는 ROS 통합 항목이 skip될 수 있으므로 전체 흐름 검증에는 `--ros`를 사용합니다. 호스트에 설치하지 않은 Modbus 관련 검사는 별도로 skip될 수 있으며, 기존 Docker 검사로 확인할 수 있습니다.

검사 항목은 정상 외출·퇴근·2층 수납, 필수 출입증 누락, 측면 관측과 가림 물품 이동·복원, 부분 실패, 같은 요청의 중복 실행 방지, DB 응답 유실 후 재시작·기록 복구, 인증 해제, 티칭 누락·일부 누락·작업 범위 초과 차단입니다. 백그라운드 예외·미회수 Future·종료 객체 정리 오류도 실패로 처리합니다.
