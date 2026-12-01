# ROS 실행 노드 연결

`RobotExecutorServer`가 기존 `ExecuteRobotStep` 액션을 받아 **동일한 `ItemTransferExecutor.execute_goal()`**로 고정 동작과 물품 동작을 전달하고, 기존 Result를 돌려줍니다. 기존 공용 메시지와 원본 워크스페이스는 변경하지 않습니다.

종료 시에는 close_admission으로 새 목표를 막고, create_draining_executor로 콜백과 worker를 마친 뒤 서버·노드·context를 해제합니다. 실행 중 목표를 강제 취소하거나 객체부터 파괴하지 않습니다. SIGINT/SIGTERM, 종료 시간 초과, 종료 경고 검출 방법은 [ROS_SHUTDOWN_GUIDE.md](ROS_SHUTDOWN_GUIDE.md)를 참고하세요.

## 기본 실행

ROS 2 Jazzy와 기존 `lockerbot_interfaces`를 빌드한 환경을 source한 뒤 개발 폴더에서 실행합니다.

```bash
pwd -P
python3 robot_executor_node.py
```

- 노드 이름: `robot_executor_node`
- 기본 액션: `/lockerbot/execute_robot_step` (기존 문서의 이름)
- **기본 실행 비활성**. 드라이버·그리퍼 클라이언트와 업무 DB를 만들지 않습니다.
- 형식이 유효한 요청은 접수한 뒤 `STATE_UNKNOWN` + ROS `ABORTED`로 반환합니다. 잘못된 필수 입력과 지원하지 않는 operation은 접수 자체를 거절합니다.
- 실행 활성화 ROS 파라미터/CLI 옵션은 제공하지 않습니다. 실제 연결 없이 파라미터 하나로 활성화되지 않습니다.
- 액션 이름은 ROS remap으로 바꿀 수 있습니다. 팀과 서비스 연결 규약을 확정했다는 의미는 아닙니다.

이 폴더는 `ament_python` 패키지이기도 합니다. 추후 팀 워크스페이스에 배치하여 빌드한 환경에서는 다음 진입점을 사용합니다.

```bash
ros2 run lockerbot_return_selection robot_executor_node
```

기본 노드에는 실제 인증/인식/DB/TF 연결이 없으므로 위 실행도 비활성입니다. 배포 JSON의 비활성·미티칭 값은 유지했습니다.

## 통합 검증

```bash
bash run_tests.sh --ros
```

스크립트가 원본 인터페이스·필요한 제조사 서비스 타입·새 Python 패키지를 `/tmp`에 복사하여 빌드합니다. 원본 소스를 수정하지 않습니다. 실제 제조사 드라이버를 실행하지 않습니다.

새 통합 테스트는 localhost DDS와 테스트 전용 domain, 매 실행 고유 `/test_executor_<uuid>/...` 이름을 사용합니다. 임시 요청 클라이언트와 실행 노드, 가짜 서비스 노드를 함께 spin하여 다음을 확인합니다.

테스트 셸에서는 기존 외부 `ROS_DISCOVERY_SERVER`·`ROS_SUPER_CLIENT`·`ROS_STATIC_PEERS`를 제외하고 localhost 발견만 사용합니다. 사용자 PC의 영구 ROS 설정은 바꾸지 않습니다. ROS 로그도 `/tmp`에 저장합니다.

- 정상 반환의 ROS 액션 결과, 피드백, 목적지 확인 및 임시 SQLite DB 저장
- 필수 입력 누락, 인증 만료와 실행 직전 재검사, 물품 인식 누락
- DB 장애: 물품 `SUCCESS` 결과 보존, 전체 `STORAGE_ERROR`, 물리 이동 없이 기록만 재시도
- 서비스 없음과 이동 응답 지연: 자동 재요청 방지, `UNKNOWN` 결과와 정지 요청
- 활성 목표 중 새 목표 거절, 취소 요청 거절 후 원래 목표 결과 반환
- 실행부/기록부를 다시 열었을 때 완료 목표 재현 및 중단 목표 차단
- 임시 이동 물품 복원 전 서랍 닫기 차단

재시작 테스트는 액션 서버와 실행부의 재생성·실행 기록 재개를 검증합니다. 실물 프로세스 강제 종료나 로봇 상태 복원 시험은 아닙니다. 가짜 서비스 연결부에서만 테스트 설정을 활성화하며 실제 JSON은 읽기 상태로 유지합니다.

2026-11-30 검증 결과: ROS 패키지 4개 빌드와 설치된 기본 실행 파일의 별도 프로세스 요청·정상 종료를 확인했습니다. 실제 ROS 타입을 포함한 전체 **377개 테스트가 모두 통과**했습니다(건너뜀 없음). 새 실행 노드/고정 동작 기록 검증은 27개입니다. 정상·누락·부분 실패·통신 실패·DB 실패·중복·재시작을 포함하며 실제 로봇과 그리퍼는 접속하거나 움직이지 않았습니다.

## 협의 후 연결할 지점

세션·perception·STT·LLM 노드를 대신 구현하지 않습니다. 조원 연결 규약이 정해지면 다음 조립 지점을 연결합니다.

```python
# 인터페이스 예시. 실제 인증·TF·경로·인식·DB 함수 구현은 별도입니다.
from lockerbot_return_selection.robot_executor_node import RobotExecutorServer

server = RobotExecutorServer(
    existing_ros_node,
    item_executor=shared_item_executor,
    execution_enabled=True,
    validate_goal=validate_live_goal,
    action_name="/lockerbot/execute_robot_step",
)
```

`shared_item_executor`는 기존 `ItemTransferExecutor` 인스턴스입니다. 고정/물품 동작을 같은 인스턴스로 보내야 하나의 driver, 실행 잠금, 미확정 차단과 복원 대기 이력을 공유합니다. 이 예시의 `True`만으로 실제 드라이버나 미입력 좌표를 자동 생성하지 않습니다. 실행부의 기존 모든 활성화·티칭·인식·파지·경로·적치 확인 검사를 유지합니다.

| 연결 | 역할 / 현재 상태 |
| --- | --- |
| `validate_goal(goal) -> OperationStatus` | 접수 시와 실행 직전의 읽기 전용 인증·소유자·요청 검사. 실제 세션 조회 방법은 협의 대기. 반환 상태가 OK가 아니면 차단 |
| `resolve_context(step)` | 기존 실행부의 최신 인증·DB·인식·빈 슬롯·서랍 상태 연결. 실제 노드/API는 협의 대기 |
| `transform_pose`, `validate_path` | 실제 관측 시각 TF·TCP와 경로 검사. 실물 연결 대기 |
| `verify_placement` | 해제·이탈 후 목적지의 동일 물품 확인. 인식 연결 대기 |
| `record_result` | 기존 DB 규격의 저장 확인 이벤트 반환. 기록 담당과 연결 방법 협의 대기 |

`validate_goal`은 목표에 든 user/session 값을 신뢰해서 OK를 반환하면 안 됩니다. 신뢰할 수 있는 최신 세션에서 확인하며, 동작/DB 쓰기 없이 짧고 제한된 시간 안에 반환해야 합니다. 물품 실행부의 실행 중 재검사는 별도로 계속 수행합니다.

ROS 거절 응답에는 `OperationStatus`가 없습니다. 입력 오류·BUSY·접수 단계 인증 실패는 `accepted=false`이며 로그에 설명을 남깁니다. 접수 후 재검사 실패는 기존 Result 상태로 반환합니다. 성공은 ROS `SUCCEEDED`, 실패는 `ABORTED`이며 DB 오류/부분 실패의 기존 `has_item_result`와 `item_result`를 그대로 보존합니다. `reached_pose_valid`는 실제 도달 자세를 별도로 확인하지 않는 한 false입니다.

피드백은 `VALIDATING → EXECUTING → COMPLETED/FAILED`입니다. 내부 파지 단계별 실시간 피드백은 아직 연결하지 않았습니다. 진행 중에는 진행률 -1(산출 불가), 전체 성공에서만 1을 보냅니다.

## 동시 실행·취소·복구

목표를 접수할 때 실행 자리를 확보하며 하나의 목표만 허용합니다. 대기열 없이 다음 목표와 실행 중 중복 목표를 거절합니다. 완료된 목표를 새 ROS UUID로 보내도 같은 세션/task/step 및 동일 내용은 실행부 기록에서 이전 결과를 재현하고 물리 동작을 반복하지 않습니다. 다른 내용으로 같은 ID를 재사용하면 `EVENT_CONFLICT`입니다.

기존 고정 동작의 메모리 기록에 더해 같은 `TransferJournal`에 고정 단계 시작/완료도 저장합니다. 물품 단계와 동일한 식별자 공간을 사용합니다. 고정 단계가 시작된 뒤 종료되거나 결과 저장에 실패하면 재시작 후 자동 실행을 차단합니다. 동작 전 검사 실패는 다른 새 목표의 실행을 막는 미확정 동작으로 저장하지 않습니다. 고정 단계의 도중 실패는 실물 확인 전 차단을 유지합니다.

현재 실행부에는 협조적 취소와 안전 정지 완료를 결과에 연결하는 프로토콜이 없습니다. 따라서 **ROS 취소는 거절**합니다. 취소 거절은 로봇 정지를 의미하지 않습니다. 클라이언트는 원래 목표의 최종 결과를 확인해야 합니다. 이미 완료한 물품 결과를 취소하거나 자동 원복하지 않습니다. 안전한 취소 지원은 팀 규약과 실행부 변경 후 별도 구현합니다.

확인할 수 없는 실행부 예외는 `STATE_UNKNOWN`으로 반환하고 그 서버 인스턴스의 새 접수를 차단합니다. 영속 STARTED/미확정/미저장 기록은 기존 journal이 보존합니다. 예외 후 실물 확인 절차와 명시적 해제 도구는 이번 범위에 포함하지 않습니다.

실행 노드는 최소 2스레드 `MultiThreadedExecutor`에서 spin해야 합니다(기본 진입점은 4스레드). 액션 콜백은 reentrant group이며 하위 서비스 응답/그리퍼 피드백도 다른 또는 reentrant group에서 처리해야 합니다. 단일 스레드나 같은 mutually exclusive group으로 막으면 서비스 응답을 처리할 수 없습니다.

`retry_records()`는 자동 실행하거나 새 ROS 서비스로 노출하지 않았습니다. 통합 관리자가 실행부의 이 메서드를 명시적으로 호출하며 물품 이동 없이 기록만 복구합니다. 이전 시뮬레이터용 `recover_records.py`와 혼용하지 않습니다. 종료 시 활성 콜백을 끝낸 뒤 server, driver transport, journal과 node를 정리하는 책임은 통합 호출자에게 있습니다.

설치된 기본 노드는 상대 경로로 장비 설정/저장소를 추정하지 않습니다. 실물 통합 코드에서는 기존 소스 배치 기준으로 확인한 teaching/policy와 명시적인 기록 경로를 전달해야 합니다. 현재 기록부의 지원 경로와 파일 배치 제약은 `ITEM_TRANSFER_GUIDE.md`를 따릅니다.
