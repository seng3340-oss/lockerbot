# STEP 6-4 — 공통 정지 및 안전 잠금

## 목적
기존 STEP 6-3의 예외 판단 결과를 공통 잠금과 정지 요청으로 연결한다. 실제 장비 안전 기능을 대체하지 않으며, 모듈 자체는 ROS2 노드나 장비 연결을 시작하지 않는다. 기존 파일을 변경하지 않는다.

## 파일 및 실행
- `lockerbot_return_selection/safety_stop.py`: 신규 명령 차단, 정지 요청, 상태 조회, 관리자 호출/기록 콜백.
- `tests/test_safety_stop_step64.py`: STEP 6-3의 `Decision`을 포함한 가상 통신 시험.

```bash
cd /workspace/lockerbot/return_selection_dev
source /opt/ros/jazzy/setup.bash
PYTHONPATH="$PWD" python3 -m unittest discover -s tests -p test_safety_stop_step64.py -v
```

## 호출 의도 및 규격
- `SafetyStop(transport, settings, notify_admin=..., record=...)`: 실행기 전체에 하나만 주입할 예정. 기존 `transport.call(key, fields, timeout)` 인터페이스 재사용.
- `apply_decision(decision)`: STEP 6-3의 `stop_required`, `lock_required`를 적용. 재시도 판단 자체는 기존 관리자가 담당한다.
- `submit_command(submit, ...)`: 잠금 확인과 **즉시 반환하는 비동기 전송**을 직렬화한다. 서비스 응답 대기나 실제 동작 완료 대기를 이 함수 내부에 넣지 않는다.
- `trip(exception_id)`: 잠금 활성화 → 정지 요청 1회 → 제어기 상태 확인. 중복 요청은 새 정지 명령을 보내지 않는다. 다른 스레드 처리 중에는 CHECKING 결과가 반환될 수 있다.
- `diagnose_once()`: 정지 요청 이후 상태 읽기만 추가 1회 허용. 재이동/정지 재전송 없음.
- `snapshot()`, `blocked`: 현재 결과 및 잠금 상태 조회. 잠금 해제 API는 없다.

| 확인 항목 | 초기 가상 시험값 / 의미 |
|---|---|
| stop_mode | 테스트 1 (기존 코드 값); 실물 설정은 매뉴얼과 팀 정책 검증 후 명시 주입 |
| request_timeout_sec | 기본 1초 |
| confirmation_timeout_sec | 기본 3초 |
| poll_interval_sec | 기본 0.1초 |
| consecutive_idle_samples | 기본 2회 |
| CONTROLLER_IDLE | CheckMotion=0, GetRobotState=1 연속 확인; 물리적 안전 인증이 아님 |
| UNCONFIRMED | 확인 실패, 보호 정지 등; 잠금 유지 |

정지 응답 `stop_ack`와 제어기 IDLE 확인 `stop_confirmed`는 독립 정보다. 응답 실패 후 IDLE이 보고되더라도 정지 명령이 실제 실행되었다는 증거는 아니다. 관리자 알림 콜백은 실제 채널 연동 후 True를 반환해야 전달 성공으로 기록한다. 기록/알림 실패에도 잠금을 유지한다. 알림/기록 콜백은 중복에 안전하고 제한 시간 내 반환하도록 연결해야 한다.

## STEP 6-6 실물 연계 전 필수 조건
- 기존 MainExecutor, ItemTransferExecutor, DoosanRG2Backend, 카드 V5 모두 같은 명령 승인 경로와 잠금을 공유해야 한다. 현재는 독립 모듈이며 기존 경로는 아직 차단되지 않는다.
- 정지 통신 경로는 이동 완료 잠금과 분리하고, 전송 후 미결 명령/지연 실행 및 취소 경쟁을 검증한다. 이미 제출된 요청은 자동으로 취소되지 않는다.
- 정지 확인은 제어기 상태 보고 기반이며 실제 기계 정지/안전 상태 확인을 대신하지 않는다. 제어기 자체 안전 설정과 비상 정지를 유지한다.
- 프로세스 재시작 시 잠금은 메모리에서 사라지므로 기존 TransferJournal 미확정 작업 차단과 시작 승인 정책에 연결해야 한다. 자동 재가동, 자동 보호 정지 해제, 자동 그리퍼 개방은 금지한다.
- 관리자 실제 호출 및 기록 저장은 기존 UI/로그에 연결할 때 검증한다. 실물 정지 모드, 제한 시간 및 정지 확인은 아직 미검증이다.
