# STEP 6-5 — 힘·토크 및 이동 상태 감시

## 목적과 범위

가벼운 소지품의 존재 여부는 하중이 아닌 RG2 파지 폭/Grip으로 판단한다. 힘(N), 토크(N·m)는 이동 중 예상하지 못한 외력 및 서랍/카드/밀기 저항을 감지하는 데 사용한다. 두 벡터의 크기는 각각 계산하며 서로 합산하지 않는다. **본 모듈은 가상 통신 시험용이며 안전 인증 기능이 아니다.** 실제 로봇에 연결하지 않는다.

## 파일 구조와 설치

- `lockerbot_return_selection/motion_monitor.py`: 한 감시 주기 읽기, 이상 분류, 기존 예외 관리/정지 호출.
- `config/motion_monitor_test.yaml`: 가상 시험용 설정. 기존 `safety_policy.yaml`의 미확정 실물 제한값은 변경하지 않는다.
- `tests/test_motion_monitor_step65.py`: 가상 ROS 서비스, RG2 데이터 및 기존 모듈을 연결한 단위 시험.

기존 STEP 6-2~4 파일이 필요하다. Docker `/workspace/lockerbot`에서 ZIP을 풀고 다음 명령을 실행한다. 새 라이브러리는 필요하지 않다.

```bash
cd /workspace/lockerbot/return_selection_dev
source /opt/ros/jazzy/setup.bash
PYTHONPATH="$PWD" python3 -m unittest discover -s tests -p test_motion_monitor_step65.py -v
```

## 함수 및 연결 계약

| 함수 | 작성 의도 / 조건 | 결과 |
|---|---|---|
| `load_motion_policy(path)` | 가상 설정의 프로필/시간/제한값 유효성 검사; 실물 활성화 거부 | 설정 dict |
| `MotionMonitor(...)` | 기존 ExceptionManager, SafetyStop 및 grip 정책을 한 실행기에서 공유 | 감시 객체 |
| `poll(ctx, profile, object_class=None, holding=False)` | 명령 제출 직후부터 완료 확인까지 호출자가 반복 호출. 파지 상태는 명시 | `MonitorResult` |

`transport.call(key, fields, timeout)`는 STEP 6-4와 동일한 통신 계약이며, 실제 서비스 타입 연결은 STEP 6-6에서 수행한다. `read_grip(timeout)`는 단일 Modbus 소유자로부터 `(RG2Sample, safety_ok)`를 반환하는 콜백이다. 별도 Modbus 연결이나 쓰기 명령을 생성하지 않는다. `safety_ok`는 실제 상태 해석을 마친 호출자가 결정해야 하며 원시 레지스터 0을 정상으로 가정하지 않는다.

## 상태 감시 순서

공통 잠금 확인 → 제한 시간 확인 → GetRobotState → CheckMotion → GetToolForce(ref=0) → 힘/토크 각각 판정 → 파지 중이면 RG2 폭/Busy/Grip 검사 → 결과 반환. 정상 결과는 이번 주기의 정상 판정일 뿐 동작 완료가 아니다. 목표 위치 도달 검증은 기존 Executor 담당이다.

| 상황 | 예외 ID |
|---|---|
| 일반 힘/토크 초과 | RB-06 / RB-07 |
| 밀기 저항 | OR-05 |
| 카드 인출 저항 | CD-07 |
| 서랍 개방/폐쇄 저항 | DR-02 / DR-03 |
| 물품/카드 이탈 | GR-06 / CD-08 |
| 보호 또는 비상정지 상태 | RB-08 / RB-09 |
| 로봇 / RG2 읽기 실패 | SY-01 / SY-02 |
| RG2 데이터 이상 | GR-10 |
| 작업 제한 시간 초과 | RB-05 |

이상 감지 시 기존 `ExceptionManager.handle_exception()` 및 `SafetyStop.apply_decision()`을 사용한다. 진단 정책의 1회 재시도는 `diagnose_once()`의 상태 읽기만 수행한다. 이동 재실행은 금지한다. 정책 처리 오류에도 정지 요청을 시도한다. 기록 콜백은 정지 처리 이후 호출하며 관리자 통지는 기존 SafetyStop 콜백으로 전달한다. 실제 관리자 채널은 미연결이다.

## 시험 설정 (실물 적용 금지)

- 일반 이동, 접근, 물품 이송, 카드 인계: 10 N / 2 N·m.
- 물품 밀기, 서랍 개폐: 20 N / 3 N·m.
- 읽기 요청 제한 0.25초, 주기 전체 제한 1초, 호출 간격 제안 0.1초. 실제 주기는 서비스 지연에 의존한다. 통신부가 timeout을 준수해야 하며 별도 watchdog은 없다.
- 가상 시험 `ref=0` 사용. 실물에서 GetToolForce의 힘/모멘트 좌표계, 정상 기준값, 가속 영향, 신호 편차 등을 확인해야 한다.

## STEP 6-6 가상 실행기 연결

`connect_doosan_backend()` 또는 `connect_item_executor()`에 `stop_settings`, `motion_policy`, `grip_policy`, `exception_policy`, 명시적 가상 서비스 타입을 전달한다. 그리퍼를 사용하는 구성에는 기존 단일 RG2 상태 소유자의 `read_grip(timeout)` 콜백도 연결한다. 이동·그리퍼 명령은 하나의 안전 잠금을 사용한다. 가상 테스트 설정을 쓰는 이동 감시는 일반 장비 연결에 자동으로 적용되지 않는다.

이동 요청의 응답을 기다리는 동안과 위치 완료를 확인하는 동안 힘·토크와 파지 상태를 감시한다. 정지 요청과 상태 읽기는 일반 명령 제출 잠금 밖에서 진행한다. 명령 응답이 유실되거나 요청이 미결인 상태에서 정지를 시작하면 잠금을 유지하고 제어기 정지 확인 결과를 미확정으로 남긴다. 관리자 통지와 기록은 `notify_admin`, `record_stop`, `record_monitor` 콜백으로 연결한다.

가상 전체 시험은 기존 `lockerbot_safety` 안에서 `bash run_tests.sh --ros`로 실행한다. 실제 운영 연결 전에는 장비 모드·힘 및 토크 기준·RG2 상태·지연 명령의 제어기 동작과 관리자 채널을 확인해야 한다.

## 시험 결과

제작 환경에서 가상 감시 시험 25개 PASS. 사용자 Docker 검증은 별도 실행 필요. 실제 M0609 및 RG2 장비, ROS2 서비스 연결, 제어기 자체 안전 기능은 검증 범위 밖이다.

## 운영 로그 저장소 연결 준비

`SafetyLogCallbacks(sink)`는 저장 함수에 사전 형태의 로그를 전달한다. 안전 잠금 하나당 인스턴스를 하나 만들고 `record_stop`과 `record_monitor`를 연결한다. UTC 발생 시각, 스키마 버전, 개별 event_id와 공통 incident_id를 포함한다. 감시 로그에는 작업·물품·단계 문맥, 예외 코드, 사유, 힘·토크·파지 관측값, 예외 대응과 정지 결과가 들어간다. 정지 로그에는 정지 요청·응답·제어기 확인 상태와 알림·기록 오류가 들어간다. 정지 로그의 작업 문맥은 같은 incident_id의 감시 로그에서 확인한다. 정지 모듈은 잠금을 유지하므로 콜백 인스턴스도 그 수명 동안 재사용한다.

```python
from lockerbot_return_selection.safety_logging import SafetyLogCallbacks

logs = SafetyLogCallbacks(save_record)  # 실행 환경에서 제공하는 제한 시간 내 저장 함수
# connect_item_executor 또는 connect_doosan_backend의 옵션
# record_stop=logs.record_stop, record_monitor=logs.record_monitor
```

저장소는 추후 실행 환경에서 연결한다. 저장 함수는 짧은 제한 시간 안에 반환해야 한다. 저장 오류가 발생해도 정지와 명령 차단은 유지한다. 파일 보관·재전송·관리자 채널은 연결 환경에서 구현한다.
