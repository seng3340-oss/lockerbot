# STEP 6-3 — 공통 예외 및 재시도 관리

## 목적 및 범위
기존 STEP 6-2 `GripCode`의 GR 식별자를 그대로 받아 61개 예외의 대응 정책을 결정한다. 기존 파일은 수정하지 않는다. 이 모듈은 로봇, 그리퍼, CV, DB, 관리자 알림을 직접 실행하지 않는다. 실제 정지·잠금·관리자 호출 연결은 STEP 6-4 이후 구현한다. 작업별 메모리 차단 상태는 영구 기록이나 장비 전체 정지 래치를 대체하지 않는다.

## 파일
- `config/exception_policy.yaml`: 예외별 추가 재시도 한도와 종류, 관리자 호출 필요 여부.
- `lockerbot_return_selection/exception_manager.py`: Context, Decision, ExceptionManager, load_policy.
- `tests/test_exception_manager_step63.py`: 독립 단위 시험.

## 주요 정책 및 의도
- CV-02~05, CV-07: 추가 재확인 2회. 변환 실패가 지속되면 작업 차단.
- CV-01: 출근 스캔에서 빈 스테이지를 확인한 경우에만 카드만 처리. 반출 미검출은 정상 처리하지 않는다.
- GR-01/04: 각각 재파지/상태 재취득 2회. GR-02/03: 안전 조건 확인 후 재실행 계획 1회. GR-07은 GR-06에 통합.
- GR-06: 이탈 및 미끄러짐, 정지 요청·관리자 호출·잠금. 실제 재실행 0회.
- DR-01~03: 그랩 실패 2회, 개방 걸림과 폐쇄 미완료는 정지 및 관리자 호출.
- RB-05~10: 정지 및 진단 재확인 1회. 충돌·보호정지 후 이동을 자동 반복하지 않는다.
- SY-07: 기록만 재시도 3회. 물리 동작 재실행 금지.
- 카메라 시간 설정은 기존 safety_policy.yaml 유지. 이번 파일은 재연결 횟수만 관리.
- 단계 전체 추가 시도 상한 6회는 초기 제안값. 작업 deadline도 함께 적용한다. 호출자는 작업·물품·단계 식별자를 안정적으로 유지한다.
- 밀기 예산은 동일 작업·물품 기준 간격 확보 1회, 눕히기 최초 포함 2회. CV-10 경로 재탐색 2회 소진 후 간격 확보 여부는 후속 Executor가 판단하고 reserve_push로 예약한다. CV-09도 물리 간섭이 확인될 때만 밀기 허용. CV-08 가림은 서랍에서 기존 임시 이송 우선. 예산 예약 자체는 경로 검증이나 구동 승인이 아니다.
- 선택 물품 제외는 물리 상태, 정지, 물품 지지/해제 및 다음 경로 확인 후에만 허용한다. 카드 및 서랍 실패는 자동 제외하지 않는다.

## 입력 및 출력
`Context`의 안전 상태 기본값은 False다. 실제 장비 상태를 확인한 호출자만 True로 설정한다. deadline은 monotonic 절대 시각(초)이다. `handle_exception()`은 판정과 재시도 예약을 동시에 수행하므로 단순 로그 조회를 위해 반복 호출하지 않는다. `Decision`의 stop_required/lock_required/admin_required는 호출자가 이행할 요청이지 실행 성공 표시가 아니다. RB 진단은 정지 요청 이후 상태를 확인하는 작업이며 재이동이 아니다.

```python
from pathlib import Path
import time
from lockerbot_return_selection.exception_manager import Context, ExceptionManager, load_policy
from lockerbot_return_selection.safety_monitor import GripCode
manager = ExceptionManager(load_policy(Path('config/exception_policy.yaml')))
# Docker 가상 상태 예시: 실물 승인값이 아니다.
ctx = Context('task-1', 'lip-1', 'pick', time.monotonic()+30,
              physical_state_known=True, stopped_confirmed=True,
              safe_to_retry_motion=True, optional_item=True, safe_to_skip=True)
print(manager.handle_exception(GripCode.NO_GRIP, ctx))
```

## Docker 시험
기존 PyYAML 6.0.1 및 Python 3.12 사용. PyModbus 변경 없음. 장비 연결 불필요.

```bash
cd /workspace/lockerbot/return_selection_dev
PYTHONPATH="$PWD" python3 -m unittest discover -s tests -p test_exception_manager_step63.py -v
```

제작 환경 단위 시험 16개 통과. 사용자 Docker 시험, 기존 406개 회귀 시험, 실제 Executor 연동 및 실물 시험은 미수행.
