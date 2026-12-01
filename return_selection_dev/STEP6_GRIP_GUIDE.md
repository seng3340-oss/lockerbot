# LockerBot STEP 6-1/2 — 설정 및 파지 판정

목적: 가벼운 물품은 하중 대신 RG2 Width/Grip/Busy를 사용한다. 기존 Executor 파일을 덮어쓰지 않고 신규 모듈만 추가한다. 현재는 판정 모듈과 읽기 계약만 구현했으며 자동 이동·정지·관리자 호출·V5 연결은 아직 구현하지 않았다.

## Docker 적용
기존 개인 컨테이너 `lockerbot_safety`, 브랜치 `feat/safety-exception` 기준. 압축을 호스트의 `~/lockerbot_safety_dev/lockerbot`에 풀기 전에 `git status --short` 및 파일명 충돌을 확인한다. 압축에는 신규 파일만 포함된다. 기존 README는 덮어쓰지 말고 이 문서는 별도 위치에 보관한다.

컨테이너에서:
```bash
cd /workspace/lockerbot/return_selection_dev
python3 -m pip show pymodbus PyYAML
PYTHONPATH="$PWD" python3 -m unittest discover -s tests -p test_safety_monitor_step6.py -v
PYTHONPATH="$PWD" python3 -m unittest discover -s tests -p test_rg2_modbus_loopback.py -v
```

첫 시험은 가상 응답과 경계값을 검사한다. 두 번째는 localhost TCP 가상 장비와 컨테이너의 PyModbus 3.16.2 클라이언트를 검증한다. RG2 V2는 `device_id=65`로 주소 258부터 레지스터 18개를 읽는다. 268의 비트 0은 Busy, 비트 1은 Grip이며 275의 폭은 0.1 mm 단위다. 나머지 상태 비트가 하나라도 설정되면 파지 판정을 거부한다. 호출자가 확인한 안전 상태도 필요하며, 테스트는 이를 명시적으로 주입한다.

## 설정과 한계
일반 물품은 하한 포함/상한 제외 ±10%; 캔디캔 48~52, 립밤 26~32, 카드는 닫힘+Grip 비트, 손잡이 12~14 포함은 계산·측정 기반 시험값. 그리퍼 최대 벌림은 80mm로 통일한다. 실제 파지 측정 전 사용 금지. `real_robot_enabled: false`는 설정 의도를 표시하며 기존 Executor의 실물 제어를 직접 차단하는 기능은 아직 연결하지 않았다. 이 모듈에는 장비 명령이 없다. 물품 이탈 판정은 정지 요청 자체가 아니며 다음 단계에서 공통 예외 관리자와 연결해야 한다. Modbus 읽기는 기존 통신 소유자와 동일 잠금에서 수행할 예정이며 별도 장비 클라이언트를 실행하지 않는다. Busy 지속 시간, 실제 Safety 상태, 통신 시간 초과 대응, force/torque 및 TCP는 후속 단계에서 구현/검증한다.
