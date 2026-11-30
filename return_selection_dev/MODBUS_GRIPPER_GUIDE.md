# Docker에서 RG2 V2 Modbus 집기·개방 연결

현재 기본 연결은 기존 프로젝트의 `/onrobot/sendCommand`와 `/onrobot/status`를 사용하는 방식입니다. 별도 Modbus 세션이나 디지털 입력 핀 설정 없이 같은 OnRobot 드라이버를 재사용합니다. 변경한 드라이버·Docker 빌드·연결 방법은 [EXISTING_GRIPPER_GUIDE.md](EXISTING_GRIPPER_GUIDE.md)를 참고하세요. 실제 장비 실행 설정은 계속 비활성입니다.

이 문서의 `RG2ModbusGripper`는 별도로 직접 접속할 때 사용하는 선택 사항입니다. 기존 ROS 드라이버를 사용하는 경우 함께 연결하지 않습니다. 이번 연결 작업에서는 기존 OnRobot 드라이버도 수정했습니다.

조원 이미지 `soeun0127/ros2-robot-dev:jazzy-rs`에 이미 설치된 **PyModbus 3.16.2를 그대로 사용**합니다. 별도 파생 이미지를 빌드하거나 패키지를 추가 설치하지 않습니다. 노트북의 Python·ROS 패키지는 수정하지 않습니다.

## 실행 순서

개발 폴더 `return_selection_dev`에서 실행합니다.

```bash
pwd -P
bash docker_modbus.sh pull
bash docker_modbus.sh start
bash docker_modbus.sh test
bash docker_modbus.sh ros-test
```

- 사용 이미지: `soeun0127/ros2-robot-dev:jazzy-rs` (추가 설치 없음)
- 개발 컨테이너: `rs_setup`
- 소스: 이 작업 폴더의 상위 폴더를 `/work`로 읽기 전용 연결. 호스트에서 수정하면 컨테이너가 바로 읽습니다.
- 기본 개발 컨테이너는 `--network none`으로 loopback만 사용합니다. 가짜 Modbus 서버와 ROS 테스트를 같은 컨테이너 안에서 실행합니다.
- 자동으로 제조사 드라이버를 시작하지 않도록 entrypoint를 Bash로 지정합니다.
- 테스트에는 장치, privileged, X11, GPU 옵션을 사용하지 않습니다. 실제 장비 접속용 컨테이너 구성은 현장 연결 단계에서 별도로 정합니다.
- 동일 이름의 다른 컨테이너가 있으면 덮어쓰거나 삭제하지 않고 중단합니다.

```bash
bash docker_modbus.sh status
bash docker_modbus.sh shell
# 컨테이너 셸 내부
source /opt/ros/jazzy/setup.bash
python3 check_modbus_gripper.py
```

스크립트는 시작 시 이미지의 PyModbus 버전이 3.16.2인지 검사합니다. 다른 버전이거나 없으면 설치하지 않고 중단합니다.

기본 checker의 `STATE_UNKNOWN`, 종료 코드 1, `modbus_clients_created=0`은 비활성을 정상 차단한 결과입니다. 검사기는 pymodbus를 import하거나 접속하지 않습니다.

## 구현 내용

`lockerbot_return_selection/modbus_gripper.py`에 RG2 V2 Compute Box의 **Modbus/TCP** 제어를 구현했습니다. 기존 저장소의 OnRobot `User_Manual.pdf` 6.2절(51-52, 56-57쪽)을 기준으로 했습니다. 이 경로는 해당 매뉴얼의 RG2 V2 규격이며 RG2 V1·RG2-FT·다른 그리퍼나 직접 RS-485 연결에 그대로 사용하지 않습니다. 실제 장비의 세대·펌웨어 호환성은 아직 확인하지 않았습니다.

| 처리 | 구현 |
| --- | --- |
| 집기 | 힘·폭을 0.1N/0.1mm 단위로 검사하고 레지스터 0~2에 한 번에 기록 |
| 개방 | 확인한 개방 폭으로 명령 후 실제 폭·busy 해제·파지 해제를 확인 |
| 파지 확인 | 쓰기 응답 이후 새 상태에서 busy=false, grip_detected=true 확인 |
| 상태 읽기 | 258~275의 18개 holding register를 읽고 268의 packed bits에서 busy/grip/safety 해석 |
| 손끝 오프셋 | 부호 있는 258 값과 현장 확인값 일치 검사. 제어값 16과 폭 275를 함께 사용 |
| 통신 | PyModbus 재요청 횟수 0, 한 세션의 요청 직렬화, 남은 시간에 맞춘 I/O timeout |
| 실패 | 응답 유실·집기/개방 확인 시간 초과 후 새 명령 차단. 자동 재접속·재집기·해제·전원 재시작 없음 |

파지 확인은 그리퍼의 접촉 판정입니다. 목적지에 같은 물품이 놓였다는 확인은 기존 `verify_placement`가 계속 담당합니다. 그리퍼 개방만으로 소지품 반환 DB 성공을 만들지 않습니다.

PyModbus API와 retry 동작은 [3.16.2 공식 문서](https://pymodbus.readthedocs.io/en/v3.16.2/source/client.html)를 기준으로 버전을 고정했습니다. 3.16.2의 `device_id=` API를 사용하며 구버전 `slave=` 호출로 대체하지 않습니다. 실제 라이브러리로 loopback TCP 패킷과 응답 유실을 검증합니다.

## 기존 실행부에 연결

`DoosanRG2Backend`에 선택적 `gripper_controller` 연결을 추가했습니다. 이를 지정하면 팔은 기존 두산 ROS 서비스를 사용하고 그리퍼는 직접 Modbus 상태·폭을 읽습니다. ROS 그리퍼 명령/관절 피드백과 로봇 디지털 입력을 대신 생성하지 않습니다.

```python
# 연결 위치 예시. 현재 배포 설정으로는 아래 실제 연결이 차단됩니다.
from lockerbot_return_selection.modbus_gripper import RG2ModbusGripper, load_modbus_settings
from lockerbot_return_selection.item_transfer import connect_item_executor

settings = load_modbus_settings(modbus_config_path)
gripper = RG2ModbusGripper(settings)
# 현장 설정·장착·권한 확인 뒤 통합 호출자가 명시적으로 연결할 지점:
# gripper.connect(allow_real_gripper=True)
# executor = connect_item_executor(..., gripper_controller=gripper)
```

기존 실행부의 집기 폭 문자열 `"200"`은 20.0mm, `"c"`는 0.0mm 목표로 전달합니다. 개방은 새 설정의 `open_width_mm`를 사용합니다. 물품별 파지 조건 확인은 기존 `resolve_context`의 책임이며, Modbus의 파지력 설정도 해당 물품에 적합한 값으로 현장에서 확인해야 합니다. 최대힘으로 자동 보정하지 않습니다.

Compute Box 매뉴얼의 동시 Modbus 연결 수는 1개입니다. 실물 통합 시 기존 RG2 제어 노드와 새 Modbus 제어부의 접속 주체를 하나로 정해야 합니다. 이 코드는 다른 조원 노드를 자동으로 종료하지 않습니다.

서랍 집기와 물품 이동은 같은 controller 인스턴스를 공유해야 합니다. `connect_doosan_backend`와 `connect_item_executor` 모두 선택적 `gripper_controller`를 받습니다. 해당 연결에서는 기존 ROS RG2 서비스 클라이언트와 joint state subscription을 생성하지 않습니다. 종료 시 journal과 팔 transport에 더해 `gripper.close()`를 호출합니다. close는 연결만 끊으며 손가락을 열지 않습니다.

## 실제 장비 연결 전 입력할 것

`modbus_gripper.json`은 현재 enabled=false이며 IP, unit ID, 파지력, 개방 폭, 허용 오차, 손끝 오프셋은 미입력입니다. 실제 값으로 추정되는 예시를 배포 설정에 넣지 않았습니다.

| 설정 | 현장 확인 |
| --- | --- |
| `host`, `port` | 실제 Compute Box IP·TCP 포트. Docker에서 해당 장비로 통신 가능한 경로 |
| `unit_id`, `mounting_confirmed` | Quick Changer 장착 주소 65 또는 Dual Quick Changer의 66/67 중 실제 장착값 |
| `force_limit_n`, `grip_force_n`, `release_force_n` | RG2 허용 범위 안의 물품·설치 조건별 파지력과 제한값 |
| `open_width_mm`, `width_tolerance_mm` | 실제 놓기 공간과 손끝 구조에서 확인한 개방 폭·폭 오차 |
| `fingertip_offset_mm`, `fingertip_offset_confirmed` | 장치 설정과 실측값 일치. 장치 오프셋을 자동으로 덮어쓰지 않음 |

기존 `robot_teaching.json`, `robot_connection.json`, `doosan_driver.json`, `item_transfer.json`의 실행 차단도 유지합니다. 새 연결을 사용하더라도 기존 인식·인증·좌표·팔 경로·목적지 확인 검사를 건너뛰지 않습니다.

테스트 컨테이너에는 외부 네트워크가 없어 실물 장비에 접속할 수 없습니다. 실물 제어 코드를 구현한 상태이며, 장비 접속·물품 파지·파지력과 이동 안정성을 실물에서 검증한 상태는 아닙니다.

## 검증 범위

새 테스트는 가짜 RG2 TCP 장치와 실제 pymodbus 클라이언트로 정상 집기/개방, packed 상태, 안전 비트, 오프셋, 입력 범위, 파지 미검출, 응답 유실·중복 쓰기 방지, 동시 요청, 종료 시 파지 유지와 기존 물품 실행부 연결을 확인합니다.

ROS 타입을 빌드하면 요청 액션 → 실행 노드 → 가짜 두산 팔 서비스 + 가짜 RG2 Modbus TCP → 목적지 확인 → 임시 DB 기록도 검증합니다. 가짜 장치와 테스트 설정은 컨테이너 내부에만 만들고, 빌드·로그·DB는 컨테이너 `/tmp`에 저장합니다.

2026-11-30 최신 조원 이미지 재검증 결과: **전체 438개 테스트 모두 통과, 건너뜀 0개**입니다. 새 Modbus 검증 23개도 모두 실행했습니다. ROS 종료 검증에서 백그라운드 예외·미회수 Future 예외는 0건입니다.

검증 이미지 digest는 `sha256:c6df0938efe7e7d5a611cdfa292acf4a8e2bc901d65b730223e78c55d56c11cc`이며, PyModbus 3.16.2는 이미지에 포함된 `/usr/local/lib/python3.12/dist-packages/pymodbus`에서 읽었습니다. 이번 재검증에서는 라이브러리를 추가 설치하지 않았습니다. 현재 `rs_setup`은 이 조원 이미지를 그대로 사용합니다. 앞서 만든 파생 이미지 컨테이너는 `rs_setup_before_team_update_20261130` 이름으로 중지·보존했습니다.
