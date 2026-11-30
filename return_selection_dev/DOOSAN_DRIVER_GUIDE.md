# M0609/RG2 드라이버 어댑터

같은 로봇·그리퍼·배선을 사용한다는 확인에 따라 **DO2 열기·DO1 닫기·0.5초 펄스**를 기본 명령 경로로 연결했습니다. 실제 폭·힘 프리셋과 파지 피드백은 별도 확인하며, 요청 폭이 확인한 DO 프리셋과 다르면 이동 전에 차단합니다. 실행 설정은 계속 비활성입니다. [그리퍼 연결 안내](EXISTING_GRIPPER_GUIDE.md), [실물 설정·시험 순서](FIRST_PROJECT_REUSE_GUIDE.md)를 참고하세요.

현재 기본 연결은 기존 프로젝트의 `/onrobot/sendCommand`와 `/onrobot/status`를 사용하는 방식입니다. 별도 Modbus 세션이나 디지털 입력 핀 설정 없이 같은 OnRobot 드라이버를 재사용합니다. 변경한 드라이버·Docker 빌드·연결 방법은 [EXISTING_GRIPPER_GUIDE.md](EXISTING_GRIPPER_GUIDE.md)를 참고하세요. 실제 장비 실행 설정은 계속 비활성입니다.

실제 ROS 호출 코드는 구현했으며 이번 검증은 가짜 서비스/노드만 사용했다. 실제 로봇·그리퍼·에뮬레이터를 기동하거나 접속하지 않았다. 배포 설정의 실행은 비활성이고, 실제 티칭·작업 범위·장비 매개변수도 비어 있다.

소지품 파지·이동·복원은 이 backend를 재사용하는 별도 ItemTransferExecutor에 추가했다. 고정 단계와 물품 단계를 함께 연결하는 방법과 perception_node/DB/복원 기록 규약은 [ITEM_TRANSFER_GUIDE.md](ITEM_TRANSFER_GUIDE.md)를 참고한다. 이 문서의 고정 단계 제한은 DoosanRG2Backend.execute_step 자체의 범위다.

## 구현한 범위

| 파일 | 역할 |
| --- | --- |
| lockerbot_return_selection/doosan_driver.py | 설정 검증, m/quaternion → mm/ZYZ 변환, M0609 이동, RG2 서랍 파지 순서와 완료 확인 |
| lockerbot_return_selection/ros_driver_transport.py | 지연 ROS 타입 임포트, 명시적 서비스 클라이언트/관절 피드백 구독 생성, 응답/피드백 대기 |
| doosan_driver.json | 실제 장비별 TCP 프리셋, 속도·가속도, 허용 오차, 그리퍼 피드백 설정 |
| check_doosan_driver.py | ROS/SDK 연결 없이 설정만 검사 |

구체적인 backend를 기존 GuardedRobotConnection에 연결한다. 지원 범위는 고정 관측 자세와 OPEN_DRAWER/CLOSE_DRAWER다. 소지품 STORE_ITEM/RETURN_ITEM/TEMP_MOVE_ITEM/RESTORE_ITEM의 실제 이송과 결과 저장은 이 정적 동작 어댑터의 범위가 아니다.

## 설정 순서

1. robot_teaching.json에 실물 티칭 좌표 20개, 실제 base/TCP 프레임과 taught 표시를 입력한다.
2. robot_connection.json에 같은 base 좌표계의 실측 작업 범위를 입력하고 확인한다.
3. doosan_driver.json의 frames에 실제 DR_BASE에 해당하는 프레임, TCP 프레임, 두산 컨트롤러의 TCP 프리셋 이름을 입력한다. TF 프레임 이름과 컨트롤러 프리셋 이름은 별도 값이다. base_is_dr_base는 그 대응을 실제 확인한 후 설정한다.
4. motion에 검증한 선형/회전 속도·가속도와 실제 도달 허용 오차를 입력한다. 기본 수치로 자동 대체하지 않는다.
5. 기본 `feedback_source=onrobot`에서는 기존 상태 토픽, `open_width_mm`, `width_tolerance_mm`, `close_command`를 사용한다. 파지력을 확인한 뒤 `force_limit_confirmed`를 표시한다. 아래 디지털 입력/관절 설정 설명은 선택적인 `tool`/`control_box` 방식에만 해당한다.
6. 실제 실행 노드의 TF/IK/경로·권한 검사와 정상 드라이버 기동 상태를 확인한 뒤 연결 실행을 별도로 허용한다. 현재 파일은 모두 비활성 상태로 둔다.

close_command는 원본 SetCommand가 지원하는 `c` 또는 RG2 폭 정수 문자열(0.1mm, 0~1100)만 허용한다. 기본 onrobot 방식의 개방은 확인한 `open_width_mm`을 0.1mm 정수 문자열로 보낸다. 디지털 입력 방식에서는 `o`를 사용한다. 원본 서비스에 힘을 직접 지정하는 필드가 없으므로 이 어댑터가 파지력을 자동 설정/측정하지 않는다. force_limit_confirmed는 실물 드라이버의 현재 파지력 설정을 확인했다는 표시다.

## 실제 ROS 노드에서 연결할 위치

아래 코드는 미래 실행 노드 내부의 연결 형태다. 검사 도구가 실행하지 않으며, 변수의 실물 값/노드는 호출자가 제공해야 한다. 실제 연결 허용 인자의 기본값은 false다.

```python
from lockerbot_return_selection.teaching import load_teaching
from lockerbot_return_selection.robot_connection import (
    GuardedRobotConnection, load_connection_policy,
)
from lockerbot_return_selection.doosan_driver import load_driver_settings
from lockerbot_return_selection.ros_driver_transport import connect_doosan_backend

teaching = load_teaching(teaching_path)
policy = load_connection_policy(connection_path)
settings = load_driver_settings(driver_path)

backend = connect_doosan_backend(
    existing_node, teaching, policy, settings,
    validate_path=validate_actual_path,
    allow_real_robot=explicit_real_enable,
)
bridge = GuardedRobotConnection(teaching, policy, backend=backend)

# ExecuteRobotStep 실행 콜백에서 사용. ActionServer의 상태 종료 처리는 노드 책임.
result = bridge.execute_goal(goal)
```

기존 ROS/SDK 노드는 이 코드가 생성하거나 기동하지 않는다. 서비스 응답을 처리할 수 있도록 노드를 다른 executor 스레드에서 spin해야 한다. 블로킹 실행 콜백 하나만 있는 SingleThreadedExecutor에서는 응답 대기가 막힐 수 있다. 기본 클라이언트는 ReentrantCallbackGroup을 사용하며 서비스 대기에 노드를 다시 spin/add하지 않는다. 종료 시 backend.transport.close()로 클라이언트·구독 자원을 해제할 수 있다. 이 해제는 로봇 비상 정지 기능이 아니다.

validate_actual_path(step, commands)는 실제 인증/소유권, 현재 TCP와 서랍 상태, TF, IK, 충돌, 속도·그리퍼 제약을 검사한 OperationStatus를 반환해야 한다. commands의 MOVE_LINE은 현재 TCP에서 각 목표로 가는 실제 직선 경로이므로 그 경로를 검사해야 한다. 실제 검사를 할 수 없으면 성공으로 대체하지 않는다. 이 함수가 없으면 클라이언트 생성도 거절한다.

## 원본 서비스와 완료 판정

| 서비스 | 사용 |
| --- | --- |
| /dsr01/tcp/get_current_tcp | 컨트롤러 활성 TCP 이름 일치 확인. 자동으로 TCP를 바꾸지 않음 |
| /dsr01/system/get_robot_state | STANDBY 확인, 이동 중 비정상 상태 감지 |
| /dsr01/motion/check_motion | IDLE/계산 중/이동 중 상태 확인 |
| /dsr01/system/get_current_pose | 실제 TCP 도달 위치·자세를 목표와 비교 |
| /dsr01/motion/move_line | DR_BASE 절대 위치, blending 없음, async 접수 후 별도 완료 확인 |
| /dsr01/motion/move_stop | 불확실한 실행·제한 시간 초과 시 팔 정지 요청 |
| /dsr01/io/get_tool_digital_input 또는 get_ctrl_box_digital_input | 배선 확인된 busy/grip 입력 읽기 |
| /onrobot/sendCommand | RG2 개폐 명령 접수 |
| /gripper_joint_states | 실제 관절 위치의 새 수신 피드백 확인 |

/dsr01과 그리퍼 이름은 설정 가능하다. 체크 도구는 위 서비스로 접속하지 않는다. `DSR_ROBOT2` 원본 모듈은 임포트 시 클라이언트를 만들 수 있으므로 어댑터가 임포트하지 않으며 메시지 정의만 지연해서 사용한다.

두산 자세는 ZYZ Euler 각도(deg)를 사용한다. 변환은 단위 quaternion을 먼저 검사하고 수치 정밀도 범위 안에서 회전 행렬을 계산한다. 영 벡터/비정규 quaternion은 복구하지 않는다. β=0/180도 특이점과 q/-q의 동등 회전도 테스트했다. [제조사 ZYZ 규약](https://manual.doosanrobotics.com/en/programming-manual/3.7.1/publish/rotm2eul-rotm)

이동 서비스의 success는 도달 성공으로 바로 처리하지 않는다. IDLE, 정상 로봇 상태, 실제 TCP의 위치 오차와 회전 오차가 모두 허용 범위 안이어야 완료한다.

서랍 동작은 초기 개방 확인 → 접근 → 파지 위치 → 닫기/파지 확인 → 손잡이를 잡은 채 직선 이동 → 개방 확인 → 이탈 순서다. 기존에 물체를 잡고 있으면 자동 해제하지 않고 시작을 거절한다. 당기는 중 grip 피드백이 사라지면 후속 이동·그리퍼 해제를 하지 않는다.

RG2 SetCommand.success는 접수 응답이다. 파지는 배선 확인된 grip 및 busy 입력으로, 개방은 busy/grip과 실제 개방 관절 위치를 함께 확인한다. /onrobot/pose는 원본에서 폭/각도 기하 변환 서비스이므로 실제 완료 피드백으로 사용하지 않는다. 기존 JointState 발행부는 장비 시각이 0일 수 있어 이 어댑터는 동일 프로세스의 monotonic 수신 시각과 명령 이후 새 샘플을 확인한다. 실물 통합 시 토픽의 실제 갱신과 I/O 매핑을 검증해야 한다.

## 실패 처리와 제한

응답 유실·도달 미확인·파지 실패·상태 이상·시간 초과는 자동 재실행하지 않는다. 액추에이터 요청을 시도한 뒤 불확실해지면 두산 팔에 MoveStop을 요청하고 오류를 유지한다. 정지 요청 응답이 없으면 메시지에 그 사실을 남긴다. 이를 물리 정지 완료로 단정하지 않는다.

원본 SetCommand에는 RG2 정지 명령이 없으므로 임의의 정지 문자열이나 전원 재시작을 보내지 않는다. 자동 그리퍼 해제·자동 원복도 하지 않는다. 그리퍼 정지/상태 복구는 실물 제어부와 운영자가 확인해야 한다.

같은 인스턴스의 동일 단계 ID는 기존 결과를 반환하고 다시 실행하지 않는다. 내용 변경은 EVENT_CONFLICT다. 오류 이후 새 명령은 보류한다. 캐시/오류 잠금은 메모리 범위이므로 프로세스 재시작 후 실물 상태 확인과 작업 재개 절차는 실제 실행 노드에서 수행해야 한다.

## 가짜 실행부 검증

```bash
cd "/path/to/lockerbot/return_selection_dev"
pwd -P
python3 check_doosan_driver.py
python3 -m unittest discover -s tests -p '*driver*.py' -v
bash run_tests.sh --ros
```

기본 설정 검사 결과 STATE_UNKNOWN/종료 코드 1은 정상적인 실행 차단이다. service_clients_created=0, real_robot_connected=false, robot_motion_executed=false를 확인할 수 있다. 정상 설정 테스트도 /tmp의 가짜 티칭값과 FakeNode/FakeDriverServices만 사용한다.

--ros 테스트는 원본의 공통 ROS 인터페이스와 실제로 쓰는 두산 서비스 8개, OnRobot 메시지 타입을 /tmp 복사본에서 생성한다. 원본 CMake/소스는 수정하지 않는다. 실제 ROS 요청/응답 직렬화도 FakeNode에만 전달하며 rclpy.init, 드라이버/에뮬레이터 launch, 실제 IP/Modbus 접속을 실행하지 않는다.
