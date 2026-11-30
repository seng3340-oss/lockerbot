# 기존 프로젝트 그리퍼 연결

소지품 집기·놓기는 기존 `onrobot_rg_control`의 `/onrobot/sendCommand` (`onrobot_rg_msgs/srv/SetCommand`)를 사용한다. 소지품 실행부에서 Modbus 클라이언트를 따로 만들지 않는다. 그리퍼 통신은 기존 드라이버 한 곳에서 담당한다.

```text
RobotExecutorServer / MainExecutor
  → ItemTransferExecutor
  → DoosanRG2Backend
  → /onrobot/sendCommand
  → 기존 OnRobotRGControllerServer
  → 기존 Modbus TCP 연결
  → RG2 V2

기존 드라이버 → /onrobot/status → 폭·busy·grip 확인 → 다음 이동
```

## 확인한 기존 코드

기준 저장소의 다음 파일을 확인하고 연결했다.

- `ws_dsr/src/rg2/m0609_rg2_bringup/launch/bringup.launch.py`: real 모드에서 `OnRobotRGControllerServer` 실행. 코드에 등록된 주소는 `192.168.1.1:502`, changer 주소는 `65`, 모델은 `rg2`다. 실제 장비에서 이 값으로 통신되는지 확인했다는 의미는 아니다.
- `ws_dsr/src/onrobot-ros2/onrobot_rg_control/onrobot_rg_control/OnRobotRGControllerServer.py`: 기존 명령 서비스. `c`는 닫기, `o`는 최대 개방, 정수 문자열은 0.1mm 단위 폭이다.
- `.../onrobot_rg_communication/comModbusTcp.py`: 기존 드라이버 내부 통신. Docker의 PyModbus 3.16.2에 맞춰 `slave=`를 `device_id=`로 수정하고, 응답과 unit ID를 검사한다. 재시도는 0회다.

상태 레지스터 268은 하나의 비트 필드다. bit 0은 busy, bit 1은 grip이며, 269를 별도 grip 값으로 읽던 기존 구현을 수정했다. 기존 `OnRobotRGInput` 메시지 정의를 그대로 사용해 `/onrobot/status`를 추가 발행한다. `gfof`는 fingertip offset 원본 uint16, `ggwd`는 원본 폭, `gsta`는 packed status, `gwdf`는 offset 적용 폭이다. 폭은 0.1mm 단위다.

공용 `lockerbot_interfaces`나 기존 `SetCommand` 규격은 변경하지 않았다. 관절 표시 토픽도 유지한다. 상태 읽기가 실패하면 마지막 값을 다시 발행하지 않으며, 안전 비트 또는 잘못된 피드백이 수신되면 실행부는 후속 동작을 차단한다.

## 실행부 설정과 조립

`doosan_driver.json`의 기본 `feedback_source`는 `onrobot`이다. `enabled`와 `gripper.enabled`는 계속 false이며 실제 값은 자동 입력하지 않는다.

| 설정 | 사용 |
| --- | --- |
| `gripper.service` | 기존 `/onrobot/sendCommand` |
| `gripper.status_topic` | 수정한 기존 드라이버의 `/onrobot/status` |
| `gripper.open_width_mm` | 사용할 개방 폭, 0.1mm 단위. 실측·확인 후 입력 |
| `gripper.width_tolerance_mm` | 개방 완료 판정 오차 |
| `gripper.close_command` | 서랍 손잡이용 `c` 또는 0.1mm 폭 문자열. 소지품은 기존 TransferContext의 물품별 close_command 사용 |
| `gripper.force_limit_confirmed` | 기존 드라이버의 실제 파지력 확인 표시. 이 서비스에는 힘 지정 필드가 없고 RG2 기본 코드는 40N으로 시작한다 |

이 방식에서는 `busy_index`, `grip_index`, `joint_name`, `open_joint_rad`, `joint_tolerance_rad`를 채우지 않아도 된다. 이 값들을 실제 없는 배선이나 임의의 각도로 대신하지 않는다. 기존 `tool`/`control_box` 방식과 명시적 직접 Modbus 연결은 호환 목적으로 유지했다.

기존 실행 노드 조립 코드의 `connect_item_executor(...)`를 그대로 사용한다.

```python
settings = load_driver_settings(driver_path)  # feedback_source == "onrobot"
item_executor = connect_item_executor(
    existing_node, teaching, connection_policy, settings, transfer_policy,
    journal=journal, resolve_context=resolve_context,
    transform_pose=transform_pose, validate_path=validate_path,
    verify_placement=verify_placement, record_result=record_result,
    allow_real_robot=explicit_real_enable,
)
```

`gripper_controller`를 넘기지 않는다. 이렇게 만든 동일한 item_executor를 기존 `RobotExecutorServer` 또는 `MainExecutor`에 주입한다. 기본 CLI는 실제 인증·TF·경로·인식 연결이 없어 계속 비활성이다. 이 변경이 좌표 보정이나 전체 로봇 실물 시험을 완료했다는 뜻은 아니다.

집기·놓기 모두 기존 서비스에 폭 문자열을 한 번 보낸다. 서비스 success는 접수 확인이며 실제 성공 판정은 아니다. 집기는 명령 응답 이후 새 상태에서 `busy=false, grip=true`, 개방은 `busy=false, grip=false`와 목표 폭 도달을 확인한다. 이동 중에도 파지를 검사한다. 응답 유실이나 파지 실패 시 자동 재시도·해제·전원 재시작을 하지 않는다.

## Docker 검증 및 반영

노트북에 PyModbus를 설치하지 않는다. 기존 네트워크 차단 검증 컨테이너에서 다음을 실행한다.

```bash
# 호스트의 return_selection_dev 폴더에서 실행
bash docker_modbus.sh ros-test
```

원본 드라이버를 실제 기동하지 않고, 가짜 Modbus 응답·localhost DDS 서비스·임시 SQLite DB로 연결과 오류 처리를 확인한다.

재생성 가능한 로컬 이미지는 `docker_project.sh build`로 만든다. 이미지 이름은 `lockerbot-return-selection:jazzy-rs`이며 Docker Hub에 게시하지 않는다. 기본 실행은 셸이며 장비 노드를 자동으로 기동하지 않는다.

```bash
# return_selection_dev 폴더에서, 호스트 명령
bash docker_project.sh build
bash docker_project.sh test
bash docker_project.sh install-rs-dev
bash docker_project.sh shell
```

`install-rs-dev`는 이미지의 `/opt/lockerbot`을 기존 `rs_dev`에 복사하고 import만 확인한다. 실행 중인 노드를 중단하거나 그리퍼에 명령을 보내지 않는다. 이미 `/opt/lockerbot`이 있으면 기존 파일 보호를 위해 중단한다. 현재 컨테이너에는 이번 작업에서 설치하며, 컨테이너를 새로 만들었을 때 다시 설치한다.

이후 일반 `rs_dev` 터미널에서는 기존 로봇 워크스페이스를 source한 다음 아래를 source한다.

```bash
source /opt/lockerbot/setup.bash
cd /opt/lockerbot/return_selection_dev
```

이미지 자체에서 셸을 열려면 `docker run --rm -it lockerbot-return-selection:jazzy-rs bash`를 사용한다. 실제 장비용 `/dev`, DISPLAY, 작업 폴더 마운트는 기존 `rs_dev` 설정을 사용하며 테스트 컨테이너에는 넣지 않는다.

평소 사용하는 로봇 워크스페이스도 source하고, 위 수정본 overlay를 마지막에 source한다. 다음에 기존 bringup을 실행할 때 이 수정본이 사용된다. 같은 그리퍼에 기존 서버와 별도의 직접 Modbus 제어기를 동시에 실행하지 않는다. 기존 드라이버가 이미 실행 중이면 파일을 수정하거나 빌드하는 것만으로 실행 중 프로세스가 교체되지는 않는다.

업데이트한 드라이버 실행 후 아래는 읽기 전용 확인이다.

```bash
ros2 service type /onrobot/sendCommand
ros2 topic type /onrobot/status
ros2 topic echo /onrobot/status --once
```

예상 타입은 각각 `onrobot_rg_msgs/srv/SetCommand`, `onrobot_rg_msgs/msg/OnRobotRGInput`이다. `/onrobot/status`가 없으면 이전 빌드/overlay 또는 virtual 모드 여부를 확인한다. 시각화용 가상 그리퍼 노드는 실제 물체 파지 피드백을 만들지 않는다.

## 검증 범위

Docker 안에서 원본 OnRobot 콜백과 가짜 Modbus 응답, localhost DDS의 ExecuteRobotStep → 기존 SetCommand → 실제 형식의 상태 메시지 → 임시 DB 기록을 검증한다. 파지 미검출·상태 유실·안전 비트·쓰기 응답 유실·운반 중 파지 유실 시 후속 이동·자동 해제·재전송이 차단되는지 확인한다. 실제 장비 접속·동작 시험은 별도이며, 노트북에 PyModbus를 설치하지 않는다.

ROS 종료 중 남은 콜백/Future가 먼저 해제되는 문제도 함께 수정했다. Jazzy용 배출 executor와 엄격한 테스트 실행기를 사용하며, 자세한 종료 계약은 [ROS 종료 안내](ROS_SHUTDOWN_GUIDE.md)를 참고한다.
