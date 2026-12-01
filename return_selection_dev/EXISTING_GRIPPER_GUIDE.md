# 1차와 같은 DO 그리퍼 제어 연결

사용자가 로봇·그리퍼·배선이 1차와 같다고 확인했다. 현재 기본 명령 경로는 **제어박스 DO2 열기, DO1 닫기, 약 0.5초 펄스**다. 이전에 연결한 `/onrobot/sendCommand`는 선택 가능한 별도 모드로 유지하며 DO 실패 시 자동 대체하지 않는다.

```text
소지품 실행부 → 두산 set_ctrl_box_digital_output → DO2/DO1 → 기존 그리퍼
소지품 실행부 ← 실제 /onrobot/status 또는 확인된 입력 피드백
```

DO 신호를 보냈다는 응답은 실제 물체 파지 성공이 아니다. 현재 기본 피드백은 `/onrobot/status`이며, 이 토픽이 실제 장비 상태를 발행하지 않으면 새 동작을 진행하지 않는다. `busy_index`·`grip_index`는 디지털 **입력**이며, 이번에 확인한 DO1/DO2 **출력** 번호를 그 자리에 넣지 않는다.

## 기본 설정

`doosan_driver.json`의 실행은 계속 비활성이다. 같은 배선이라는 확인만으로 폭·힘·좌표까지 확인 처리하지 않았다.

| 필드 | 현재 값 / 의미 |
| --- | --- |
| `namespace` | `/dsr01/dsr_controller2`. 1차 경로와 같은 기본값이며 실제 서비스 목록과 대조 필요 |
| `gripper.command_source` | `control_box_do` |
| `gripper.open_do`, `close_do` | 2, 1 |
| `gripper.pulse_seconds` | 0.5. ROS 응답 지연이 더해질 수 있으므로 정밀 하드웨어 타이머는 아님 |
| `gripper.digital_profile_confirmed` | false. 트리거 장치의 실제 개방 폭·닫힘 목표·힘 확인 후 표시 |
| `gripper.digital_close_command` | null. DO 닫기가 실행하는 고정 목표를 c 또는 0.1mm 폭 문자열로 기록 |
| `gripper.close_command` | 서랍용 목표. DO 프리셋과 같은지 실행 전 검사 |
| `gripper.force_limit_confirmed` | false. YAML의 숫자만 보고 확인 처리하지 않음 |
| `gripper.open_width_mm`, `width_tolerance_mm` | null. 실제 개방 폭과 완료 판정 오차 |
| `gripper.feedback_source`, `status_topic` | `onrobot`, `/onrobot/status` |

1차 DO 코드도 폭·힘 인수를 장치에 전달하지 않았다. 현재 DO 모드에서도 물품마다 폭·힘을 소프트웨어로 바꾸지는 않는다. 물품 `TransferContext.close_command`가 확인한 `digital_close_command`와 다르면 드라이버 조회·이동 전에 거절한다. 물품별 확인 표시와 실제 장치 프리셋이 모두 필요하다.

예를 들어 장치 프리셋이 목표 20mm라고 확인되었다면 기록 문자열은 `200`이다. 이 숫자는 단위 설명용이며 현재 장비 프리셋을 확인한 값이 아니다. 목표 c도 실제로 완전 닫힘 프리셋이라고 확인한 경우에만 사용한다.

## 출력과 실패 처리

- 명령 전 두 출력 모두 OFF인지 실제 출력 읽기 서비스로 확인한다.
- 선택한 출력에 ON=1을 보내고 확인한 시간 동안 유지한 다음 OFF=0을 보낸다. 두산 SDK의 상수와 1차 코드를 기준으로 하며 일부 srv의 ON/OFF 주석은 반대로 적혀 있다.
- ON 응답 유실·로봇 상태 이상에도 **같은 출력의 OFF만 한 번** 시도한다. 이는 그리퍼 개방이나 명령 재시도가 아니다.
- OFF 응답과 출력 해제를 확인하지 못하면 오류를 유지한다. 다른 출력으로 전환하거나 자동 해제하지 않는다.
- OFF 정리에는 본래 단계 시간 외에 최대 `service_timeout_seconds`를 추가로 사용한다. 이후에도 명령 후 새 피드백으로 파지·개방 완료를 확인해야 다음 이동을 한다.
- 출력이 처음부터 ON이거나 상태를 읽을 수 없으면 펄스를 보내지 않는다. 시간이 펄스보다 짧게 남아도 ON을 보내지 않는다.

사용 서비스는 기존 두산 팔 서비스에 아래 두 개가 추가된다.

```text
/dsr01/dsr_controller2/io/get_ctrl_box_digital_output
/dsr01/dsr_controller2/io/set_ctrl_box_digital_output
```

DO 모드는 `/onrobot/sendCommand` 클라이언트나 별도 Modbus 세션을 만들지 않는다. 상태 발행에 필요한 기존 OnRobot 드라이버의 통신은 별도다. 수정한 드라이버의 PyModbus 3.16.2 상태 비트 해석은 유지했다.

## 실행부 연결

기존 `connect_item_executor(...)`에 이 설정을 전달한다. 별도 `gripper_controller`는 전달하지 않는다. 같은 인스턴스를 고정 동작과 소지품 이동이 공유한다. TF·경로·최신 인식·인증·목적지 확인 콜백을 생략하거나 성공으로 대신하지 않는다.

실물 설정과 저속 시험 순서는 [1차 자료 활용 안내](FIRST_PROJECT_REUSE_GUIDE.md)를 따른다. 좌표 형식 변환용 `convert_taught_pose.py`는 로봇 연결 없이 JSON 항목만 출력한다.

## Docker

```bash
# 호스트의 return_selection_dev에서
bash docker_project.sh build
bash docker_project.sh test
# 새 rs_dev 컨테이너에 처음 설치할 때만
bash docker_project.sh install-rs-dev
# 준비한 컨테이너 셸
bash docker_project.sh shell
```

일반 rs_dev 셸에서는 기존 로봇 워크스페이스를 source한 다음 아래를 사용한다.

```bash
source /opt/lockerbot/setup.bash
cd /opt/lockerbot/return_selection_dev
```

이미 존재하는 `/opt/lockerbot`은 설치 도구가 덮어쓰지 않는다. 코드가 바뀌면 기존 설정을 보존하고 새 빌드 환경을 적용해야 한다. Docker 이미지가 실행된다는 사실만으로 실제 장비 연결·교정·파지가 검증된 것은 아니다.

[두산 출력 규약](https://manual.doosanrobotics.com/en/programming-manual/3.2.2/publish/set_digital_output-index-val-none): ON=1, OFF=0.
