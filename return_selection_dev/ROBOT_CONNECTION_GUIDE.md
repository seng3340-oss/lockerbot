# 실물 로봇 연결 경계

현재 파일의 실물 티칭 좌표와 작업 범위는 비어 있고 실행은 비활성 상태다. 이 문서의 검사 도구와 테스트는 실제 로봇을 연결하거나 움직이지 않는다.

## 설정 파일

| 파일 | 입력할 내용 | 현재 상태 |
| --- | --- | --- |
| robot_teaching.json | 1·2층 손잡이, 기본·45·60도 관측, 트레이·임시 적치의 TCP 자세와 실제 base/TCP 좌표계 | 모든 실제 좌표 null |
| robot_connection.json | 같은 base 기준으로 실측한 작업 범위와 확인 여부, 실행 활성화 여부 | 범위 null, confirmed=false, execution_enabled=false |
| doosan_driver.json | 실제 TCP 프리셋·속도·가속도·허용 오차·RG2 피드백 매핑 | enabled=false, 실제 매개변수 미입력 |

좌표는 m, 회전은 단위 quaternion [x,y,z,w]다. 파일에 없는 값을 0이나 다른 층 좌표로 채우지 않는다. taught=true와 workspace.confirmed=true는 현장 측정·확인 후 표시하는 값이다. 소프트웨어는 이 표시만으로 실제 손잡이와 좌표가 일치함을 증명할 수 없다.

## 현재 실행부 연결 API

`GuardedRobotConnection(teaching, policy, backend=...)`를 실제 robot_executor 측에서 생성한다. backend를 생략하거나 실행 활성화가 false이면 실행하지 않는다. 기본 실행 비활성인 ExecuteRobotStep 실행 노드는 [ROBOT_EXECUTOR_GUIDE.md](ROBOT_EXECUTOR_GUIDE.md)에 설명했다. 실행 노드는 하나의 ItemTransferExecutor를 통해 고정 동작도 전달한다. 이 모듈이 자동으로 실물 드라이버를 기동하지 않는다. M0609/RG2의 구체적인 ROS 서비스 연결부는 doosan_driver.py와 ros_driver_transport.py에 추가했으며, DOOSAN_DRIVER_GUIDE.md에서 연결 방법을 설명한다.

backend에는 다음 연결이 필요하다.

| 항목 | 책임 |
| --- | --- |
| base_frame, tcp_frame | 실제 활성 기준 좌표계와 보정된 TCP를 표현. 문자열만 맞추지 말고 validate_step에서 실제 상태 확인 |
| validate_step(step) | 이동 없는 검사. 인증/작업 권한, 현재 서랍·로봇 상태, TF, IK, 충돌·경로와 도달 범위를 확인하고 OperationStatus 반환 |
| execute_step(step) | 실제 동작과 최종 완료 대기. 접수만 됐다고 성공을 반환하지 않음. timeout_seconds 이내 처리·중단을 실제 드라이버에서 구현 |

step에는 원본 session_id/task_id/step_id, operation, user_id, target_location, timeout_seconds와 정확한 티칭 자세 목록이 포함된다. 각 자세에는 name, frame_id, tcp_frame, position, orientation이 있다. m/quaternion을 제조사 posx 표현으로 변환하는 부분은 backend 책임이다. 기존 두산 서비스의 mm·각도 규약과 ROS 자세 표현을 그대로 혼용하지 않는다.

## 기존 ROS 액션과 연결

아래는 실제 실행 노드를 구현할 때의 연결 위치를 나타낸다. 이 문서나 검사 CLI가 자동으로 이 코드를 실행하지 않는다.

```python
from lockerbot_return_selection.teaching import load_teaching
from lockerbot_return_selection.robot_connection import (
    GuardedRobotConnection, load_connection_policy,
)

teaching = load_teaching(teaching_file_path)
policy = load_connection_policy(connection_file_path)
bridge = GuardedRobotConnection(teaching, policy, backend=robot_backend)

# 기존 ExecuteRobotStep 실행 노드에서 받은 goal을 전달한다.
# backend가 연결되어 있지 않거나 사전 검사를 통과하지 못하면 실행하지 않는다.
result = bridge.execute_goal(goal)
```

반환값은 기존 ExecuteRobotStep.Result다. ActionServer의 succeed/abort/cancel 처리와 기존 노드 구성은 실행 노드에서 연결한다. 공통 msg/action은 변경하지 않았다. 이 경계는 ROS 클라이언트/서버·런치·로봇 IP 접속을 생성하지 않는다.

다수 단계를 미리 알고 있으면 `bridge.execute(goals)`를 사용해 모든 단계의 좌표·작업 범위·경로 검사를 첫 동작 전에 통과시킨다. 일부만 입력된 티칭 파일은 단일 자세 이동 요청도 차단한다.

## 지원 단계와 남은 실물 작업

- MOVE_NAMED_POSE: 등록된 고정 자세를 조회해 backend에 전달한다. 카메라 자세 이름은 기존 camera_main_level_1/2_view_0/45/60과 일치한다.
- OPEN_DRAWER: closed_approach → closed_grasp → open_grasp → open_approach를 전달한다. 실제 그리퍼 파지/해제, grasp 구간 직선 이동과 서랍 상태 확인은 backend가 처리한다.
- CLOSE_DRAWER: 위 자세의 역순을 전달하며 그리퍼 제어와 현재 열림 상태 확인은 backend 책임이다.
- 트레이·임시 적치의 접근/배치/이탈 자세는 티칭 조회로 제공한다. 물품 좌표 없이 반환·수납 성공을 만들어내지 않는다.

STORE_ITEM/RETURN_ITEM/TEMP_MOVE_ITEM/RESTORE_ITEM은 이 고정 단계 연결부가 거절한다. 별도 ItemTransferExecutor에 물품 파지·이동·복원과 결과 기록을 구현했으며, 실제 인식·TF·경로 검사 등을 주입해야 한다. 통합 서버는 ItemTransferExecutor.execute_goal을 통해 고정 단계도 전달하여 미확정/복원 대기 차단을 적용한다. 상세 규약은 [ITEM_TRANSFER_GUIDE.md](ITEM_TRANSFER_GUIDE.md)에 있다. 기존 임시 반환 데모를 실물 실행 성공으로 바꿔 사용하는 기능은 없다.

## 오류와 재시작

같은 인스턴스에서는 동일 step_id의 재전송을 다시 실행하지 않으며, 동일 ID의 내용 변경은 EVENT_CONFLICT다. 실행 중 다른 요청은 BUSY로 차단한다. 실행 실패·예외·응답 유실·완료 지연이 생기면 후속 동작과 새 요청을 보류하며 자동 재실행·자동 원복을 하지 않는다.

이 정적 단계 연결부의 ID 캐시와 오류 잠금은 메모리 범위다. 프로세스 재시작 후에는 실물 상태와 이전 명령 완료 여부를 실행 노드/드라이버에서 확인해야 한다. 새 인스턴스를 만들었다고 복구가 끝난 것으로 판단하지 않는다. 기존 반환 결과의 파일 기반 기록 복구 기능은 별도로 유지된다.

새 ROS 실행 노드가 사용하는 ItemTransferExecutor는 이 정적 연결부 바깥에서 같은 TransferJournal에 고정 단계 시작/완료를 저장한다. 해당 진입점을 사용하면 재시작 후 완료 결과를 재현하고 중단·미확정 동작을 차단한다. 위 예시처럼 GuardedRobotConnection만 직접 호출하면 이 영속 보호가 없으므로 통합 서버에서 우회하지 않는다.

## 로봇을 움직이지 않는 검증

```bash
cd "/home/rokey/Documents/ChatGPT/ROKEY 협동로봇 2 2/return_selection_dev"
pwd -P
python3 check_teaching.py
python3 check_robot_connection.py
python3 check_doosan_driver.py
bash run_tests.sh --ros
```

미티칭 상태의 검사 도구 종료 코드 1은 의도한 차단 결과다. 설정 검사만 통과해도 backend_connected=false, motion_allowed=false, robot_motion_executed=false다. 테스트의 완성 좌표는 /tmp에만 만들며 실제 드라이버 대신 호출을 기록하는 가짜 실행부만 사용한다.
