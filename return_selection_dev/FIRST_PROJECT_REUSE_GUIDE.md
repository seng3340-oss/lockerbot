# 1차 자료를 활용한 실물 설정·시험 순서

사용자가 1차와 같은 로봇·그리퍼·배선을 그대로 사용한다고 확인했다. DO2 열기·DO1 닫기·0.5초 명령 경로를 현재 실행부에 연결했고, 1차의 작업 순서와 좌표 변환 공식도 재사용한다. 1차 케이크·펜 좌표나 TCP 수치를 2차의 서랍·그리퍼 설정에 복사하지 않는다. 아래는 자료 분석과 시험 절차이며, 현재 장비에서 검증을 끝냈다는 뜻은 아니다.

## 1차 자료에서 확인한 사실

분석 대상은 1차 폴더의 `local-hmi-work/latest-hmi`, `local-hmi-work/Rokey_10_A_3`, `weight-review`, `cakeplate-coordinate-review`다. 아래 핵심 내용은 `latest-hmi` 워크트리 파일 기준이다. 해당 체크아웃의 HEAD는 `53559f4`이며, 파일의 설정/주석은 현재 장비의 실제 배선 확인을 대신하지 않는다.

| 자료 | 확인한 내용 | 2차에 활용 |
| --- | --- | --- |
| `ws_cobot1/src/cake_decorator/cake_decorator/doosan_robot.py` | 실물용 기본 경로는 제어박스 DO. 가상환경에서만 OnRobot 서비스 대체 | 배선 확인 시 DO 방식도 함께 확인. 자동 전환하지 않음 |
| `ws_cobot1/src/cake_decorator/config/workspace_config.yaml` | 열기 DO2, 닫기 DO1, 펄스 0.5초. 해당 DO 경로에서 폭·힘 인수는 호환용이며 전달되지 않음 | 같은 배선일 때 검토할 참고값. 현재 설정에 자동 입력하지 않음 |
| `scripts/contact_tcp.py`, `docs/PEN_TCP.md` | 알려진 케이크 상면 높이와 수직 펜을 가정한 한 점 TCP 추정. 새 TCP 등록·기존 설정 복원 기록 | 기존 TCP 조회·기록·복원 방식 재사용. RG2 파지 중심에 펜 전용 추정식 사용 금지 |
| `config/real_robot.json` | 케이크 상면 BASE Z=220mm, 펜촉 보정 활성화 | 케이크 전용 값이므로 이번 작업에 가져오지 않음 |
| `goal_mapping.py` | BASE mm·ZYZ 각도를 m·quaternion_xyzw로 변환 | 새 오프라인 티칭 입력 도구에 같은 공식 사용 |
| `drawing_geometry.py`, `docs/CYLINDER_PIXEL_CONTRACT.md` | 웹 캔버스 px를 케이크 실측 치수로 환산 | 카메라 depth/hand-eye 보정과 다름. 카메라 보정값으로 사용하지 않음 |
| `docs/ROBOT_ENVIRONMENT.md`, `doosan_robot.py` | 모델 m0609, 과거 로봇 IP·그리퍼 IP 구분, `/dsr01/dsr_controller2/...` 서비스 경로 | 현재 서비스 목록을 확인할 때 참고. 네임스페이스를 무조건 `/dsr01`로 가정하지 않음 |

확인한 자료에서 hand-eye 행렬이나 RealSense의 물품 depth를 BASE 좌표로 변환하는 완성된 보정 자료는 찾지 못했다. 포함된 vendor 카메라 예제와 URDF 카메라 장착 값은 실측 교정 완료 증거가 아니다.

## 시험 순서

### 1. 현재 상태를 읽고 기존 설정을 기록

`rs_dev`에서는 기존 로봇 워크스페이스를 source한 뒤 `/opt/lockerbot/setup.bash`를 source한다. 여기서 로봇 bringup은 평소 사용하는 장비 실행 방법을 사용한다. 이 안내의 설정 검사기나 새 변환 도구는 bringup을 실행하지 않는다.

```bash
ros2 service list | rg 'get_current_tcp|get_current_pose|set_ctrl_box_digital_output|sendCommand'
ros2 topic list | rg 'onrobot|camera|depth|camera_info|tf'
```

목록에서 실제 경로를 먼저 찾는다. 1차처럼 아래 경로가 있을 때만 다음 읽기 전용 요청을 사용한다.

```bash
ros2 service call /dsr01/dsr_controller2/tcp/get_current_tcp dsr_msgs2/srv/GetCurrentTcp '{}'
ros2 service call /dsr01/dsr_controller2/system/get_current_pose dsr_msgs2/srv/GetCurrentPose '{space_type: 1}'
```

현재 TCP 이름, TCP 오프셋/방향, Tool Weight·무게중심, 현재 자세를 펜던트와 함께 기록한다. `CakePen_...`은 1차 펜용 TCP일 수 있다. 펜촉 TCP를 RG2의 파지 중심으로 간주하지 않는다.

`doosan_driver.json.namespace`에는 관측한 서비스 경로에서 `/motion/move_line` 앞부분을 넣는다. 실제 경로가 `/dsr01/dsr_controller2/motion/move_line`이면 namespace는 `/dsr01/dsr_controller2`다. 현재 기본 파일은 현재 이 1차 경로로 맞췄지만, 실제 목록이 다르면 그 경로를 사용한다. 이 값만 바꾼다고 실행이 활성화되지는 않는다.

### 2. 그리퍼 제어 방식을 먼저 결정

같은 장비와 배선이라는 확인에 따라 DO2 열기/DO1 닫기를 기본으로 사용한다. 장치가 실제로 실행하는 개방 폭·닫힘 목표·힘과 파지 완료 피드백은 별도로 확인한다.

- 현재 명령은 DO 펄스이고, 실제 파지·개방 피드백은 별도로 확인한다. 기본 `/onrobot/status`가 실제 상태를 발행해야 하며, 없다면 실제 피드백 연결 전 자동 이동은 차단된다.
- 1차의 `width_mm`/`force_n`은 DO 경로에서 실제 명령에 사용되지 않았다. 당시 YAML의 20N을 이번 장비의 실제 파지력으로 확정할 수 없다.
- DO가 어떤 장치의 어떤 동작을 트리거하는지 확인하고, 해당 장치에 설정된 폭·힘도 확인한다.
- 현재 ROS/Modbus 경로를 쓴다면 드라이버가 시작할 때 40N을 기본으로 잡는 점을 먼저 해결한다. `force_limit_confirmed=true`는 힘을 바꾸지 않는다. 테스트 전에 명시적인 힘 설정 경로를 마련하거나 드라이버의 목표 힘을 확인한 값으로 설정·재빌드해야 한다.
- 기존 `i`/`d` 명령도 단순한 설정 변경이 아니라 현재 목표 폭으로 동작을 보낼 수 있다. 안전한 힘 설정 전용 명령으로 간주하지 않는다.

팔을 멈춘 상태에서 주변을 비우고 담당자가 확인한 방식으로 그리퍼 개폐만 시험한다. DO 펄스 성공/고정 대기만으로 실제 물품 파지 성공을 확정하지 않는다. 후속 자동 이동에는 실제 파지·개방 피드백 연결이 필요하다.

### 3. 이번 작업의 RG2 TCP를 확인·교정

2026-11-30 사용자가 알려준 현재 TCP 설정은 아래와 같다. 펜던트 설정값 보고이며, 실제 파지 중심에 대한 교정 완료를 뜻하지 않는다.

| 항목 | 사용자 제공값 |
| --- | --- |
| 플랜지 기준 TCP 위치 | X=0, Y=0, Z=250mm (ROS 길이 단위로는 0, 0, 0.25m) |
| 플랜지 기준 TCP 회전 | 세 성분 모두 0도 |
| TCP 프리셋 이름 | `grip` (사용자 확인). 이름만 코드 설정에 입력했고 실물 오프셋은 변경하지 않음 |
| 250mm 지점의 물리적 기준 | 그리퍼 끝 기준이라는 사용자 설명. 이후 완전히 닫힌 상태의 끝점일 가능성을 제시했으므로 개폐 폭 기준은 미확정. 펜용 TCP는 별도 |

사용자가 `grip`은 그리퍼 끝 기준이고 펜용 TCP는 별도로 있다고 확인했다. 따라서 펜용 TCP가 남아 있을 가능성만을 이유로 `grip`을 초기화하거나 펜촉 보정식을 적용하지 않는다. 이번 작업은 이 그리퍼 끝 TCP를 기준으로 물체별 집기 높이·손가락 삽입 깊이를 정한다. 물체 중심/상면의 CV 좌표를 그대로 TCP 목표로 사용하지 않고, 실제 손끝과 물체의 접촉 관계에 맞게 변환한다. 이 확인은 기준점의 정의에 대한 것이며 수치 오차와 폭별 손끝 변화의 실물 검증은 별도다.

이 값은 플랜지에서 TCP까지의 변환이다. 로봇 BASE 기준 현재 TCP 높이가 250mm라는 뜻이 아니며, `robot_teaching.json`의 작업 자세로 그대로 복사하지 않는다. 이미 활성 TCP가 적용된 BASE 작업 좌표를 티칭할 때 Z에 250mm를 다시 더하지 않는다. 회전 0도는 플랜지와 TCP 축이 정렬되었다는 뜻이며, 현재 TCP가 BASE에 대해 수직 아래인지 여부는 실제 로봇 자세로 별도 확인한다.

첨부 치수표에 대한 판단: 손가락 24/11.6/7mm는 표에 도면 참고값으로 표시되어 있으며, 장착 패드는 30×20×2mm로 기재되어 있다. 213×149×36mm는 제조사 전체 외형 치수다. 해당 표의 2-9(TCP에서 손가락 끝까지 거리)는 여전히 '설정 확인 필요'로 남아 있다. 따라서 이 표만으로 Z=250mm의 기준 폭이나 교정 오차를 확정하지 않는다. 전체 외형 높이를 플랜지 원점부터 TCP까지 거리로 대체하거나, 장착 방향·겹침을 모른 채 손가락/패드 치수를 합산하지 않는다. 닫힌 상태와 사용할 파지 폭에서 플랜지 원점→정의한 손끝 기준점의 XYZ를 확인하는 정보가 추가로 필요하다.

250mm가 맞는지 확인하는 순서:

1. 현재 `grip`의 6값을 보관하고 검사용 TCP는 별도 이름으로 복사한다. 전부 0으로 초기화하면 기준점은 손끝이 아니라 플랜지 원점이 된다.
2. 시험에 사용할 그리퍼 폭을 정하고 유지한다. 양쪽 안쪽 접촉면의 중간과 실제 물체를 잡을 높이로 파지 기준점을 정의한다. 손끝 끝단과 접촉면 중앙은 다를 수 있다.
3. 로봇이 정지한 상태에서 플랜지 원점부터 그 기준점까지 위치를 도면/측정으로 확인한다. 단순히 총 길이가 250mm인지만 보지 말고 플랜지 기준 X/Y 편심도 함께 확인한다. 이는 대략적인 일치 점검이며 정밀 교정을 대신하지 않는다.
4. 주변이 비어 있는 수동 저속 상태에서 실제 기준점 또는 교정 지그 표시를 고정 기준점과 비교한다. 눌러 접촉시킨 상태로 강제 회전하지 않는다. TCP 위치를 유지하는 자세 조그로 서로 다른 두 축에 대해 조금씩 기울였을 때 물리 기준점이 같은 위치에 남는지 확인한다. 조인트 J6 또는 Z축 회전 하나만으로는 Z 오차를 검출하기 어렵다.
5. 펜던트 XYZ가 같다는 표시만으로 통과시키지 않는다. 잘못된 TCP여도 제어기 표시 XYZ는 일정할 수 있으므로 실제 기준점의 이동을 확인한다.
6. 위치가 벗어나면 해당 제어기 버전의 TCP 다점 교정/자동 계산 절차로 보정한다. 계산된 XYZ와 별개로 TCP 축 방향도 확인한다. 폭을 바꾸면 RG2 손끝 위치가 변하므로 사용할 폭에서도 재확인하고, 바뀌는 집기 깊이는 별도 보정한다.

펜던트의 Tool/TCP 설정에서 사용할 파지 기준점과 툴 축을 정한다. 보통 양쪽 손끝 사이의 작업 기준점을 사용하되 손끝 구조와 기준 개방 폭을 함께 기록한다. 장착 도면·측정과 해당 제어기 버전의 TCP 교정 기능을 사용한다. 기존 설정은 보관하고 새 이름으로 등록한다.

1차 `contact_tcp.py`의 BASE 높이 220mm와 '현재 TCP XY가 실제 펜촉 XY와 같다'는 가정은 사용하지 않는다. 이 한 점 계산으로 RG2의 전체 TCP와 카메라 외부 보정이 구해지는 것은 아니다.

새 TCP를 실제 활성화하고, 저속 수동 점고정 시험으로 기준점이 유지되는지 확인한다. RG2는 개폐에 따라 손끝 위치가 변하므로 사용할 파지 폭에서도 기준점·접근 높이를 확인한다. 현재 실행부가 이를 자동 깊이 보상한다고 가정하지 않는다. 툴 무게는 그리퍼 외에 Quick Changer·브래킷·카메라 등을 포함하며 무게중심도 확인한다.

입력 위치:

- `doosan_driver.json.frames.controller_tcp_name`: 컨트롤러에서 실제 선택한 TCP 이름.
- `robot_teaching.json.base_frame`, `doosan_driver.json.frames.base_frame`, `robot_connection.json.workspace.frame_id`: 같은 실제 BASE 기준 TF 프레임.
- `robot_teaching.json.tcp_frame`, `doosan_driver.json.frames.tcp_frame`: 같은 실제 파지 TCP의 TF 프레임.
- `base_is_dr_base`: 그 BASE 대응을 확인한 뒤 표시.

컨트롤러 TCP 프리셋 이름과 ROS TF 프레임 이름은 다른 종류의 값이다. 문자열을 채워도 TF가 자동 발행되지는 않는다. 최근 두산 TCP 설정 화면의 회전 입력은 ZYX이며, DRL 작업 자세의 ZYZ와 혼용하면 안 된다. 실제 제어기 버전의 화면 표기를 확인한다.

### 4. 카메라 없이 고정 위치 한 개에서 수동 집기·놓기

한 물품·트레이 한 위치부터 펜던트 저속 수동 이동으로 확인한다.

```text
열기 → 접근 위치 → 집기 높이 → 닫기/파지 확인
→ 수직 상승 → 놓기 위치 상공 → 놓기 높이
→ 열기/해제 확인 → 수직 이탈
```

1차의 pick/place 순서는 참고하되, 1차 케이크·펜 거치대의 숫자와 속도는 사용하지 않는다. 초기 시험에서는 카메라 좌표와 서랍 자동 동작을 동시에 섞지 않는다. 실패한 부분이 TCP인지 그리퍼인지 먼저 구분한다.

### 5. 실제 고정 위치를 티칭 JSON에 입력

현재 전체 실행부는 아래 20개 고정 자세를 요구한다. 초기 한 점 시험은 펜던트로 하고, 전체 티칭을 완료하기 전에는 전체 실행부의 검사를 끄지 않는다.

| 위치 | 입력할 역할 |
| --- | --- |
| 1층·2층 서랍 각각 | `handle.closed_approach`, `closed_grasp`, `open_grasp`, `open_approach` |
| 1층·2층 관측 각각 | `observation.0`, `.45`, `.60` |
| 트레이·버퍼 각각 | `approach`, `place`, `retreat` |

서랍의 closed/open은 서랍 상태를 뜻한다. 관측 45/60은 관측 자세의 식별자이며 각도 숫자를 quaternion에 직접 넣는 뜻이 아니다. 물품 자체의 집기 위치는 고정 티칭으로 대체하지 않고 매번 최신 인식에서 얻는다.

펜던트에서 BASE 기준 **절대 작업 좌표** `[X,Y,Z,A,B,C]`를 기록한다. 관절각 `posj`나 상대 이동량은 입력하지 않는다. 1차 YAML에는 관절 자세와 작업 자세가 함께 있으므로 6개 숫자라는 이유만으로 같은 형식으로 취급하면 안 된다.

새 `convert_taught_pose.py`는 1차 `goal_mapping.py`의 공식을 재사용한다. 아래 `X Y Z A B C`는 설명용 자리 표시이며 자기 실측 숫자로 바꿔야 한다.

```bash
# rs_dev의 기존 /project 마운트에서 새 입력 도구 실행
cd /project/return_selection_dev
python3 convert_taught_pose.py --space task --mode absolute --reference base --pose X Y Z A B C
```

출력의 `position`(m), `orientation`(quaternion x,y,z,w), `taught`를 해당 `null` 항목 대신 넣는다. 기본 `taught=false`다. 실제 위치를 확인한 항목만 true로 표시하거나 `--confirmed-taught`를 사용한다. 이 도구는 JSON 파일을 수정하거나 로봇에 연결하지 않는다.

### 6. 작업 범위·접근 높이·파지 프로필 입력

| 파일/필드 | 어떻게 정하는가 |
| --- | --- |
| `robot_connection.json.workspace.min_position/max_position` | BASE 기준 실제 허용 작업 구간의 최소·최대 XYZ(m). 서랍·설비 충돌 검사는 별도 |
| `doosan_driver.json.motion` | 실제 시험한 선형/회전 속도·가속도와 도달 허용 오차. 선형 mm/s·mm/s², 회전 deg/s·deg/s² |
| `doosan_driver.json.gripper.open_width_mm` | 물품을 확실히 놓을 수 있는 실측 폭(mm). `width_tolerance_mm`은 확인된 오차 |
| `doosan_driver.json.gripper.close_command` | 서랍용 목표. DO 모드에서는 확인한 `digital_close_command` 프리셋과 같아야 함 |
| `gripper.digital_profile_confirmed`, `digital_close_command` | 장치의 실제 개방 폭·닫힘 목표·힘을 확인하고 기록. DO만으로 물품별 폭을 바꾸지 않음 |
| `TransferContext.close_command`, `grasp_profile_confirmed` | 물품별 확인된 파지 폭과 확인 표시. 별도 물품 프로필 JSON 로더는 현재 제공하지 않음 |
| `item_transfer.json.clearance_m` | 집기/놓기 지점 위로 필요한 접근·이탈 높이(m). 현재 코드는 BASE +Z를 위로 사용 |
| `item_transfer.json.max_vertical_tilt_degrees` | 확인한 수직 파지 허용 각도. 현재는 TCP +Z가 BASE 아래쪽을 향하는 조건 |
| `item_transfer.json.placement_tolerance_m` | 목적지 인식에서 허용할 실측 위치 오차(m) |

로봇 작업 범위 사각 상자는 전체 경로의 충돌 검사를 대신하지 않는다. `force_limit_confirmed`는 실제 파지력 제어 방식까지 확인한 경우에만 표시한다. DO 사용 시 폭·힘이 어디에 설정되는지도 별도로 확인한다.

### 7. 카메라 좌표 변환 교정·검증

1차의 웹 캔버스 pixel_to_mm은 사용할 수 없다. 이번에는 아래 경로가 필요하다.

```text
RGB 물품 영역 + 정렬된 depth + 해당 영상의 CameraInfo
→ 카메라 optical 좌표의 3D 집기 후보
→ 관측 시각의 카메라↔로봇 변환
→ 물품/손끝 구조를 반영한 실제 TCP 목표 자세
```

카메라 고정 방식에 따라 교정 대상을 나눈다.

- 외부 고정 카메라: BASE와 카메라 사이의 고정 변환을 구한다.
- 손목 카메라: flange/고정 장착 프레임과 카메라 사이 변환을 구하고, 관측 시각의 로봇 자세와 합성한다.

체커보드/ChArUco 등 실측 치수를 아는 표적과 여러 위치·방향의 로봇 자세를 사용해 교정한다. 다른 축 회전 없이 한 위치만 맞춰 얻은 offset을 전체 작업 공간에 적용하지 않는다. 카메라 내부 파라미터와 RGB-depth 정렬도 먼저 확인한다.

RealSense를 쓰면 raw depth 값에 해당 장치의 depth scale을 적용하고, 픽셀을 선택한 영상과 같은 좌표계의 intrinsics로 deprojection한다. depth 0·결측·경계/배경 값은 유효한 물품 위치로 취급하지 않는다. 물품 상면 점 자체가 바로 TCP 목표는 아니다. 손끝 위치·파지 깊이·자세를 반영해야 한다.

저장 위치는 ROS TF의 교정 변환과 실물 `transform_pose` 구현이다. 현재 네 JSON 중 하나에 4×4 행렬을 임의의 새 필드로 넣어도 적용되지 않는다. 카메라가 움직이면 고정 변환 하나만 발행해서는 안 된다. 이미 BASE TCP 목표로 변환된 인식을 다시 변환하지 않도록 계약을 맞춘다.

검증은 먼저 로봇을 움직이지 않고 RViz/숫자로 비교한다. 교정에 사용하지 않은 여러 점과 서로 다른 높이에서 수동 측정 BASE 좌표와 CV 변환 결과를 비교한다. 물품·손끝·여유 공간에 필요한 허용 오차 안에 들어오고 좌우/위아래·축 방향이 일치할 때만 다음 단계로 진행한다.

### 8. CV 목표 상공 이동부터 단일 물품 이송까지

인식된 목표보다 위의 접근점까지만 확인하고 물체를 집지 않는다. 독립적으로 확인한 BASE 좌표와 맞으면, 한 물품에 대해 한 단계씩 하강·파지·들기·놓기를 진행한다. 파지 확인 뒤에만 들어 올리고, 해제·이탈 뒤 목적지 영상에서 같은 물품을 확인해야 성공으로 기록한다.

실제 `resolve_context`, `transform_pose`, `validate_path`, `verify_placement` 연결은 별도 구현이 필요하다. 이 절차와 JSON 입력만으로 해당 함수가 자동 생성되지는 않는다. 배포의 활성화 플래그만 켜서 우회하지 않는다.

### 9. 한 층 서랍부터 전체 순서 시험

트레이↔버퍼 단일 이송 → 1층 서랍 개폐 → 1층 수납/반환 → 2층 → 가림 물품 임시 이동/복원 순서로 확장한다. 임시 이동한 물품이 남으면 서랍 닫기를 진행하지 않는다. 실패·응답 유실 뒤에는 실물 상태와 기록을 확인하고 같은 작업을 자동 재실행하지 않는다.

## 값 입력 후 오프라인 검사

```bash
cd /project/return_selection_dev
python3 check_teaching.py
python3 check_robot_connection.py
python3 check_doosan_driver.py
python3 check_item_transfer.py
```

기본 파일은 비활성·미입력이므로 STATE_UNKNOWN/종료 코드 1이 나올 수 있다. 티칭 검사 OK와 실제 실행 가능 여부는 다르다. 검사를 통과시키려고 미확인 값을 채우거나 실행을 켜지 않는다.

## 제조사/SDK 근거

- [두산 M/H Tool Settings](https://manual.doosanrobotics.com/en/user-manual/3.7.1/1-m-h-series/tool-settings): 플랜지 기준 TCP와 툴 무게 설정. 실제 제어기 버전의 각도 규약 확인 필요.
- [두산 ZYZ 작업 자세](https://manual.doosanrobotics.com/en/programming-manual/3.7.1/publish/rotm2eul-rotm).
- [RealSense projection/deprojection](https://dev.realsenseai.com/docs/projection-in-realsense-sdk-2-0/).
- [OpenCV hand-eye calibration](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html).

새 변환 도구는 Docker에서 9개 오프라인 검증을 통과했다. 1차 공식과의 회전/단위 일치, 관절·상대·TOOL 좌표 거절, 현재 티칭 JSON 로더 호환과 ROS/Modbus 무임포트를 확인했다. 실제 장비는 연결하거나 동작시키지 않았다.
