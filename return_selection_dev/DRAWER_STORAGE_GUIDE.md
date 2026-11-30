# 첨부한 서랍 동작에서 물품 수납점 계산하기

새 계획은 사용자 요청대로 **열기 +160mm / 닫기 −160mm, 로봇 BASE X축**을 사용한다. 첨부한 47단계 기록은 `drawer_teaching/recorded_motion.txt`와 JSON에 원본 그대로 보존했다. TCP는 사용자가 확인한 `grip`, 현재 설정 `[0,0,250,0,0,0]`을 사용한다.

현재 구현 범위는 기록 분석, 160mm 보정 동작 계획, 서랍 내부 수납점·접근 높이 계산, 기존 `STORE_ITEM`용 `PlacementSlot` 변환이다. 로봇과 케이블은 연결하지 않았다. 실제 서랍 개폐·물품 수납을 성공했다는 뜻은 아니다.

## 1. 기록의 좌표 의미와 160mm 변경

`MoveJ`의 J1~J6는 관절각(deg)이다. `MoveL`의 ±155mm는 BASE 상대 이동량이다. 두 종류를 XYZ 절대좌표로 혼용하지 않는다. 설치된 M0609 URDF의 **base_link→link_6** 6관절 체인으로 명목 FK를 계산하고, 플랜지→grip 변환을 합성했다. `tool0`의 고정 회전과 `base` 이름의 별도 +450mm 분기는 합성하지 않았다. 추출 모델·원본 SHA256은 `drawer_teaching/m0609_joint_chain.json`에 있다. 아래 값은 컨트롤러 FK와 대조하기 전의 모델 계산값이다.

| 위치 | 1층 XYZ(mm) | 2층 XYZ(mm) |
| --- | --- | --- |
| 닫힌 손잡이 파지 TCP | 40.361, −460.628, −6.957 | 40.284, −460.667, 70.373 |
| 새 160mm 개방 후 손잡이 TCP | 200.361, −460.628, −6.957 | 200.284, −460.667, 70.373 |
| 닫기용 재파지 TCP, +5mm 보정 | 200.325, −459.912, −8.013 | 200.160, −459.878, 70.625 |
| 닫기 전 UP 상승량 | 약 1.359mm | 약 4.201mm |

**닫기용 재파지·UP의 기존 관절각은 155mm 개방 상태에 대응한다.** 새 계획에서는 두 TCP 목표 모두 +5mm 보정하고, 원래 관절각을 IK의 초기 분기 참조로 남긴다. 새 관절 목표는 컨트롤러 IK·FK·경로 검사를 거쳐야 한다. 기존 관절각을 그대로 보내고 −160mm만 밀지 않는다. UP 후 −160mm를 밀면 원본 −155mm 프로그램과 같은 닫힘 끝점이 된다.

`resolve_shifted_joint_targets()`는 실제 컨트롤러의 FK/IK 조회 함수를 받아, 원래 관절 자세의 **실제** FK에 +5mm를 적용하고 보정 관절 목표를 구한다. 다시 FK로 2mm/1도 일치를 검사하고 관절 분기·범위·손목 여유를 확인한다. 이동이나 IO 함수는 받지 않는다. 결과는 실행 전 전체 경로 검사에 전달해야 한다.

그리퍼 DO1 닫기·DO2 열기와 원본 ON→1초→OFF→1초도 보존했다. 파일의 `Random Position`은 수납점으로 쓰지 않는다. 기존 대칭 4자세 개폐 backend에 이 보정 계획을 자동 덮어쓰지 않았다. 실제 연결부는 MoveJ·MoveL·UP 구분과 새 IK 목표를 지원해야 한다.

## 2. 서랍 내부의 수납점

[실측 치수 자료](https://app.notion.com/p/428a73dff8f58112b4d0c5d3344daaa2)의 내부 259×161×60mm, 양쪽 5mm 여유를 사용한다. 위치 오차용 계획 여유 10mm도 별도로 적용한다. 10mm는 검증된 보정 오차 보장값을 뜻하지 않는다.

열린 상태의 내부 바닥 **앞쪽 중앙**을 F=(Fx,Fy,Fz)라고 정의한다.

- 서랍 바깥쪽: BASE +X, 안쪽: BASE −X, 좌우: BASE Y, 위쪽: BASE +Z.
- 차 키 40×83×17mm: 긴 방향을 서랍 깊이 방향으로, RG2 벌어지는 방향은 서랍 가로 방향으로 배치한다.
- 기본 물품 바닥 목표: **F에서 안쪽 80.5mm, 좌우 0mm, 놓기 여유 +2mm**.
- RG2의 보수적 전체 평면 외형 149×36mm와 물품 크기 중 큰 쪽을 함께 검사한다. 차 키의 허용 중심 범위는 안쪽 **56.5~104.5mm**, 좌우 **−40~+40mm**다.
- 물품 높이·놓기 여유·위치 여유가 내부 높이 60mm를 넘거나 그리퍼가 벽/바닥을 침범하면 계획을 거절한다. 상부가 실제로 열려 있는지도 별도 확인한다.

손잡이 파지점과 내부 바닥은 다르다. 손잡이 돌출 18mm와 개방량 160mm만으로 내부 바닥의 X/Z 오프셋이 정해지지 않는다. 따라서 기본 설정의 F는 비어 있다. 1층 손잡이의 음수 Z도 바닥 높이로 복사하지 않는다.

## 3. Base 좌표를 직접 재지 않고 바닥 위치 얻기

재연결 후 기존 읽기 전용 자세 수신과 카메라 창을 먼저 실행한다. 펜던트/검증한 드라이버로 해당 서랍을 **160mm 열린 상태**로 만들고 로봇을 정지시킨다. 카메라에 내부 바닥 네 모서리가 보여야 한다.

개발 폴더에서 별도 터미널로 실행한다.

```bash
bash cv_realsense_test/run.sh drawer-floor --level 1
```

독립 창의 **한 장으로 고정된 RGB-D 영상**에서 앞왼쪽→앞오른쪽→뒤오른쪽→뒤왼쪽 순으로 내부 바닥 모서리를 지정한다. 앞쪽은 손잡이 쪽이다. 벽·손잡이가 아닌 바닥을 클릭한다. 2층은 `--level 2`다. 브라우저를 사용하지 않는다.

이 도구는 현재 카메라를 새로 열거나 로봇에 연결하지 않는다. 기존 창이 저장한 동일 프레임 RGB·정렬 depth·intrinsics·관측 시각의 실제 플랜지 자세를 읽는다. 픽셀 주변 유효 depth, 실측 259×161mm 직사각형, 수평 바닥, BASE +X 개방 축을 검사한다. 바닥 후보는 아래에 저장된다.

```text
cv_realsense_test/output/window/drawer_floor_level_1.candidate.json
```

후보에는 원래 관측 시각과 `floor_anchor_confirmed=false`가 남는다. 창이 오래된 녹화 프레임을 열면 화면의 FROZEN 시각도 그대로 표시된다. 실제 열린 서랍과 점검해 설정에 적용하기 전 실행용 빈 공간 증거로 사용하지 않는다.

## 4. TCP 놓기 높이와 기존 STORE_ITEM 연결

물품을 잡은 직후, **들어 올리기 전** 실제 TCP Z와 물품 바닥 지지면 Z의 차이를 H로 기록한다. `held_tcp_height_mm()`는 Grip=1·Busy=0·수직 파지일 때 이 차이를 계산한다. 물품의 윗면 depth나 그리퍼 길이 250mm를 H 대신 넣지 않는다. 이 경로는 물품 중심을 잡은 것으로 확인한 경우를 지원한다. 다른 물품에 같은 파지 높이를 재사용하지 않도록 물품 종류도 묶는다.

```text
place_TCP = (Fx − 80.5mm, Fy, Fz + H + 2mm)
approach_TCP_Z = Fz + 60mm + 20mm + max(H, tool_lowest_below_TCP)
```

예를 들어 H=10mm이고 TCP가 그리퍼의 최저점인 경우, 기존 이송 정책의 `clearance_m`은 최소 **0.078m**가 필요하다. 이 예제값을 실측 H로 자동 확정하지 않는다.

`lockerbot_return_selection.drawer_storage.placement_slot()`은 다음을 확인한 후 기존 `store_planning.PlacementSlot`을 반환한다.

- 해당 층의 바닥 기준점·160mm 개방 프로필·상부 진입·현재 TCP/그리퍼와 중심 파지 기하.
- 실제 BASE 프레임 일치와 활성 TCP `grip` 일치.
- 해당 서랍이 열려 있음, 유효 기간이 남은 최신 빈 공간 증거, 충분한 테두리 이탈 높이.

이 슬롯을 기존 `LiveWorkflowRuntime`의 `slot_provider`에 공급한다. `ItemTransferExecutor`가 기존 집기→Grip 확인→이송→놓기→목적지 재인식→기록 흐름을 처리한다. 새 기하 모듈은 DB 성공을 직접 기록하거나 실행 플래그를 켜지 않는다. 실제 TF·IK·관절·설비 충돌과 시작 자세 검사는 기존 `validate_path` 연결부가 담당한다. 빈 공간과 서랍 상태는 실행 직전에 갱신해야 한다.

## 5. 연결 없이 지금 확인하는 명령

```bash
# Docker 내부 계산만. 네트워크/장치 접근 없음.
bash docker_project.sh drawer-preview --level 1 --item car_key --summary \
  --output drawer_teaching/output/level_1_storage_preview.json
bash docker_project.sh drawer-preview --level 2 --item car_key --summary \
  --output drawer_teaching/output/level_2_storage_preview.json

# 카메라로 얻은 바닥 후보를 설정 변경 없이 미리보기
bash docker_project.sh drawer-preview --level 1 --item car_key --summary \
  --floor-candidate cv_realsense_test/output/window/drawer_floor_level_1.candidate.json
```

설정은 `drawer_storage_config.json`이다. 바닥 관측은 `floor_anchor_opening_command_mm=160`인 상태와 연결한다. `held_item`에는 해당 물품의 실제 H와 중심 파지 확인을 입력한다. 기존 실행 설정은 유지되며, 케이블을 다시 연결해도 이 계산 도구가 자동으로 움직이지 않는다.

현재 결과에는 바닥/파지 높이가 없어서 실제 `place_tcp_base_m`은 null이다. 160mm 개방 계획과 서랍 로컬 수납점은 계산된다. 로봇에 연결한 뒤 바닥 관측과 컨트롤러 FK/보정 IK 검증이 끝나야 실제 수납 목표를 공급할 수 있다.

## 검증 결과

2026-11-30 Docker에서 서랍 기록·160mm FK/IK 어댑터·수납 기하·기존 물품 이송/수납 테스트 75개, RGB-D 및 바닥 네 모서리 계산 25개로 **100개 전부 통과**했다. 계산한 슬롯을 기존 `ItemTransferExecutor`에 전달해 여섯 번의 이송 이동·그리퍼 명령·목적지 확인·시험 DB 수납 기록까지 이어지는 테스트를 포함한다. 전부 가짜 장치/임시 DB 또는 수치 검사이며, 이번 작업 중 실제 서랍이나 물품을 움직이지 않았다.

미리보기 결과는 `drawer_teaching/output/level_1_storage_preview.json`, `level_2_storage_preview.json`에 저장했다. 기존 `robot_teaching.json`, 실행 허용 플래그, 운영 DB, 장치 설정은 변경하지 않았다.
