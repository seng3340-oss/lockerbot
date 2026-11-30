# 원본 서랍 동작과 물품 수납점

현재 기준은 사용자가 제공한 **원본 47단계**다. 열기 **BASE X +155mm**, 닫기 **BASE X −155mm**를 사용한다. 관절값·닫기 전 재파지·UP·DO1/DO2·ON 후 1초 및 OFF 후 1초 대기를 바꾸지 않는다. 추가 5mm 이동이나 관절 목표 보정은 하지 않는다.

현재 사용자가 먼저 할 일은 [원본 기준 다음 단계](ORIGINAL_DRAWER_NEXT_STEPS.md)에 있다. 기본 `sessions.sh store/return`은 수동 서랍 개폐와 최소 10초 대기를 유지한다. 선택 recorded 모드는 원본 단계와 별도 CV 연결 이동을 제어기 FK/IK로 검사한 뒤 실행한다. 1층 단일 물품 현장 시험의 준비 순서는 위 안내를 따른다.

## 1. 원본과 현재 적용 정책

원본은 `drawer_teaching/recorded_motion.txt`, 구조화한 기록은 같은 폴더의 JSON에 보존했다. 원본 해시는 변경하지 않았다. TCP는 확인된 `grip=[0,0,250,0,0,0]`을 사용한다.

- `MoveJ`의 J1~J6는 관절각이며 원본 그대로 유지한다.
- `MoveL`의 ±155mm는 BASE 상대 이동량이다. 손잡이 접근·재파지·UP를 반대 순서로 추정하지 않는다.
- `compensated_program()`은 기존 호출 이름만 유지하며 현재는 원본 부분 프로그램을 그대로 반환한다. 160mm 요청과 원본을 바꾼 이동량은 거절한다.
- 설정에 남은 `reported_full_extension_mm=160`은 예전에 전달받은 기구의 개방량 정보다. 실행 이동량이 아니며 더 밀거나 당기는 근거로 사용하지 않는다.
- 155mm 명령이 실제 서랍의 변위와 정확히 같은지는 기구·파지 상태에 따라 현장에서 확인한다. 바닥 영역은 원본 동작의 최종 열림 상태에서 얻는다.

명목 M0609 모델로 구한 참고 XYZ(mm)는 다음과 같다. 컨트롤러 FK 대조 전의 추정치이며 실행 목표로 확정한 값은 아니다.

| 위치 | 1층 | 2층 |
|---|---|---|
| 닫힌 손잡이 TCP | 40.361, −460.628, −6.957 | 40.284, −460.667, 70.373 |
| 원본 +155mm 후 손잡이 TCP | 195.361, −460.628, −6.957 | 195.284, −460.667, 70.373 |
| 원본 닫기용 재파지 TCP | 195.325, −459.912, −8.013 | 195.160, −459.878, 70.625 |
| 원본 UP 상승량 | 약 1.359mm | 약 4.201mm |

현재 계산부는 관절 기록의 좌표 해석과 내부 수납점 후보를 만든다. 실행 연결부는 recorded_drawer_runtime.py에 있다. 원본 MoveJ·상대 MoveL·DO·WAIT와 실제 완료 피드백을 연결했으며, 기본 실행 허용은 꺼져 있다.

## 2. 서랍 내부의 수납점

[실측 치수 자료](https://app.notion.com/p/428a73dff8f58112b4d0c5d3344daaa2)의 내부 259×161×60mm, 양쪽 5mm 여유를 사용한다. 위치 오차용 계획 여유 10mm도 별도로 적용한다. 10mm는 검증된 보정 오차 보장값을 뜻하지 않는다.

열린 상태의 내부 바닥 **앞쪽 중앙**을 F=(Fx,Fy,Fz)라고 정의한다.

- 서랍 바깥쪽: BASE +X, 안쪽: BASE −X, 좌우: BASE Y, 위쪽: BASE +Z.
- 차 키 40×83×17mm: 긴 방향을 서랍 깊이 방향으로, RG2 벌어지는 방향은 서랍 가로 방향으로 배치한다.
- 기본 물품 바닥 목표: **F에서 안쪽 80.5mm, 좌우 0mm, 놓기 여유 +2mm**.
- RG2의 보수적 전체 평면 외형 149×36mm와 물품 크기 중 큰 쪽을 함께 검사한다. 차 키의 허용 중심 범위는 안쪽 **56.5~104.5mm**, 좌우 **−40~+40mm**다.
- 물품 높이·놓기 여유·위치 여유가 내부 높이 60mm를 넘거나 그리퍼가 벽/바닥을 침범하면 계획을 거절한다. 상부가 실제로 열려 있는지도 별도 확인한다.

손잡이 파지점과 내부 바닥은 다르다. 손잡이 돌출 18mm와 원본 개폐 이동량만으로 내부 바닥의 X/Z 오프셋이 정해지지 않는다. 따라서 기본 설정의 F는 비어 있다. 1층 손잡이의 음수 Z도 바닥 높이로 복사하지 않는다.

## 3. Base 좌표를 직접 재지 않고 바닥 위치 얻기

재연결 후 기존 읽기 전용 자세 수신과 카메라 창을 먼저 실행한다. 펜던트/검증한 드라이버로 해당 서랍을 **원본 +155mm 명령에 해당하는 열림 상태**로 만들고 로봇을 정지시킨다. 카메라에 내부 바닥 네 모서리가 보여야 한다.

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

- 해당 층의 바닥 기준점·원본 155mm 개폐 프로필·상부 진입·현재 TCP/그리퍼와 중심 파지 기하.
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

설정은 `drawer_storage_config.json`이다. 바닥 관측은 `floor_anchor_opening_command_mm=155`인 상태와 연결한다. `held_item`에는 해당 물품의 실제 H와 중심 파지 확인을 입력한다. 기존 실행 설정은 유지되며, 케이블을 다시 연결해도 이 계산 도구가 자동으로 움직이지 않는다.

현재 결과에는 바닥/파지 높이가 없어서 실제 `place_tcp_base_m`은 null이다. 원본 155mm 개폐 계획과 서랍 로컬 수납점은 계산된다. 로봇에 연결한 뒤 바닥 관측과 컨트롤러 FK 대조·경로 검토이 끝나야 실제 수납 목표를 공급할 수 있다.

## 검증 범위

원본 관절·재파지·UP·IO·WAIT·±155mm 보존과 과거 160mm 설정/관측 재사용 차단을 Docker에서 검사한다. 수치 검사·가짜 장치 검증이며 실제 서랍 동작 성공을 의미하지 않는다. 결과는 `reviews/cv_session_validation.json`에 기록한다.
