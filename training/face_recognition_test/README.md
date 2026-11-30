# 팀원 얼굴 인식 테스트 (학습 없음)

팀원 4명의 얼굴을 **추가 학습 없이** 알아보는지 확인하는 테스트 스크립트입니다.
이미 수백만 장으로 학습된 얼굴 인식 모델(InsightFace ArcFace)이 얼굴을 512개 숫자(임베딩)로 바꿔 주고,
등록해 둔 팀원 임베딩과 **코사인 유사도**를 비교해서 누구인지 판단합니다.
ROS2 없이 단독으로 돌아갑니다. (ROS에서 RealSense 노드를 켜 둔 상태면 카메라가 "사용 중"이라 안 열리니 먼저 끄세요.)

## 동작 방식

1. **등록**: 1인당 사진 1~3장 → 얼굴 찾기 → 임베딩 추출 → `face_db_insightface.npz` 에 저장
2. **인식**: 카메라/사진 속 얼굴마다 임베딩 추출 → 등록된 모든 사진과 유사도 계산 → 사람별 최고 점수
3. **판정**: 1등 점수가 **기준값(threshold) 이상**이면 그 사람, 아니면 **Unknown**
   - `--margin 0.05` 를 주면 "1등과 2등 점수 차이가 0.05 이상일 때만 인정"도 추가됩니다 (애매하면 Unknown).

| 모델 (`--backend`) | 내용 | 기본 기준값 | 비고 |
|---|---|---|---|
| `insightface` (기본) | RetinaFace 검출 + ArcFace R50 (buffalo_l) | 0.40 | 정확함. 처음 실행 때 약 280MB 자동 다운로드 (`~/.insightface/models/`) |
| `sface` | OpenCV YuNet + SFace | 0.363 | 가벼움. insightface 설치가 안 될 때 예비용 (신분증 테스트와 같은 모델) |

두 모델은 임베딩이 서로 달라서 DB 파일도 따로 씁니다 (`face_db_insightface.npz`, `face_db_sface.npz`).
모델을 바꾸면 등록도 다시 해야 합니다.

## 설치 (한 번만)

```bash
cd face_recognition_test
bash install.sh             # 가상환경(.venv) 만들고 필요한 것 설치 (5~10분)
source .venv/bin/activate   # 새 터미널마다 이것부터
```

NVIDIA GPU가 있으면 `pip uninstall -y onnxruntime && pip install onnxruntime-gpu` 로 바꾸면 빨라집니다.
(CPU만으로도 buffalo_l 기준 대략 초당 몇 장은 나옵니다. 느리면 `--det-size 320` 또는 `--model buffalo_s`)

## 1) 얼굴 등록

**방법 A: 사진 폴더로 한 번에 (추천)**

폴더 이름이 곧 사람 이름입니다.
```
photos/
  홍길동/  1.jpg  2.jpg  3.jpg
  김철수/  1.jpg  2.jpg
  이영희/  1.jpg
  박민수/  1.jpg  2.jpg  3.jpg
```
```bash
python face_test.py enroll --dir photos
```

**방법 B: 카메라로 바로 찍어서**
```bash
python face_test.py enroll --name 홍길동 --source realsense      # D435i
python face_test.py enroll --name 홍길동 --source webcam:0       # 웹캠
```
창이 뜨면 얼굴을 가운데 두고 **스페이스바**로 3장 촬영 (정면 / 살짝 왼쪽 / 살짝 오른쪽 추천). `Q` = 그만.

**등록 관리**
```bash
python face_test.py list                       # 누가 몇 장 등록됐는지 + 사람끼리 유사도
python face_test.py remove --name 홍길동        # 한 사람 지우기
python face_test.py enroll --dir photos --replace   # 사진 폴더에 있는 사람들 기존 등록을 지우고 다시
python face_test.py enroll --dir photos --reset     # DB 전체 새로
```

등록이 끝나면 **"등록된 사람끼리의 유사도"** 가 나옵니다. 서로 다른 사람끼리 0.35를 넘으면 경고가 뜨는데,
그 경우 사진을 더 다양하게(밝기·각도) 넣어주세요. 보통 서로 다른 사람은 0.0~0.2 근처입니다.

**좋은 등록 사진**
- 얼굴 폭이 최소 80px 이상 (너무 작으면 경고가 뜹니다)
- 정면 1장 + 약간 옆 1~2장, 안경을 쓰고 벗는 사람이면 두 경우 모두
- 실제 로봇 카메라(D435i)로 찍은 사진을 1장 이상 넣으면 현장 정확도가 올라갑니다
- 얼굴이 여러 개인 사진은 **가장 큰 얼굴만** 등록됩니다

## 2) 인식

```bash
python face_test.py recognize --source realsense        # D435i 실시간
python face_test.py recognize --source webcam:0 --flip  # 웹캠 (거울처럼 좌우 반전)
python face_test.py recognize --source test.jpg         # 사진 1장
python face_test.py recognize --source ./사진폴더        # 폴더 안 사진 전부 (아무 키 = 다음)
```

화면 표시
- **초록 상자** = 등록된 팀원, 이름과 유사도 점수
- **빨간 상자** = Unknown, 점수와 "가장 비슷: ○○" (기준값에 얼마나 못 미쳤는지 볼 수 있음)
- **왼쪽 위** = 현재 기준값, FPS, 그리고 화면에서 가장 큰 얼굴의 **사람별 점수 막대** (노란 세로선 = 기준값)

카메라 모드 키

| 키 | 기능 |
|---|---|
| `Q` / `ESC` | 종료 |
| `S` | 지금 화면을 `results/` 에 저장 + 터미널에 결과 출력 |
| `+` / `-` | 기준값을 0.02씩 올리고 내리기 (실시간으로 Unknown 경계 확인) |
| `L` | 지금 결과를 CSV에 1회 기록 (`--log` 필요) |
| `A` | 0.5초마다 자동 기록 켜기/끄기 (`--log` 필요) |

사진 입력이면 결과 그림이 `results/result_파일이름.jpg` 로 저장됩니다. `--no-show` 로 창 없이 저장만 할 수 있어요.

**CSV 기록**
```bash
python face_test.py recognize --source realsense --log --label 형광등_1m
```
`results/recognize_날짜.csv` 에 시간, 조건, 결과, 1·2등 점수, 얼굴 폭, 사람별 점수가 쌓입니다.

## 3) 평가: 정확도 + 추천 기준값

등록에 쓰지 않은 **다른 사진**으로 테스트 폴더를 만듭니다. 팀원이 아닌 사람 사진은 `unknown/` 에 넣으세요.
```
test_photos/
  홍길동/  ...jpg (등록 사진과 다른 날, 다른 조명이면 더 좋음)
  김철수/  ...
  이영희/  ...
  박민수/  ...
  unknown/ ...jpg (팀원이 아닌 사람)
```
```bash
python face_test.py eval --dir test_photos
```
나오는 것
- 기준값에서의 정확도, **다른 팀원으로 착각** / **팀원인데 Unknown** / **미등록자를 팀원으로 착각** 횟수
- 혼동표 (행 = 정답, 열 = 예측), 틀린 사진 목록
- 본인 점수의 최솟값 vs 남과의 점수 최댓값 (이 둘이 겹치지 않으면 완벽하게 구분되는 것)
- 기준값 0.20~0.70 별 결과표와 **추천 기준값**

추천 기준값은 "남으로 착각 + 미등록자 통과"가 가장 적고 정확도가 가장 높은 구간의 가운데 값입니다.
보안 쪽(미등록자가 통과하면 안 됨)이 더 중요하면 추천값보다 조금 높게 쓰세요.

## 기준값 고르는 법 (출발점, 실측으로 조정하세요)

아래 숫자는 일반적인 경험치이고, 이 프로젝트 환경에서 검증된 값은 아닙니다. `eval` 결과로 정하세요.

- **insightface (ArcFace)**: 같은 사람은 보통 0.5 이상, 다른 사람은 0.2 이하. 기본 0.40.
  - 조명이 어둡거나 얼굴이 작으면(멀면) 본인 점수가 0.3대로 떨어질 수 있습니다.
- **sface**: OpenCV 공식 기준 0.363.
- 팀원끼리 헷갈리면 `--margin 0.05~0.1` 을 추가해 보세요.

## 추천 실험 순서

같은 조건에서 `--label` 만 바꿔 `--log` 로 기록하면 나중에 비교하기 쉽습니다.

1. 거리: `0.5m` / `1m` / `2m` (얼굴 폭이 몇 px일 때부터 점수가 떨어지는지)
2. 각도: 정면 / 옆으로 30도 / 고개 숙임
3. 조명: 형광등 / 역광(창문 등지고) / 어두움
4. 마스크·모자·안경
5. 등록 사진 수: 1장만 등록 vs 3장 등록 (`--replace` 로 바꿔가며)

## 파일

| 파일 | 내용 |
|---|---|
| `face_test.py` | 등록 / 인식 / 평가 / 목록 / 삭제 전부 |
| `face_db_insightface.npz` | 등록된 임베딩 (자동 생성) |
| `results/` | 인식 결과 그림, CSV |
| `models/` | sface 모델 (sface 쓸 때만 자동 다운로드) |
| `enrolled_photos/` | 카메라 등록 때 `--save-photos` 를 준 경우만 원본 저장 |

## 개인정보 주의

얼굴 임베딩(`face_db_*.npz`)과 사진은 개인정보입니다. 팀원 동의를 받고 쓰고, 깃허브 등에 올리지 마세요.
(`.gitignore` 에 `face_db_*.npz`, `photos/`, `test_photos/`, `results/`, `enrolled_photos/` 를 넣어 두었습니다.)

## 문제 해결

- **`RealSense 를 열 수 없습니다`**: ROS2 realsense 노드나 realsense-viewer 를 끄세요. USB 3 포트인지 확인.
- **창이 안 뜸 / `The function is not implemented`**: `opencv-python-headless` 가 깔린 경우입니다.
  `pip uninstall -y opencv-python-headless opencv-python && pip install opencv-python`
- **한글 이름이 ? 로 나옴**: `sudo apt install fonts-nanum`
- **insightface 설치 실패**: `--backend sface` 로 같은 기능을 쓸 수 있습니다 (등록부터 다시).
- **모델 다운로드 실패**: 출력에 나온 주소를 브라우저로 받아서 안내된 폴더에 넣으세요.
  insightface는 `buffalo_l.zip` 을 `~/.insightface/models/buffalo_l/` 에 풀면 됩니다.
- **얼굴만 꽉 차게 자른 사진**(증명사진 크롭 등)은 자동으로 테두리를 붙여 다시 찾습니다.
