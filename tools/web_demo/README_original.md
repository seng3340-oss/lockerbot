# ROKEY 기존 v1 공유본

Linux x86-64와 Python 3.12를 기준으로 준비했습니다.

```bash
python3.12 -m venv .venv
.venv/bin/python -m pip install --upgrade pip
.venv/bin/python -m pip install torch --index-url https://download.pytorch.org/whl/cpu
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python server.py
```

처음 실행할 때는 Laya 모델을 받기 위해 인터넷이 필요합니다. 한국어 Zipformer STT와 Hello ROKEY 모델은 ZIP에 포함돼 있습니다. 브라우저에서 마이크 권한을 허용한 뒤 마이크를 시작하고 “헬로 로키”라고 말하세요. 텍스트 입력도 가능합니다. GPT 비교가 필요할 때만 `.env.example`을 `.env`로 복사해 본인 키를 입력하세요.

아래는 기존 사용법입니다.


유지환 한 명을 대상으로 텍스트 판단을 시험하는 화면입니다. 얼굴 인증 결과는 유지환으로 고정하고, 화면에서 근무 상태와 보관 목록을 직접 바꿉니다. 화면은 판단 계획만 보여주므로 물품 반환 결과나 출퇴근 상태가 자동으로 반영되지는 않습니다.

## 실행

이 폴더에서 `.venv/bin/python server.py`를 실행합니다. Laya 모델로 입력 문장을 판단합니다. GPT 비교를 켤 때만 OpenAI Responses API와 `.env`의 `OPENAI_API_KEY`가 필요합니다. 기본 모델은 `gpt-4o`이며 `OPENAI_MODEL`로 바꿀 수 있습니다. 새 환경에서는 `openai`, `python-dotenv` 패키지가 필요합니다.

- PC Chrome에서 먼저 확인하려면 `http://localhost:8765`를 엽니다.
- USB 연결 시에는 PC에서 `adb reverse tcp:8765 tcp:8765`를 실행하고 태블릿 Chrome에서 `http://localhost:8765`를 엽니다.
- Wi-Fi 연결 시에는 태블릿이 신뢰하는 인증서로 `.venv/bin/python server.py --host PC_LAN_IP --cert cert.pem --key server.key`를 실행하고 `https://PC_LAN_IP:8765`에 접속합니다.

## 시험 방법

1. 화면에서 **근무 상태**와 **보관 중인 물품**을 선택합니다.
2. 테스트 문장을 입력하고 **판단 실행**을 누릅니다. 예시는 “나 이어폰 주고 립밤은 주지 마”입니다.
3. GPT 비교가 필요할 때만 **GPT‑4o와 비교**를 켭니다. 기본값은 꺼짐이며, 이때 서버도 GPT를 호출하지 않습니다.
4. 반환 제안에 답하려면 같은 화면에서 “응”이나 “아니”를 입력합니다.

정책 단위 테스트는 `.venv/bin/python -m unittest -v`로 실행합니다.

## GPT와 Laya 비교

서버 시작 시 Laya 한국어 모델을 다운로드하고 예열합니다. 인터넷 연결과 Laya 0.5.6 설치가 필요합니다. 모델은 `models/hf`에 보관됩니다. 두 경로 모두 같은 발화를 평가하고, 결과는 화면에서 고른 직원 상태와 보관 정책에 맞춰 처리합니다. 각 판단이 끝나는 즉시 화면에 결과와 모델 호출 시간, 전체 판단 시간이 표시됩니다. 두 결과가 완료되면 모델 호출 시간의 배율을 표시합니다. Laya는 직전 물품 제안에 대한 답변도 현재 대화 맥락과 함께 모델에 보내 판단합니다. GPT 경로의 일부 짧은 답변은 코드로 처리하여 모델 호출이 생략될 수 있습니다. 답변은 화면에만 표시합니다. 한쪽에서 물품 반환을 제안하면 다음 확인 발화에 그 제안을 양쪽에 적용합니다.

Laya는 TypeSafe의 Jev와 다른 오픈소스 모델이며 속도나 정확성이 동일하다고 볼 수 없습니다. 출력 충돌과 불확실한 답은 확인 요청으로 처리하지만 임의의 발화에 대해 정확도를 보장하지 않습니다. 이 화면은 실제 얼굴 인식, 로봇 제어, 보관 DB와 연결되지 않은 테스트입니다.

Laya가 용건과 물품 조건을 판단합니다. 물품 반환, 외출, 퇴근은 용건 분류 후 반환 조건을 한 번 더 묻습니다. Python은 그 결과에 보관 목록과 출입증 규칙을 적용합니다. Laya가 새 요청으로 분류하면 확인 응답 분류에 이어 새 용건 분류가 추가로 실행됩니다. Laya의 한국어 동의·거절 분류는 실험적이며 오류가 날 수 있습니다.


