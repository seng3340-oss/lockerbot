"""Terminal conversation for the Lockerbot lab entry: speak, listen, understand.

* ``say``      prints the robot's line and speaks it (edge-tts -> OpenAI TTS -> spd-say, see lab_voice_worker).
* ``hear``     listens on the microphone (sherpa-onnx streaming Korean STT); falls back to typing.
* ``understand`` sends the sentence to the same GPT-4o interpreter that server_hybrid.py uses
               (scripts/voice/); if that is unavailable (no API key / no network) a small keyword fallback is used.

Everything voice-related runs in the project virtual environment (.venv) through
``lab_voice_worker.py`` so the robot environment needs no extra packages.
"""

from __future__ import annotations

import atexit
import json
import os
from pathlib import Path
import re
import select
import subprocess
import sys
import tempfile
import threading
import time

MEMBERS = {"jihwan": "유지환", "seungmuk": "강승묵", "hojin": "소호진", "soeun": "이소은"}
WORKER = Path(__file__).resolve().with_name("lab_voice_worker.py")
CONSENT_QUESTION = "로봇이 출입증과 맡길 물품을 가져가도 되는지"
TASK_INTENTS = {"CHECK_IN", "RESUME", "ARRIVAL", "GO_OUT", "CHECK_OUT", "RETURN", "NEED"}


def display_name(user_id):
    return MEMBERS.get(user_id, user_id)


def card_owner(card_label):
    """'jihwan_card' -> 'jihwan'."""
    return card_label[:-len("_card")] if card_label.endswith("_card") else card_label


def keyword_intent(text):
    """Small offline fallback for the LLM: 출근 / 복귀 / 퇴근 / 외출 / 예 / 아니요."""
    line = re.sub(r"[^가-힣]", "", text)
    if any(word in line for word in ("안했", "안해", "않", "할까", "했어야")):
        return "UNKNOWN"
    if "퇴근" in line:
        return "CHECK_OUT"
    if any(word in line for word in ("복귀", "돌아왔", "돌아와", "외출갔다왔", "외출하고왔")):
        return "RESUME"
    if "출근" in line:
        return "CHECK_IN"
    if "외출" in line or "나갔다" in line or "나갈게" in line:
        return "GO_OUT"
    if any(w in line for w in ("립밤", "입술", "이어폰", "사탕", "차키", "자동차키", "차열쇠", "자동차열쇠", "물품", "물건")) and any(
        v in line for v in ("줘", "주", "꺼내", "반환", "가져", "챙겨", "찾")
    ):
        return "RETURN"
    if re.fullmatch(r"(?:(?:네|예|응|어|그래|좋아)(?:요)?)(?:가져가(?:세요|도돼(?:요)?)?)?|가져가(?:세요|도돼(?:요)?)", line):
        return "YES"
    if re.fullmatch(r"(?:아니|아뇨|싫어|안돼|됐어|괜찮아)(?:요)?", line):
        return "NO"
    return "UNKNOWN"


def merge_item_request(first, second):
    """'립밤 줘' + '외출할게(차키도)' -> 두 문장의 물품 조건을 합친 last_task. 한쪽만 LLM 결과가 있으면 그것을 쓴다."""
    text = " ".join(part for part in (first.get("text", ""), second.get("text", "")) if part)
    a, b = first.get("parsed"), second.get("parsed")
    if not (a and b):
        return {"text": text, "parsed": a or b}
    union = lambda key: list(dict.fromkeys([*a.get(key, []), *b.get(key, [])]))
    scope = b.get("scope", "DEFAULT") if b.get("scope", "DEFAULT") != "DEFAULT" else a.get("scope", "DEFAULT")
    return {"text": text, "parsed": {**a, **b, "include": union("include"), "exclude": union("exclude"), "scope": scope}}


class Dialog:
    def __init__(self, voice_dir, *, speak=True, typed=False, input_fn=input, runner=None):
        self.voice_dir = Path(voice_dir)
        self.python = sys.executable  # same virtual environment as the demo (scripts/requirements-lab.txt)
        self.speak, self.typed, self.input_fn = speak, typed, input_fn
        self._prewarm_ok = runner is None  # a test double has no real microphone process to warm up
        self._runner = runner or self._subprocess
        self._mic_failed = False
        self.last_task = None
        self._listener = None
        atexit.register(self.close)

    # ------------------------------------------------------------------ plumbing
    def _subprocess(self, args, stdin=None, timeout=60):
        return subprocess.run([str(self.python), "-u", str(WORKER), *args], input=stdin, text=True,
                              stdout=subprocess.PIPE, stderr=None, timeout=timeout, check=False,
                              env=self._env()).stdout

    def _env(self):
        return os.environ.copy()

    def _prewarm(self):
        """Start the microphone process now (models take ~7 s to load) so it is ready when the robot stops talking."""
        if not self._prewarm_ok or self.typed or self._mic_failed or self.speak is None:
            return
        if self._listener is not None and self._listener.poll() is None:
            return
        try:
            self._listener = subprocess.Popen(
                [str(self.python), "-u", str(WORKER), "listen", "--armed"], stdin=subprocess.PIPE,
                stdout=subprocess.PIPE, stderr=None, text=True, env=self._env())
        except OSError:
            self._listener = None

    def _listen_prewarmed(self, timeout):
        """Result of the pre-started microphone process, or None when it is not usable (caller falls back)."""
        listener, self._listener = self._listener, None
        if listener is None or listener.poll() is not None:
            return None
        try:
            listener.stdin.write(f"go {timeout}\n")
            listener.stdin.flush()
            deadline = time.monotonic() + timeout + 25
            fd = listener.stdout.fileno()
            buffer = ""
            while time.monotonic() < deadline:
                if not select.select([fd], [], [], 0.5)[0]:
                    if listener.poll() is not None:
                        break
                    continue
                chunk = os.read(fd, 4096).decode("utf-8", "replace")
                if not chunk:
                    break
                buffer += chunk
                value = self._marker(buffer, "LOCKERBOT_VOICE")
                if value is not None:
                    return value
        except (OSError, ValueError):
            pass
        finally:
            self._stop(listener)
        return None

    @staticmethod
    def _stop(process):
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()

    def close(self):
        listener, self._listener = self._listener, None
        if listener is not None:
            self._stop(listener)

    @staticmethod
    def _marker(output, name):
        for line in reversed((output or "").splitlines()):
            if line.startswith(name + "="):
                return line.partition("=")[2]
        return None

    # ------------------------------------------------------------------ talking
    def say(self, text, *, prewarm=True):
        print(f"\n🤖 로키: {text}", flush=True)
        if not self.speak:
            return
        if prewarm:
            self._prewarm()  # models load while the robot is talking
        try:
            self._runner(["speak", text], timeout=60)
        except (OSError, subprocess.SubprocessError):
            pass  # the text is already on the screen

    def render_speech(self, text):
        """Get the same neural speech used by the terminal as a browser-playable MP3."""
        try:
            with tempfile.TemporaryDirectory() as folder:
                output = Path(folder) / "speech.mp3"
                result = self._runner(["render", str(output)], stdin=text, timeout=38)
                if self._marker(result, "LOCKERBOT_RENDERED") in ("edge-tts", "openai"):
                    return output.read_bytes()
        except (OSError, subprocess.SubprocessError):
            pass  # the text is already on the screen
        return b""

    def say_during(self, text, action, *, prewarm=False):
        """Speak `text` while `action()` runs (e.g. the head moves); returns action's result once BOTH are finished,
        so whatever follows (face recognition, listening) starts after the sentence and the move are done."""
        speaker = threading.Thread(target=self.say, args=(text,), kwargs={"prewarm": prewarm}, daemon=True)
        speaker.start()
        try:
            return action()
        finally:
            speaker.join()

    def hear(self, timeout=20.):
        """One spoken sentence (or a typed one). Returns '' when nothing was understood."""
        if not self.typed and not self._mic_failed:
            try:
                value = self._listen_prewarmed(timeout)
                if value is None:
                    value = self._marker(self._runner(["listen", str(timeout)], timeout=timeout + 15), "LOCKERBOT_VOICE")
                if value is not None:
                    kind, text = json.loads(value)
                    text = text.strip() if kind == "result" else ""
                    if text:
                        print(f"🙂 나: {text}", flush=True)
                    return text
                print("[마이크 응답 없음] 키보드로 입력해 주세요.", flush=True)
            except (OSError, subprocess.SubprocessError, ValueError):
                print("[마이크를 쓸 수 없어 키보드로 입력합니다.]", flush=True)
            self._mic_failed = True
        text = self.input_fn("🙂 나(입력): ").strip()
        return text

    def understand(self, text, employee, *, attendance="OFF_DUTY", pending_offer=None, world_context=None):
        """Intent dict from the Neuro-Symbolic GPT-4o interpreter, or None when unreachable."""
        payload = {"transcript": text, "employee": employee, "attendance": attendance, "pending_offer": pending_offer}
        if world_context is not None:
            payload["world_context"] = world_context
        try:
            value = self._marker(self._runner(["intent"], stdin=json.dumps(payload, ensure_ascii=False), timeout=40),
                                 "LOCKERBOT_INTENT")
            return json.loads(value) if value else None
        except (OSError, subprocess.SubprocessError, ValueError):
            return None

    # ------------------------------------------------------------------ conversations
    def ask_task(self, employee, *, attendance="OFF_DUTY", attempts=3, resolve_arrival=None,
                 world_context=None, answer_query=None):
        """'무슨 일이신가요?' -> one of CHECK_IN / RESUME / GO_OUT / CHECK_OUT / RETURN / NEED, or None.

        resolve_arrival(): optional world lookup for "나 왔어" -> 'CHECK_IN' / 'RESUME' / None (ask)."""
        for _ in range(attempts):
            text = self.hear()
            if not text:
                self.say("잘 듣지 못했어요. 한 번 더 말씀해 주시겠어요?")
                continue
            parsed = self.understand(text, employee, attendance=attendance, world_context=world_context)
            intent = parsed["intent"] if parsed else keyword_intent(text)
            if intent == "QUERY":
                reply = (answer_query(parsed.get("query_type", "STORED_LIST"), parsed.get("query_items") or parsed.get("include") or ())
                         if answer_query else (parsed.get("reply_tts") or "보관 상태를 확인해 드릴게요."))
                self.say(reply)
                continue
            if intent == "ARRIVAL":
                resolved = resolve_arrival() if resolve_arrival else None
                if resolved in ("CHECK_IN", "RESUME"):
                    self.say("출근을 도와드릴게요." if resolved == "CHECK_IN" else "외출에서 돌아오셨군요. 복귀를 도와드릴게요.")
                    self.last_task = {"text": text, "parsed": parsed}
                    return resolved
                self.say("출근하시는 건가요, 아니면 외출하고 돌아오신 건가요?")
                continue
            if intent in TASK_INTENTS:
                # KnowNo Uncertainty Gate: confirm before proceeding when STT typo was repaired or confidence is low
                if parsed and parsed.get("needs_confirmation") and parsed.get("confirmation_question"):
                    confirmed = self.ask_yes_no(parsed["confirmation_question"], employee)
                    if confirmed is not True:
                        self.say("알겠어요. 원하시는 용건이나 물품을 다시 말씀해 주세요.")
                        continue
                self.last_task = {"text": (parsed or {}).get("repaired_utterance") or text, "parsed": parsed}  # 외출·퇴근에서 함께 말한 물품 조건
                return intent
            self.say("죄송해요, 잘 이해하지 못했어요. 출근, 외출, 복귀, 퇴근 중에 어떤 일이신지 말씀해 주세요.")
        return None

    def ask_item(self, employee, *, attendance="OFF_DUTY", attempts=2):
        """물품을 특정하지 않고 꺼내 달라고 했을 때('물건 꺼내 줘'): 어떤 물품인지 되묻는다 -> 'RETRIEVE_ITEMS' / 'GO_OUT' / 'CHECK_OUT' / None."""
        first = self.last_task or {"text": "", "parsed": None}
        self.say("어떤 물품을 꺼내 드릴까요?")
        item_words = ("립밤", "입술", "이어폰", "사탕", "차키", "차 키", "자동차 키", "자동차키", "차 열쇠", "자동차 열쇠", "출입증", "전부", "다")
        for _ in range(attempts):
            text = self.hear()
            if not text:
                self.say("잘 듣지 못했어요. 어떤 물품을 꺼내 드릴지 한 번 더 말씀해 주시겠어요?")
                continue
            parsed = self.understand(text, employee, attendance=attendance)
            intent = parsed["intent"] if parsed else keyword_intent(text)
            if intent in ("CANCEL", "NO"):
                self.say("알겠어요. 물품은 그대로 보관할게요.")
                return None
            if intent in ("GO_OUT", "CHECK_OUT"):
                self.last_task = merge_item_request(first, {"text": text, "parsed": parsed})
                return intent
            has_spec = bool(parsed and (parsed.get("include") or parsed.get("exclude") or parsed.get("scope") == "ALL"))
            if has_spec or any(w in text for w in item_words):
                self.last_task = merge_item_request(first, {"text": text, "parsed": parsed})
                return "RETRIEVE_ITEMS"
            self.say("꺼내 드릴 물품 이름을 말씀해 주시겠어요?")
        return None

    def ask_departure(self, employee, *, attendance="OFF_DUTY", attempts=2):
        """물품만 달라고 했을 때('립밤 줘'): 외출인지 퇴근인지 되묻는다 -> 'GO_OUT' / 'CHECK_OUT' / None.

        물품은 외출·퇴근 때 꺼내 준다. 처음 말한 물품 조건(last_task)은 그대로 두고, 대답에서 물품을 더 말하면 합친다."""
        first = self.last_task or {"text": "", "parsed": None}
        self.say("물품을 꺼내 드릴게요. 외출하시는 건가요, 퇴근하시는 건가요?")
        for _ in range(attempts):
            text = self.hear()
            if not text:
                self.say("잘 듣지 못했어요. 외출인지 퇴근인지 한 번 더 말씀해 주시겠어요?")
                continue
            parsed = self.understand(text, employee, attendance=attendance)
            intent = parsed["intent"] if parsed else keyword_intent(text)
            if intent in ("GO_OUT", "CHECK_OUT"):
                self.last_task = merge_item_request(first, {"text": text, "parsed": parsed})
                return intent
            self.say("외출인지 퇴근인지 말씀해 주시겠어요?")
        return None

    def ask_yes_no(self, question, employee, *, attempts=2):
        """Spoken yes/no. Returns True/False, or None when it stays unclear (treated as 'no' by callers)."""
        self.say(question)
        for _ in range(attempts):
            text = self.hear()
            if text:
                parsed = self.understand(text, employee, pending_offer=CONSENT_QUESTION)
                intent = parsed["intent"] if parsed else keyword_intent(text)
                if intent == "YES":
                    return True
                if intent == "NO":
                    return False
            self.say("수락 또는 거절 의사를 말씀해 주세요.")
        return None
