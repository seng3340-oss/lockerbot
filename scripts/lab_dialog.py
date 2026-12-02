"""Terminal conversation for the Lockerbot lab entry: speak, listen, understand.

* ``say``      prints the robot's line and speaks it (OpenAI TTS -> edge-tts -> spd-say, see lab_voice_worker).
* ``hear``     listens on the microphone (sherpa-onnx streaming Korean STT); falls back to typing.
* ``understand`` sends the sentence to the same GPT-4o interpreter that server_hybrid.py uses
               (scripts/voice/); if that is unavailable (no API key / no network) a small keyword fallback is used.

Everything voice-related runs in the project virtual environment (.venv) through
``lab_voice_worker.py`` so the robot environment needs no extra packages.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import re
import subprocess
import sys

MEMBERS = {"jihwan": "유지환", "seungmuk": "강승묵", "hojin": "호진", "soeun": "소은"}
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
    if re.fullmatch(r"(?:(?:네|예|응|어|그래|좋아)(?:요)?)(?:가져가(?:세요|도돼(?:요)?)?)?|가져가(?:세요|도돼(?:요)?)", line):
        return "YES"
    if re.fullmatch(r"(?:아니|아뇨|싫어|안돼|됐어|괜찮아)(?:요)?", line):
        return "NO"
    return "UNKNOWN"


class Dialog:
    def __init__(self, voice_dir, *, speak=True, typed=False, input_fn=input, runner=None):
        self.voice_dir = Path(voice_dir)
        self.python = sys.executable  # same virtual environment as the demo (scripts/requirements-lab.txt)
        if (self.voice_dir / ".venv/bin/python").is_file():
            self.python = self.voice_dir / ".venv/bin/python"
        self.speak, self.typed, self.input_fn = speak, typed, input_fn
        self._runner = runner or self._subprocess
        self._mic_failed = False

    # ------------------------------------------------------------------ plumbing
    def _subprocess(self, args, stdin=None, timeout=60):
        return subprocess.run([str(self.python), "-u", str(WORKER), *args], input=stdin, text=True,
                              stdout=subprocess.PIPE, stderr=None, timeout=timeout, check=False,
                              env={**os.environ, "LOCKERBOT_VOICE_DIR": str(self.voice_dir)}).stdout

    @staticmethod
    def _marker(output, name):
        for line in reversed((output or "").splitlines()):
            if line.startswith(name + "="):
                return line.partition("=")[2]
        return None

    # ------------------------------------------------------------------ talking
    def say(self, text):
        print(f"\n🤖 로키: {text}", flush=True)
        if not self.speak:
            return
        try:
            self._runner(["speak", text], timeout=60)
        except (OSError, subprocess.SubprocessError):
            pass  # the text is already on the screen

    def hear(self, timeout=20.):
        """One spoken sentence (or a typed one). Returns '' when nothing was understood."""
        if not self.typed and not self._mic_failed:
            try:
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

    def understand(self, text, employee, *, attendance="OFF_DUTY", pending_offer=None):
        """Intent dict from the GPT-4o interpreter, or None when it cannot be reached."""
        payload = {"transcript": text, "employee": employee, "attendance": attendance, "pending_offer": pending_offer}
        try:
            value = self._marker(self._runner(["intent"], stdin=json.dumps(payload, ensure_ascii=False), timeout=40),
                                 "LOCKERBOT_INTENT")
            return json.loads(value) if value else None
        except (OSError, subprocess.SubprocessError, ValueError):
            return None

    # ------------------------------------------------------------------ conversations
    def ask_task(self, employee, *, attendance="OFF_DUTY", attempts=3):
        """'무슨 일이신가요?' -> one of CHECK_IN / RESUME / GO_OUT / CHECK_OUT / RETURN / NEED, or None."""
        for _ in range(attempts):
            text = self.hear()
            if not text:
                self.say("잘 듣지 못했어요. 한 번 더 말씀해 주시겠어요?")
                continue
            parsed = self.understand(text, employee, attendance=attendance)
            intent = parsed["intent"] if parsed else keyword_intent(text)
            if intent == "ARRIVAL":
                self.say("출근하시는 건가요, 아니면 외출하고 돌아오신 건가요?")
                continue
            if intent in TASK_INTENTS:
                return intent
            self.say("죄송해요, 잘 이해하지 못했어요. 출근, 외출, 복귀, 퇴근 중에 어떤 일이신지 말씀해 주세요.")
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
            self.say("'네' 또는 '아니요'로 대답해 주시겠어요?")
        return None

    def ask_return_items(self, records, employee):
        """본인 소지품의 반환 여부를 선택하고 최종 선택을 확인한다."""
        names = {"candy_can": "사탕 통", "car_key": "차 키", "ear_phone_case": "이어폰 케이스", "lip_balm": "립밤"}
        selected = []
        candidates = [row for row in records if row["kind"] == "BELONGING" and row["status"] in ("STORED", "UNKNOWN")]
        if not candidates:
            self.say("보관 목록에 반환할 소지품이 없습니다.")
            return []
        for row in candidates:
            label = names.get(row["name"], names.get(row["item_id"], row["name"]))
            state = "현재 위치를 다시 확인해야 하는" if row["status"] == "UNKNOWN" else "보관 중인"
            answer = self.ask_yes_no(f"{state} {label}을 이번에 반환할까요? 아니요라고 하시면 계속 보관합니다.", employee)
            if answer is None:
                return None
            if answer:
                selected.append(row["item_id"])
        chosen = [names.get(row["name"], row["name"]) for row in candidates if row["item_id"] in selected]
        summary = ", ".join(chosen) if chosen else "없음"
        if self.ask_yes_no(f"이번 반환 소지품은 {summary}입니다. 이 선택으로 진행할까요?", employee) is not True:
            return None
        return selected
