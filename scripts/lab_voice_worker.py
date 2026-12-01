"""Voice helper that runs inside the WakeupWord_STT_LLM virtual environment.

lab_entry.py starts it as a subprocess (``<voice venv python> lab_voice_worker.py <command>``) so the
robot environment does not need sherpa-onnx / openai. Results are printed as single marker lines:

  listen  : microphone -> streaming Korean STT          -> LOCKERBOT_VOICE=["result"|"timeout", "text"]
  intent  : JSON on stdin {transcript, employee, attendance, pending_offer?}
            -> the same GPT-4o interpreter used by server_hybrid.py -> LOCKERBOT_INTENT={...}
  speak   : text argument -> neural Korean text-to-speech played with ffplay: OpenAI TTS when the key's
            project allows it, otherwise edge-tts (ko-KR-SunHiNeural), otherwise speech-dispatcher
            (spd-say, robotic). LOCKERBOT_TTS=openai,edge-tts limits the engines.
            -> LOCKERBOT_SPOKE=openai|edge-tts|spd-say|none
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

VOICE_DIR = Path(os.environ.get("LOCKERBOT_VOICE_DIR", Path.home() / "협동2_단위_테스트/WakeupWord_STT_LLM"))
sys.path.insert(0, str(VOICE_DIR))

TTS_MODEL = os.environ.get("LOCKERBOT_TTS_MODEL", "gpt-4o-mini-tts")
TTS_VOICE = os.environ.get("LOCKERBOT_TTS_VOICE", "coral")
EDGE_VOICE = os.environ.get("LOCKERBOT_EDGE_VOICE", "ko-KR-SunHiNeural")
TTS_STYLE = ("자연스럽고 따뜻한 한국어 존댓말로, 친절한 안내 로봇처럼 또박또박 말해 주세요. "
             "너무 빠르지 않게, 문장 끝은 부드럽게 마무리하세요.")
PENDING_CONSENT_TEXT = "로봇이 출입증과 맡길 물품을 가져가도 되는지"


def listen(timeout: float) -> None:
    import sounddevice
    from voice_input import FRAME_BYTES, VoiceSession

    voice = VoiceSession()
    voice.ready(follow_up=True)
    device = os.environ.get("VOICE_MIC_DEVICE")
    if device is not None and device.isdecimal():
        device = int(device)
    print("[마이크] 말씀해 주세요.", file=sys.stderr, flush=True)
    import time

    deadline = time.monotonic() + timeout
    with sounddevice.RawInputStream(samplerate=16000, channels=1, dtype="int16", device=device,
                                    blocksize=FRAME_BYTES // 2) as stream:
        while time.monotonic() < deadline:
            raw, overflow = stream.read(FRAME_BYTES // 2)
            if overflow:
                voice.ready(follow_up=True)
                continue
            event = voice.feed(bytes(raw))
            if event and event[0] in ("result", "timeout"):
                print("LOCKERBOT_VOICE=" + json.dumps(list(event), ensure_ascii=False), flush=True)
                return
    print("LOCKERBOT_VOICE=" + json.dumps(["timeout", ""], ensure_ascii=False), flush=True)


def interpret(payload: dict) -> dict:
    from decision import ITEMS, ONTOLOGY
    from openai_intent import openai_interpreter

    interpreter = openai_interpreter(VOICE_DIR / ".env")
    pending = payload.get("pending_offer")
    context = {
        "transcript": payload["transcript"],
        "world": {"employee": payload.get("employee", ""), "attendance": payload.get("attendance", "OFF_DUTY"),
                  "stored": list(payload.get("stored", []))},
        "catalog": ITEMS,
        "ontology": ONTOLOGY,
        "pending_offer": pending,
    }
    parsed = interpreter(context)
    if parsed.get("intent") in {"YES", "NO"} and not pending:
        parsed = {**parsed, "intent": "UNKNOWN"}  # a bare yes/no needs a question to answer
    return parsed


def speak_openai(text: str) -> bool:
    if shutil.which("ffplay") is None:
        return False
    from dotenv import load_dotenv
    from openai import OpenAI

    load_dotenv(VOICE_DIR / ".env")
    if not os.environ.get("OPENAI_API_KEY", "").strip():
        return False
    client = OpenAI(timeout=10.0, max_retries=0)
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / "say.wav"
        with client.audio.speech.with_streaming_response.create(
                model=TTS_MODEL, voice=TTS_VOICE, input=text, instructions=TTS_STYLE,
                response_format="wav") as response:
            response.stream_to_file(path)
        subprocess.run(["ffplay", "-nodisp", "-autoexit", "-loglevel", "quiet", str(path)],
                       check=True, timeout=60)
    return True


def speak_edge(text: str) -> bool:
    """Microsoft Edge neural Korean voice via the edge-tts package (no API key; needs internet)."""
    if shutil.which("ffplay") is None:
        return False
    import asyncio

    import edge_tts

    async def save(path):
        await edge_tts.Communicate(text, EDGE_VOICE, rate="-5%").save(path)

    with tempfile.TemporaryDirectory() as folder:
        path = str(Path(folder) / "say.mp3")
        asyncio.run(asyncio.wait_for(save(path), timeout=12))
        subprocess.run(["ffplay", "-nodisp", "-autoexit", "-loglevel", "quiet", path], check=True, timeout=60)
    return True


def speak(text: str) -> str:
    engines = (("edge-tts", speak_edge), ("openai", speak_openai))
    order = os.environ.get("LOCKERBOT_TTS", "").split(",") if os.environ.get("LOCKERBOT_TTS") else None
    for name, engine in engines:
        if order is not None and name not in order:
            continue
        try:
            if engine(text):
                return name
        except Exception as error:  # noqa: BLE001 - any network/auth/package/player failure falls back
            print(f"[음성 합성 {name} 건너뜀] {type(error).__name__}", file=sys.stderr, flush=True)
    if shutil.which("spd-say"):
        subprocess.run(["spd-say", "-w", "-l", "ko", text], check=False, timeout=30)
        return "spd-say"
    return "none"


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if not argv:
        print(__doc__)
        return 2
    command = argv[0]
    if command == "listen":
        listen(float(argv[1]) if len(argv) > 1 else 20.)
    elif command == "intent":
        print("LOCKERBOT_INTENT=" + json.dumps(interpret(json.loads(sys.stdin.read())), ensure_ascii=False), flush=True)
    elif command == "speak":
        print("LOCKERBOT_SPOKE=" + speak(" ".join(argv[1:])), flush=True)
    else:
        print(f"알 수 없는 명령: {command}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
