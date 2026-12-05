"""Voice helper (microphone STT, GPT intent, text-to-speech) using the modules in scripts/voice/.

lab_entry.py starts it as a subprocess (``python lab_voice_worker.py <command>``) so an audio or network
failure never takes the robot process down. Results are printed as single marker lines:

  listen  : microphone -> streaming Korean STT          -> LOCKERBOT_VOICE=["result"|"timeout", "text"]
  intent  : JSON on stdin {transcript, employee, attendance, pending_offer?}
            -> the same GPT-4o interpreter used by server_hybrid.py -> LOCKERBOT_INTENT={...}
  speak   : text argument -> neural Korean text-to-speech played with ffplay: edge-tts (ko-KR-SunHiNeural),
            then OpenAI TTS when the key's project allows it, then speech-dispatcher
            (spd-say, robotic). LOCKERBOT_TTS=openai,edge-tts limits the engines.
            -> LOCKERBOT_SPOKE=openai|edge-tts|spd-say|none
  render  : text on stdin -> same neural speech and speed written as MP3 to the given output path
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

VOICE_DIR = Path(__file__).resolve().parent / "voice"
ENV_FILE = Path(__file__).resolve().parents[1] / ".env"  # OPENAI_API_KEY (optional; never committed)
sys.path.insert(0, str(VOICE_DIR))

TTS_MODEL = os.environ.get("LOCKERBOT_TTS_MODEL", "gpt-4o-mini-tts")
TTS_VOICE = os.environ.get("LOCKERBOT_TTS_VOICE", "coral")
EDGE_VOICE = os.environ.get("LOCKERBOT_EDGE_VOICE", "ko-KR-SunHiNeural")
TTS_SPEED = float(os.environ.get("LOCKERBOT_TTS_SPEED", "1.5"))  # playback speed (OpenAI path), 1.5 = 1.5x
EDGE_RATE = os.environ.get("LOCKERBOT_EDGE_RATE", "+43%")  # edge-tts prosody rate: 0.95 (old) x 1.5 = about +43%
END_SILENCE = float(os.environ.get("LOCKERBOT_STT_END_SILENCE", "1.0"))  # seconds of quiet that end a sentence
TTS_CACHE = Path(os.environ.get("LOCKERBOT_TTS_CACHE", Path.home() / ".cache/lockerbot/tts"))
TTS_STYLE = ("자연스럽고 따뜻한 한국어 존댓말로, 친절한 안내 로봇처럼 또박또박 말해 주세요. "
             "너무 빠르지 않게, 문장 끝은 부드럽게 마무리하세요.")


def _short_endpoint():
    """The team's VoiceSession waits 1.5 s of silence after a sentence; build its recognizer with a shorter wait."""
    import sherpa_onnx

    original = sherpa_onnx.OnlineRecognizer.from_transducer.__func__

    def from_transducer(cls, *args, **kwargs):
        kwargs["rule2_min_trailing_silence"] = END_SILENCE
        return original(cls, *args, **kwargs)

    sherpa_onnx.OnlineRecognizer.from_transducer = classmethod(from_transducer)


def listen(timeout: float, armed: bool = False) -> None:
    """Listen for one sentence. `armed` loads everything first, prints LOCKERBOT_READY and waits for a
    ``go <seconds>`` line on stdin, so the slow model loading can overlap with the robot speaking."""
    import sounddevice

    _short_endpoint()
    from voice_input import FRAME_BYTES, VoiceSession

    voice = VoiceSession()
    voice.ready(follow_up=True)
    if armed:
        print("LOCKERBOT_READY", flush=True)
        line = sys.stdin.readline()
        if not line.startswith("go"):
            return
        parts = line.split()
        timeout = float(parts[1]) if len(parts) > 1 else timeout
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


VOICE_PACKAGE = Path(__file__).resolve().parents[1] / "ws_cobot2" / "src" / "lockerbot_voice"


def interpret(payload: dict) -> dict:
    """Intent of one sentence. Default: Neuro-Symbolic pipeline (`rules+neuro`: rules -> phonetic/SPARQL
    Explorer -> GPT-4o CoT Formalizer -> Symbolic Verifier -> KnowNo Gate, zero Laya).
    LOCKERBOT_NLU=rules+gpt|v1 keeps older modes."""
    name = os.environ.get("LOCKERBOT_NLU", "rules+neuro")
    if name != "v1":
        try:
            return interpret_cascade(payload, name)
        except ImportError as error:
            print(f"[해석] lockerbot_voice를 불러오지 못해 원래 GPT 해석을 씁니다: {error}", file=sys.stderr, flush=True)
    return interpret_v1(payload)


def interpret_cascade(payload: dict, name: str) -> dict:
    if str(VOICE_PACKAGE) not in sys.path:
        sys.path.insert(0, str(VOICE_PACKAGE))
    from lockerbot_voice.nlu import build_pipeline

    router = None
    if "laya" in name:
        from lockerbot_voice.nlu_eval import load_router
        router = load_router()
    pending = payload.get("pending_offer")
    world_ctx = payload.get("world_context")
    if world_ctx is None and (payload.get("stored") or payload.get("attendance")):
        from lockerbot_voice.decision import ITEMS
        world_ctx = {
            "user": payload.get("employee", ""),
            "attendance": payload.get("attendance", "OFF_DUTY"),
            "stored_items": [
                {"kind": k, "name": ITEMS.get(k, k), "location": "", "loc_label": ""}
                for k in (payload.get("stored") or [])
            ],
        }
    explore_fn = (lambda _text: world_ctx) if world_ctx is not None else None
    trace = build_pipeline(name, router, ENV_FILE, os.environ.get("OPENAI_MODEL") or None)(
        payload["transcript"], pending, payload.get("stored") or None, explore_fn
    )
    parsed = dict(trace.parsed)
    if parsed.get("intent") in {"YES", "NO"} and not pending:
        parsed["intent"] = "UNKNOWN"  # a bare yes/no needs a question to answer
    errors = [s["error"] for s in trace.stages if "error" in s]
    tokens = trace.tokens
    print(f"[해석] {name}: {trace.stage} 단계, GPT 토큰 {tokens['input']}+{tokens['output']}, {trace.seconds}s"
          + (f", 오류 {errors}" if errors else ""), file=sys.stderr, flush=True)
    parsed["_nlu"] = {"pipeline": name, "stage": trace.stage, "tokens": tokens, "seconds": trace.seconds}
    return parsed


def interpret_v1(payload: dict) -> dict:
    from decision import ITEMS, ONTOLOGY
    from openai_intent import openai_interpreter

    interpreter = openai_interpreter(ENV_FILE)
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


def synthesize_openai(text: str, path: Path) -> bool:
    from dotenv import load_dotenv
    from openai import OpenAI

    load_dotenv(ENV_FILE)
    if not os.environ.get("OPENAI_API_KEY", "").strip():
        return False
    client = OpenAI(timeout=10.0, max_retries=0)
    with client.audio.speech.with_streaming_response.create(
            model=TTS_MODEL, voice=TTS_VOICE, input=text, instructions=TTS_STYLE,
            response_format="wav") as response:
        response.stream_to_file(path)
    return True


def speak_openai(text: str) -> bool:
    if shutil.which("ffplay") is None:
        return False
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / "say.wav"
        if not synthesize_openai(text, path):
            return False
        subprocess.run(["ffplay", "-nodisp", "-autoexit", "-loglevel", "quiet", "-af", f"atempo={TTS_SPEED}",
                        str(path)], check=True, timeout=60)
    return True


def edge_audio(text: str) -> Path:
    """Cached Korean Edge audio with the same voice and prosody for both players."""
    import asyncio

    import edge_tts

    import hashlib

    async def save(path):
        await edge_tts.Communicate(text, EDGE_VOICE, rate=EDGE_RATE).save(path)

    # The robot repeats the same sentences every run: keep the synthesized audio so they play with no network wait.
    key = hashlib.sha1(f"{EDGE_VOICE}|{EDGE_RATE}|{text}".encode("utf-8")).hexdigest()
    cached = TTS_CACHE / f"{key}.mp3"
    if not cached.is_file():
        TTS_CACHE.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=TTS_CACHE) as folder:
            partial = Path(folder) / "say.mp3"
            asyncio.run(asyncio.wait_for(save(str(partial)), timeout=12))
            partial.replace(cached)
    return cached


def speak_edge(text: str) -> bool:
    if shutil.which("ffplay") is None:
        return False
    subprocess.run(["ffplay", "-nodisp", "-autoexit", "-loglevel", "quiet", str(edge_audio(text))],
                   check=True, timeout=60)
    return True


def try_neural_speech(text, edge, openai) -> str:
    engines = (("edge-tts", edge), ("openai", openai))
    order = os.environ.get("LOCKERBOT_TTS", "").split(",") if os.environ.get("LOCKERBOT_TTS") else None
    for name, engine in engines:
        if order is not None and name not in order:
            continue
        try:
            if engine(text):
                return name
        except Exception as error:  # noqa: BLE001 - any network/auth/package/player failure falls back
            print(f"[음성 합성 {name} 건너뜀] {type(error).__name__}", file=sys.stderr, flush=True)
    return "none"


def render(text: str, output: Path) -> str:
    def edge(phrase):
        shutil.copyfile(edge_audio(phrase), output)
        return True

    def openai(phrase):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "say.wav"
            if not synthesize_openai(phrase, path):
                return False
            subprocess.run(["ffmpeg", "-nostdin", "-loglevel", "error", "-y", "-i", str(path),
                            "-af", f"atempo={TTS_SPEED}", str(output)], check=True, timeout=8)
        return True

    return try_neural_speech(text, edge, openai)


def speak(text: str) -> str:
    engine = try_neural_speech(text, speak_edge, speak_openai)
    if engine != "none":
        return engine
    if shutil.which("spd-say"):
        subprocess.run(["spd-say", "-w", "-r", "50", "-l", "ko", text], check=False, timeout=30)
        return "spd-say"
    return "none"


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if not argv:
        print(__doc__)
        return 2
    command = argv[0]
    if command == "listen":
        armed = "--armed" in argv
        values = [a for a in argv[1:] if a != "--armed"]
        listen(float(values[0]) if values else 20., armed)
    elif command == "intent":
        print("LOCKERBOT_INTENT=" + json.dumps(interpret(json.loads(sys.stdin.read())), ensure_ascii=False), flush=True)
    elif command == "speak":
        print("LOCKERBOT_SPOKE=" + speak(" ".join(argv[1:])), flush=True)
    elif command == "render" and len(argv) == 2:
        print("LOCKERBOT_RENDERED=" + render(sys.stdin.read(), Path(argv[1])), flush=True)
    else:
        print(f"알 수 없는 명령: {command}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
