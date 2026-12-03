"""Korean text-to-speech with fallbacks: edge-tts -> OpenAI TTS -> spd-say.

Same engines and voices as scripts/lab_voice_worker.py (PR #13), as a library instead of a
subprocess. Each engine returns False/raises when unavailable and the next one is tried.
"""
import asyncio
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

EDGE_VOICE = os.environ.get("LOCKERBOT_EDGE_VOICE", "ko-KR-SunHiNeural")
TTS_MODEL = os.environ.get("LOCKERBOT_TTS_MODEL", "gpt-4o-mini-tts")
TTS_VOICE = os.environ.get("LOCKERBOT_TTS_VOICE", "coral")
TTS_STYLE = ("자연스럽고 따뜻한 한국어 존댓말로, 친절한 안내 로봇처럼 또박또박 말해 주세요. "
             "너무 빠르지 않게, 문장 끝은 부드럽게 마무리하세요.")


def _play(path):
    subprocess.run(["ffplay", "-nodisp", "-autoexit", "-loglevel", "quiet", str(path)],
                   check=True, timeout=60)


def speak_edge(text, env_file=None):
    """Microsoft Edge neural Korean voice (no API key, needs internet)."""
    if shutil.which("ffplay") is None:
        return False
    import edge_tts

    async def save(path):
        await edge_tts.Communicate(text, EDGE_VOICE, rate="-5%").save(path)

    with tempfile.TemporaryDirectory() as folder:
        path = str(Path(folder) / "say.mp3")
        asyncio.run(asyncio.wait_for(save(path), timeout=12))
        _play(path)
    return True


def speak_openai(text, env_file=None):
    if shutil.which("ffplay") is None:
        return False
    from dotenv import load_dotenv
    from openai import OpenAI

    if env_file:
        load_dotenv(env_file)
    if not os.environ.get("OPENAI_API_KEY", "").strip():
        return False
    client = OpenAI(timeout=10.0, max_retries=0)
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / "say.wav"
        with client.audio.speech.with_streaming_response.create(
                model=TTS_MODEL, voice=TTS_VOICE, input=text, instructions=TTS_STYLE,
                response_format="wav") as response:
            response.stream_to_file(path)
        _play(path)
    return True


def speak_spd(text, env_file=None):
    if shutil.which("spd-say") is None:
        return False
    subprocess.run(["spd-say", "-w", "-l", "ko", text], check=False, timeout=30)
    return True


ENGINES = {"edge-tts": speak_edge, "openai": speak_openai, "spd-say": speak_spd}


def speak(text, engines=("edge-tts", "openai", "spd-say"), env_file=None, log=None):
    """Speak with the first engine that works. Returns the engine name or 'none'."""
    for name in engines:
        engine = ENGINES.get(name)
        if engine is None:
            continue
        try:
            if engine(text, env_file):
                return name
        except Exception as error:  # noqa: BLE001 - network/auth/package/player failures fall back
            if log:
                log(f"음성 합성 {name} 건너뜀: {type(error).__name__}: {error}")
    return "none"
