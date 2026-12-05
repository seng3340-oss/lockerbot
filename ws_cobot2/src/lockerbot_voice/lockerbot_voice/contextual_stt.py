"""Contextual Biasing STT (OpenAI Whisper-1 + Dynamic World Prompt) & Adaptive Energy VAD.

Implements Algorithm 1 (CB-Whisper / Contextual Biasing):
  - Captures one spoken turn after WakeupWord using adaptive noise-floor VAD.
  - Dynamically injects the current user's stored items and ontology vocabulary into OpenAI
    `whisper-1`'s prompt parameter so domain terms ('차키', '립밤', '사탕캔', '이어폰', '출입증')
    are strongly favored over common homophones ('찾기', '조').
  - Includes silence RMS gating + Korean subtitle hallucination filtering.
"""
from __future__ import annotations

from collections import deque
import io
import os
from pathlib import Path
import wave
from typing import Callable

import numpy as np

from .decision import ITEMS, ONTOLOGY

FRAME_SAMPLES = 1280
FRAME_BYTES = FRAME_SAMPLES * 2

HALLUCINATION_PHRASES = (
    "시청해 주셔서 감사합니다",
    "구독과 좋아요",
    "MBC 뉴스",
    "오늘 영상은 여기까지",
    "영상 시청해 주셔서",
)


def pcm_to_wav_bytes(pcm_bytes: bytes, sample_rate: int = 16000) -> bytes:
    buf = io.BytesIO()
    with wave.open(buf, "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(sample_rate)
        wf.writeframes(pcm_bytes)
    return buf.getvalue()


def build_bias_prompt(stored_names: list[str] | None = None, extra_aliases: list[str] | None = None) -> str:
    aliases: list[str] = ["출입증", "사원증", "신분증"]
    for data in ONTOLOGY["items"].values():
        for a in [data["name"], *data.get("aliases", [])[:4]]:
            if a not in aliases:
                aliases.append(a)
    for a in extra_aliases or []:
        if a not in aliases:
            aliases.append(a)
    parts = [
        "직원 개인 물품 보관 로봇 락커봇(LockerBot) 한국어 음성 명령입니다.",
        "핵심 명령: 출근, 복귀, 외출, 퇴근, 나 왔어, 꺼내줘, 돌려줘, 줘, 빼고, 말고, 주지 마, 만 줘, 나머지 다 줘, 어디 있어, 뭐 맡겼지.",
        f"물품 어휘: {', '.join(aliases)}.",
    ]
    if stored_names:
        parts.append(f"현재 사용자가 보관 중인 물품: {', '.join(stored_names)}.")
    return " ".join(parts)


class AdaptiveVAD:
    """Adaptive noise-floor energy VAD operating on 80ms 16kHz Int16 PCM frames."""

    def __init__(
        self,
        *,
        end_silence_sec: float = 1.0,
        max_record_sec: float = 10.0,
        min_speech_sec: float = 0.24,
        no_speech_timeout_sec: float = 8.0,
    ):
        self.end_silence_sec = end_silence_sec
        self.max_record_sec = max_record_sec
        self.min_speech_sec = min_speech_sec
        self.no_speech_timeout_sec = no_speech_timeout_sec
        self.pre_roll: deque[bytes] = deque(maxlen=6)
        self.buffer = bytearray()
        self.noise_floor = 0.008
        self.speech_started = False
        self.speech_frames = 0
        self.silence_frames = 0
        self.total_frames = 0

    def reset(self) -> None:
        self.pre_roll.clear()
        self.buffer.clear()
        self.speech_started = False
        self.speech_frames = 0
        self.silence_frames = 0
        self.total_frames = 0

    def observe_ambient(self, frame: bytes) -> None:
        samples = np.frombuffer(frame, dtype="<i2").astype(np.float32) / 32768.0
        rms = float(np.sqrt(np.mean(samples * samples)))
        self.noise_floor = 0.92 * self.noise_floor + 0.08 * min(rms, 0.05)

    def feed(self, frame: bytes) -> tuple[str, bytes] | None:
        samples = np.frombuffer(frame, dtype="<i2").astype(np.float32) / 32768.0
        rms = float(np.sqrt(np.mean(samples * samples)))
        self.total_frames += 1
        speech_thresh = max(0.015, self.noise_floor * 2.6)
        is_speech = rms >= speech_thresh

        if not self.speech_started:
            self.pre_roll.append(frame)
            if is_speech:
                self.speech_started = True
                self.speech_frames = 1
                self.silence_frames = 0
                self.buffer.clear()
                for f in self.pre_roll:
                    self.buffer.extend(f)
                self.pre_roll.clear()
                return "speech_start", b""
            self.noise_floor = 0.95 * self.noise_floor + 0.05 * min(rms, 0.04)
            if self.total_frames * 0.08 >= self.no_speech_timeout_sec:
                self.reset()
                return "timeout", b""
            return None

        self.buffer.extend(frame)
        if is_speech:
            self.speech_frames += 1
            self.silence_frames = 0
        else:
            self.silence_frames += 1

        recorded_sec = len(self.buffer) / 32000.0
        silence_sec = self.silence_frames * 0.08
        speech_sec = self.speech_frames * 0.08
        if (silence_sec >= self.end_silence_sec and speech_sec >= self.min_speech_sec) or recorded_sec >= self.max_record_sec:
            pcm = bytes(self.buffer)
            self.reset()
            return "utterance", pcm
        return None


class ContextualWhisperSTT:
    """OpenAI whisper-1 Contextual Biasing STT with silence & hallucination guards."""

    def __init__(self, env_file: Path | str | None = None, model: str | None = None, client=None):
        if client is None:
            from dotenv import load_dotenv
            from openai import OpenAI
            if env_file and Path(env_file).is_file():
                load_dotenv(env_file)
            api_key = os.environ.get("OPENAI_API_KEY", "").strip()
            if not api_key:
                raise ValueError("OPENAI_API_KEY가 없어요.")
            client = OpenAI(api_key=api_key, timeout=15.0, max_retries=1)
        self.client = client
        self.model = model or os.environ.get("LOCKERBOT_STT_MODEL", "").strip() or "whisper-1"

    def transcribe(
        self,
        pcm_bytes: bytes,
        bias_prompt: str | Callable[[], str] | None = None,
    ) -> str:
        if len(pcm_bytes) < FRAME_BYTES * 2:
            return ""
        samples = np.frombuffer(pcm_bytes, dtype="<i2").astype(np.float32) / 32768.0
        if float(np.sqrt(np.mean(samples * samples))) < 0.004:
            return ""
        prompt = bias_prompt() if callable(bias_prompt) else (bias_prompt or build_bias_prompt())
        wav = pcm_to_wav_bytes(pcm_bytes)
        bio = io.BytesIO(wav)
        bio.name = "utterance.wav"
        resp = self.client.audio.transcriptions.create(
            model=self.model,
            file=bio,
            language="ko",
            prompt=prompt,
            temperature=0,
        )
        text = (getattr(resp, "text", None) or "").strip()
        if any(phrase in text for phrase in HALLUCINATION_PHRASES):
            return ""
        return text
