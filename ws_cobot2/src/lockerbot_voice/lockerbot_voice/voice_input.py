"""Wake-word detection (openWakeWord) + Contextual Biasing STT (OpenAI Whisper-1) with sherpa-onnx fallback."""
from __future__ import annotations

import os
from pathlib import Path

import numpy as np
from openwakeword.model import Model

from .contextual_stt import AdaptiveVAD, ContextualWhisperSTT, FRAME_BYTES
from .resources import model_dir

ASR_NAME = "sherpa-onnx-streaming-zipformer-korean-2024-06-16"
WAKE_NAME = "hello_rokey_8332_32"


class VoiceSession:
    def __init__(
        self,
        models=None,
        wake_threshold=0.3,
        num_threads=2,
        stt_backend=None,
        env_file=None,
        bias_prompt=None,
        end_silence_sec=1.0,
        stt_model=None,
    ):
        root = Path(models) if models else model_dir()
        wake_dir = root / "wakeword"
        wake_model = wake_dir / f"{WAKE_NAME}.onnx"
        if not wake_model.is_file():
            raise ValueError(f"헬로 로키 모델 파일을 찾을 수 없어요: {wake_model}")
        self.wake_key = wake_model.stem
        self.wake_threshold = wake_threshold
        self.wake = Model(
            wakeword_models=[str(wake_model)],
            inference_framework="onnx",
            melspec_model_path=str(wake_dir / "melspectrogram.onnx"),
            embedding_model_path=str(wake_dir / "embedding_model.onnx"),
        )

        requested = (stt_backend or os.environ.get("LOCKERBOT_STT_BACKEND", "whisper")).strip().lower()
        self.bias_prompt = bias_prompt
        self.whisper = None
        self.vad = None
        self.recognizer = None
        self.active_backend = "whisper"

        if requested != "sherpa":
            try:
                self.whisper = ContextualWhisperSTT(env_file=env_file, model=stt_model)
                self.vad = AdaptiveVAD(end_silence_sec=end_silence_sec)
            except Exception:  # noqa: BLE001 - fall back to local sherpa-onnx when no API key
                self.whisper = None

        if self.whisper is None:
            import sherpa_onnx
            asr_model = root / ASR_NAME
            if not (asr_model / "tokens.txt").is_file():
                raise ValueError(f"한국어 STT 모델 폴더를 찾을 수 없어요: {asr_model}")
            self.recognizer = sherpa_onnx.OnlineRecognizer.from_transducer(
                tokens=str(asr_model / "tokens.txt"),
                encoder=str(asr_model / "encoder-epoch-99-avg-1.int8.onnx"),
                decoder=str(asr_model / "decoder-epoch-99-avg-1.onnx"),
                joiner=str(asr_model / "joiner-epoch-99-avg-1.int8.onnx"),
                sample_rate=16000, feature_dim=80, num_threads=num_threads, provider="cpu",
                enable_endpoint_detection=True, rule1_min_trailing_silence=10.0,
                rule2_min_trailing_silence=end_silence_sec, rule3_min_utterance_length=float("inf"),
            )
            self.active_backend = "sherpa"

        self.listening = False
        self.stream = None
        self.previous = ""

    def set_bias_prompt(self, prompt):
        self.bias_prompt = prompt

    def ready(self, follow_up=False):
        self.wake.reset()
        self.listening = bool(follow_up)
        self.previous = ""
        if self.vad is not None:
            self.vad.reset()
        if self.recognizer is not None:
            self.stream = self.recognizer.create_stream() if follow_up else None

    def feed(self, frame):
        if len(frame) != FRAME_BYTES:
            raise ValueError("음성 프레임 크기가 올바르지 않습니다.")
        samples = np.frombuffer(frame, dtype="<i2")
        if not self.listening:
            if self.vad is not None:
                self.vad.observe_ambient(frame)
            scores = self.wake.predict(samples)
            if scores[self.wake_key] > self.wake_threshold:
                self.listening = True
                if self.vad is not None:
                    self.vad.reset()
                elif self.recognizer is not None:
                    self.stream = self.recognizer.create_stream()
                return "wake", ""
            return None

        # Path A: Contextual Biasing OpenAI Whisper-1 + Adaptive VAD
        if self.whisper is not None and self.vad is not None:
            ev = self.vad.feed(frame)
            if ev is None:
                return None
            kind, pcm = ev
            if kind == "speech_start":
                return "partial", "듣는 중..."
            if kind == "timeout":
                self.listening = False
                return "timeout", ""
            if kind == "utterance":
                self.listening = False
                text = self.whisper.transcribe(pcm, bias_prompt=self.bias_prompt)
                return ("result" if text else "timeout"), text
            return None

        # Path B: Local sherpa-onnx fallback
        self.stream.accept_waveform(16000, samples.astype(np.float32) / 32768)
        while self.recognizer.is_ready(self.stream):
            self.recognizer.decode_stream(self.stream)
        text = self.recognizer.get_result(self.stream).strip()
        if self.recognizer.is_endpoint(self.stream):
            self.stream = None
            self.listening = False
            return ("result" if text else "timeout"), text
        if text and text != self.previous:
            self.previous = text
            return "partial", text
        return None
