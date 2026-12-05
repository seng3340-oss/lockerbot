"""Wake-word detection (openWakeWord) and Contextual Biasing STT (OpenAI Whisper-1) with sherpa-onnx fallback."""
import os
from pathlib import Path
import sys

import numpy as np
from openwakeword.model import Model

ROOT = Path(__file__).resolve().parent
PROJECT_ROOT = ROOT.parents[1]
VOICE_PKG = PROJECT_ROOT / "ws_cobot2" / "src" / "lockerbot_voice"
if str(VOICE_PKG) not in sys.path:
    sys.path.insert(0, str(VOICE_PKG))

ASR_MODEL = Path(os.environ.get("LOCKERBOT_ASR_MODEL")
                 or PROJECT_ROOT / "models/sherpa-onnx-streaming-zipformer-korean-2024-06-16")
WAKE_MODEL = ROOT / "hello_rokey_8332_32.tflite"
ENV_FILE = PROJECT_ROOT / ".env"
TABLET_WAKE_THRESHOLD = 0.20
FRAME_BYTES = 2560


class VoiceSession:
    def __init__(self, stt_backend=None, bias_prompt=None, end_silence_sec=None):
        if not WAKE_MODEL.is_file():
            raise ValueError("헬로 로키 모델 파일을 찾을 수 없어요.")
        self.wake = Model(wakeword_models=[str(WAKE_MODEL)], inference_framework="tflite")
        self.bias_prompt = bias_prompt
        end_silence = float(end_silence_sec if end_silence_sec is not None
                            else os.environ.get("LOCKERBOT_STT_END_SILENCE", "1.0"))
        requested = (stt_backend or os.environ.get("LOCKERBOT_STT_BACKEND", "whisper")).strip().lower()

        self.whisper = None
        self.vad = None
        self.recognizer = None
        self.active_backend = "whisper"

        if requested != "sherpa":
            try:
                from lockerbot_voice.contextual_stt import AdaptiveVAD, ContextualWhisperSTT
                self.whisper = ContextualWhisperSTT(env_file=ENV_FILE)
                self.vad = AdaptiveVAD(end_silence_sec=end_silence)
            except Exception:  # noqa: BLE001 - fall back to local sherpa-onnx if offline / no API key
                self.whisper = None

        if self.whisper is None:
            import sherpa_onnx
            self.recognizer = sherpa_onnx.OnlineRecognizer.from_transducer(
                tokens=str(ASR_MODEL / "tokens.txt"),
                encoder=str(ASR_MODEL / "encoder-epoch-99-avg-1.int8.onnx"),
                decoder=str(ASR_MODEL / "decoder-epoch-99-avg-1.onnx"),
                joiner=str(ASR_MODEL / "joiner-epoch-99-avg-1.int8.onnx"),
                sample_rate=16000, feature_dim=80, num_threads=2, provider="cpu",
                enable_endpoint_detection=True, rule1_min_trailing_silence=10.0,
                rule2_min_trailing_silence=end_silence, rule3_min_utterance_length=float("inf"),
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
            if scores[WAKE_MODEL.stem] > TABLET_WAKE_THRESHOLD:
                self.listening = True
                if self.vad is not None:
                    self.vad.reset()
                elif self.recognizer is not None:
                    self.stream = self.recognizer.create_stream()
                return "wake", ""
            return None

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
