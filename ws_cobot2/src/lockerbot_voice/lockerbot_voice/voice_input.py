"""Wake-word detection and streaming Korean transcription."""
from pathlib import Path

import numpy as np
import sherpa_onnx
from openwakeword.model import Model

from .resources import model_dir

ASR_NAME = "sherpa-onnx-streaming-zipformer-korean-2024-06-16"
WAKE_NAME = "hello_rokey_8332_32"
FRAME_BYTES = 2560


class VoiceSession:
    def __init__(self, models=None, wake_threshold=0.3, num_threads=2):
        root = Path(models) if models else model_dir()
        asr_model = root / ASR_NAME
        wake_dir = root / "wakeword"
        wake_model = wake_dir / f"{WAKE_NAME}.onnx"
        if not wake_model.is_file():
            raise ValueError(f"헬로 로키 모델 파일을 찾을 수 없어요: {wake_model}")
        if not (asr_model / "tokens.txt").is_file():
            raise ValueError(f"한국어 STT 모델 폴더를 찾을 수 없어요: {asr_model}")
        self.wake_key = wake_model.stem
        self.wake_threshold = wake_threshold
        # ONNX runtime only: openWakeWord's tflite path needs tflite-runtime, which has no
        # Python 3.12 build. models/voice/wakeword holds the ONNX versions of all three models.
        self.wake = Model(
            wakeword_models=[str(wake_model)], inference_framework="onnx",
            melspec_model_path=str(wake_dir / "melspectrogram.onnx"),
            embedding_model_path=str(wake_dir / "embedding_model.onnx"),
        )
        self.recognizer = sherpa_onnx.OnlineRecognizer.from_transducer(
            tokens=str(asr_model / "tokens.txt"),
            encoder=str(asr_model / "encoder-epoch-99-avg-1.int8.onnx"),
            decoder=str(asr_model / "decoder-epoch-99-avg-1.onnx"),
            joiner=str(asr_model / "joiner-epoch-99-avg-1.int8.onnx"),
            sample_rate=16000, feature_dim=80, num_threads=num_threads, provider="cpu",
            enable_endpoint_detection=True, rule1_min_trailing_silence=10.0,
            rule2_min_trailing_silence=0.6, rule3_min_utterance_length=float("inf"),
        )
        self.stream = None
        self.previous = ""

    def ready(self, follow_up=False):
        self.wake.reset()
        self.stream = self.recognizer.create_stream() if follow_up else None
        self.previous = ""

    def feed(self, frame):
        if len(frame) != FRAME_BYTES:
            raise ValueError("음성 프레임 크기가 올바르지 않습니다.")
        samples = np.frombuffer(frame, dtype="<i2")
        if self.stream is None:
            scores = self.wake.predict(samples)
            if scores[self.wake_key] > self.wake_threshold:
                self.stream = self.recognizer.create_stream()
                return "wake", ""
            return None
        self.stream.accept_waveform(16000, samples.astype(np.float32) / 32768)
        while self.recognizer.is_ready(self.stream):
            self.recognizer.decode_stream(self.stream)
        text = self.recognizer.get_result(self.stream).strip()
        if self.recognizer.is_endpoint(self.stream):
            self.stream = None
            return ("result" if text else "timeout"), text
        if text and text != self.previous:
            self.previous = text
            return "partial", text
        return None
