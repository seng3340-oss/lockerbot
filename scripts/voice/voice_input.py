"""Wake-word detection and streaming Korean transcription."""
import os
from pathlib import Path

import numpy as np
import sherpa_onnx
from openwakeword.model import Model

ROOT = Path(__file__).resolve().parent
PROJECT_ROOT = ROOT.parents[1]
# The Korean streaming ASR model is downloaded by `bash scripts/lockerbot.sh setup` (too large for git).
# The lockerbot-lab Docker image ships it elsewhere and points LOCKERBOT_ASR_MODEL at it.
ASR_MODEL = Path(os.environ.get("LOCKERBOT_ASR_MODEL")
                 or PROJECT_ROOT / "models/sherpa-onnx-streaming-zipformer-korean-2024-06-16")
WAKE_MODEL = ROOT / "hello_rokey_8332_32.tflite"
TABLET_WAKE_THRESHOLD = 0.20
FRAME_BYTES = 2560


class VoiceSession:
    def __init__(self):
        if not WAKE_MODEL.is_file():
            raise ValueError("헬로 로키 모델 파일을 찾을 수 없어요.")
        self.wake = Model(wakeword_models=[str(WAKE_MODEL)], inference_framework="tflite")
        self.recognizer = sherpa_onnx.OnlineRecognizer.from_transducer(
            tokens=str(ASR_MODEL / "tokens.txt"),
            encoder=str(ASR_MODEL / "encoder-epoch-99-avg-1.int8.onnx"),
            decoder=str(ASR_MODEL / "decoder-epoch-99-avg-1.onnx"),
            joiner=str(ASR_MODEL / "joiner-epoch-99-avg-1.int8.onnx"),
            sample_rate=16000, feature_dim=80, num_threads=2, provider="cpu",
            enable_endpoint_detection=True, rule1_min_trailing_silence=10.0,
            rule2_min_trailing_silence=1.5, rule3_min_utterance_length=float("inf"),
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
            if scores[WAKE_MODEL.stem] > TABLET_WAKE_THRESHOLD:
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
