"""--ui-mic 진단: 로봇 없이 노트북 마이크(C270)의 호출어 점수와 용건 받아쓰기를 확인한다.

    .venv/bin/python scripts/ui_mic_check.py [장치] [증폭배수]    # 기본 C270, Ctrl+C로 종료
"""
import os
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE / "voice")]
import lab_web  # noqa: E402
import voice_input  # noqa: E402


def main():
    panel = lab_web.Panel(local_mic=True)
    device = sys.argv[1] if len(sys.argv) > 1 else "C270"
    gain = float(sys.argv[2]) if len(sys.argv) > 2 else 1.
    print("장치:", panel.start_local_mic(device, gain))
    voice = voice_input.VoiceSession()
    key = voice_input.WAKE_MODEL.stem
    while True:
        voice.ready()
        panel.state.update(listening="wake", drawer="idle")
        print(f"\n[대기] '헬로 로키'라고 말해 보세요 (기준 {voice_input.TABLET_WAKE_THRESHOLD:.2f})")
        best, peak, shown = 0., 0, time.monotonic()
        while True:
            _, frame = panel.next_input(.2)
            if frame is None:
                continue
            samples = np.frombuffer(frame, dtype="<i2")
            peak = max(peak, int(np.abs(samples).max()))
            score = float(voice.wake.predict(samples)[key])
            best = max(best, score)
            if score > voice_input.TABLET_WAKE_THRESHOLD:
                print(f"[호출 감지] 점수 {score:.3f}  최대 음량 {peak}/32767{'  ← 잘림' if peak > 32000 else ''}")
                break
            if time.monotonic() - shown > 3:
                print(f"  최근 3초 최고 점수 {best:.3f}  최대 음량 {peak}")
                best, peak, shown = 0., 0, time.monotonic()
        voice.ready(follow_up=True)
        with panel.condition:
            panel.frames.clear()
        print("[용건] 이제 '나 출근했어'처럼 말해 보세요")
        deadline, peak = time.monotonic() + 15, 0
        while time.monotonic() < deadline:
            _, frame = panel.next_input(.2)
            if frame is None:
                continue
            peak = max(peak, int(np.abs(np.frombuffer(frame, dtype="<i2")).max()))
            event = voice.feed(frame)
            if event and event[0] in ("result", "timeout"):
                print(f"[받아쓰기] '{event[1] or '(빈 문장)'}'  최대 음량 {peak}/32767")
                break
        else:
            print("[받아쓰기] 15초 안에 문장이 끝나지 않았어요")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        os._exit(0)  # skip the capture thread's PortAudio error while the interpreter shuts down
