"""Microphone for the terminal-mode voice (wake word + answers): 16 kHz int16 frames from any input device.

Which device (``VOICE_MIC_DEVICE``, set by ``lab_entry --mic``):
  unset      a Logitech C270 if one is plugged in, otherwise the system default input
  "default"  the system default input
  other      part of a device name ("C270") or a device number

USB webcam mics such as the C270 refuse 16 kHz in ALSA, so the stream opens at the device's own rate
(a multiple of 16 kHz), is low-pass filtered and decimated here -- the same as the tablet UI path
(``lab_web.Panel.start_local_mic``, PR #26). ``LOCKERBOT_MIC_GAIN`` multiplies the samples (default 1).

In the Docker image the host's PulseAudio/PipeWire may hold the C270 open; when the ALSA device cannot be
opened, the matching PulseAudio source is used instead (``PULSE_SOURCE`` + the ALSA ``pulse`` device).
"""

from __future__ import annotations

import os
import re
import subprocess
import sys

DEFAULT_NAME = "C270"
RATE = 16000


def _find(spec):
    """sounddevice input device (index) for a name part or number; None when there is no such device."""
    import sounddevice

    if spec.isdecimal():
        try:
            sounddevice.query_devices(int(spec), "input")
            return int(spec)
        except (ValueError, sounddevice.PortAudioError):
            return None
    for index, info in enumerate(sounddevice.query_devices()):
        if info["max_input_channels"] > 0 and spec.lower() in info["name"].lower():
            return index
    return None


def _pulse_source(spec):
    """Name of a PulseAudio/PipeWire source whose name contains `spec` (e.g. alsa_input.usb-046d_C270_...)."""
    try:
        listing = subprocess.run(["pactl", "list", "short", "sources"], capture_output=True, text=True,
                                 timeout=3, check=False).stdout
    except (OSError, subprocess.TimeoutExpired):
        return None
    for line in listing.splitlines():
        fields = line.split("\t")
        if len(fields) > 1 and spec.lower() in fields[1].lower() and ".monitor" not in fields[1]:
            return fields[1]
    return None


def resolve(spec=None):
    """(device for sounddevice or None = system default, description, name part used for the mixer or None)."""
    spec = os.environ.get("VOICE_MIC_DEVICE") if spec is None else spec
    if spec in (None, ""):
        device = _find(DEFAULT_NAME)
        if device is not None:
            return device, f"{DEFAULT_NAME} 자동 선택", DEFAULT_NAME
        source = _pulse_source(DEFAULT_NAME)
        if source:
            os.environ["PULSE_SOURCE"] = source
            return "pulse", f"{DEFAULT_NAME} 자동 선택(PulseAudio {source})", None
        return None, f"{DEFAULT_NAME} 없음 → 기본 마이크", None
    if spec == "default":
        return None, "기본 마이크", None
    device = _find(spec)
    if device is not None:
        return device, spec, spec
    source = _pulse_source(spec)
    if source:
        os.environ["PULSE_SOURCE"] = source
        return "pulse", f"{spec}(PulseAudio {source})", None
    raise RuntimeError(f"마이크 '{spec}'를 찾지 못했습니다. 장치 목록: python -c 'import sounddevice; print(sounddevice.query_devices())'")


def set_level(name, level):
    """ALSA 'Mic' capture level (0-16 on the C270) of the card whose device name contains `name`."""
    import sounddevice

    if name is None or level < 0:
        return None
    device = _find(name)
    if device is None:
        return None
    card = re.search(r"\(hw:(\d+),", sounddevice.query_devices(device)["name"])
    if not card:
        return None
    done = subprocess.run(["amixer", "-q", "-c", card[1], "sset", "Mic", str(level)], check=False,
                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return done.returncode == 0


def _open(device, frame_samples):
    """(stream, decimation step) at 16 kHz or a whole multiple of it."""
    import sounddevice

    rate = RATE
    if device is not None:
        default = int(sounddevice.query_devices(device, "input")["default_samplerate"])
        if default % RATE == 0:
            rate = default
    try:
        sounddevice.check_input_settings(device=device, samplerate=rate, channels=1, dtype="int16")
    except sounddevice.PortAudioError:
        rate = RATE  # the device resamples itself (PulseAudio)
    step = rate // RATE
    stream = sounddevice.RawInputStream(samplerate=rate, channels=1, dtype="int16", device=device,
                                        blocksize=frame_samples * step)
    return stream, step


def frames(frame_bytes, device=None, gain=None):
    """Yield (16 kHz int16 frame of `frame_bytes`, overflow) forever from `device` (see resolve)."""
    import numpy as np
    import sounddevice
    from scipy.signal import firwin, lfilter, lfilter_zi

    gain = float(os.environ.get("LOCKERBOT_MIC_GAIN", "1")) if gain is None else gain
    frame_samples = frame_bytes // 2
    try:
        stream, step = _open(device, frame_samples)
    except sounddevice.PortAudioError:
        if device in (None, "pulse"):
            raise
        name = sounddevice.query_devices(device)["name"]
        source = _pulse_source(DEFAULT_NAME if DEFAULT_NAME.lower() in name.lower() else name.split(":")[0])
        if not source:
            raise
        print(f"[마이크] {name} 을(를) 직접 열 수 없어 PulseAudio {source} 로 듣습니다.", file=sys.stderr, flush=True)
        os.environ["PULSE_SOURCE"] = source
        stream, step = _open("pulse", frame_samples)
    taps = firwin(63, 7000, fs=RATE * step) if step > 1 else None
    state = lfilter_zi(taps, 1.) * 0. if step > 1 else None
    phase, pending = 0, np.zeros(0, dtype=np.int16)
    with stream:
        while True:
            raw, overflow = stream.read(frame_samples * step)
            samples = np.frombuffer(raw, dtype="<i2")
            if step > 1:
                filtered, state = lfilter(taps, 1., samples.astype(np.float32), zi=state)
                samples, phase = filtered[phase::step], (phase - len(filtered)) % step
            if step > 1 or gain != 1.:
                samples = np.clip(np.asarray(samples, np.float32) * gain, -32768, 32767).astype("<i2")
            pending = np.concatenate((pending, samples))
            while len(pending) >= frame_samples:
                frame, pending = pending[:frame_samples], pending[frame_samples:]
                yield frame.tobytes(), bool(overflow)
                overflow = False
