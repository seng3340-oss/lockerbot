"""Terminal-mode microphone (scripts/lab_mic.py): C270 picked by default, 48 kHz decimated to 16 kHz frames."""

from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
import lab_mic  # noqa: E402

DEVICES = [
    {"name": "sof-hda-dsp: - (hw:0,0)", "max_input_channels": 2, "default_samplerate": 48000.},
    {"name": "HDMI 0", "max_input_channels": 0, "default_samplerate": 48000.},
    {"name": "C270 HD WEBCAM: USB Audio (hw:2,0)", "max_input_channels": 1, "default_samplerate": 48000.},
]


def query(device=None, kind=None):
    if device is None:
        return DEVICES
    if not 0 <= device < len(DEVICES) or (kind == "input" and not DEVICES[device]["max_input_channels"]):
        raise ValueError("no such device")
    return DEVICES[device]


class ResolveTests(unittest.TestCase):
    def resolve(self, spec, devices=DEVICES, pulse=None):
        with patch("sounddevice.query_devices", side_effect=lambda d=None, k=None: devices if d is None else query(d, k)), \
                patch.object(lab_mic, "_pulse_source", return_value=pulse), patch.dict("os.environ", {}, clear=False):
            return lab_mic.resolve(spec)

    def test_a_plugged_in_c270_is_used_by_default(self):
        device, what, name = self.resolve("")
        self.assertEqual(2, device)
        self.assertEqual("C270", name)

    def test_without_a_c270_the_system_default_is_used(self):
        device, what, _ = self.resolve("", devices=DEVICES[:2])
        self.assertIsNone(device)
        self.assertIn("기본 마이크", what)

    def test_a_c270_held_by_pulseaudio_is_used_through_its_source(self):
        with patch.dict("os.environ", {}, clear=False):
            device, what, _ = self.resolve("", devices=DEVICES[:2], pulse="alsa_input.usb-046d_C270_HD_WEBCAM-02.mono")
        self.assertEqual("pulse", device)

    def test_default_and_explicit_names_and_numbers(self):
        self.assertIsNone(self.resolve("default")[0])
        self.assertEqual(0, self.resolve("sof-hda")[0])
        self.assertEqual(2, self.resolve("2")[0])
        with self.assertRaisesRegex(RuntimeError, "찾지 못했습니다"):
            self.resolve("Blue Yeti")


class FakeStream:
    """48 kHz int16 mono: a 1 kHz tone, read in the block sizes the code asks for."""

    def __init__(self, rate=48000):
        self.rate, self.position = rate, 0

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def read(self, count):
        t = (self.position + np.arange(count)) / self.rate
        self.position += count
        return (np.sin(2 * np.pi * 1000. * t) * 8000).astype("<i2").tobytes(), False


class FramesTests(unittest.TestCase):
    def frames(self, step, count=20, gain=1.):
        with patch.object(lab_mic, "_open", return_value=(FakeStream(16000 * step), step)):
            gen = lab_mic.frames(2560, device=2, gain=gain)
            out = [next(gen) for _ in range(count)]
            gen.close()
        return out

    def test_48_khz_comes_out_as_16_khz_frames_of_the_asked_size(self):
        out = self.frames(3)
        self.assertTrue(all(len(raw) == 2560 and not overflow for raw, overflow in out))
        samples = np.frombuffer(b"".join(raw for raw, _ in out[2:]), dtype="<i2").astype(float)
        spectrum = np.abs(np.fft.rfft(samples))
        peak_hz = np.argmax(spectrum) * 16000 / len(samples)
        self.assertAlmostEqual(1000., peak_hz, delta=20.)  # still a 1 kHz tone at 16 kHz: decimated, not just cut

    def test_gain_multiplies_the_samples(self):
        quiet = np.frombuffer(self.frames(1, 5)[-1][0], dtype="<i2").astype(float)
        loud = np.frombuffer(self.frames(1, 5, gain=2.)[-1][0], dtype="<i2").astype(float)
        self.assertAlmostEqual(2., np.abs(loud).max() / np.abs(quiet).max(), delta=0.01)


if __name__ == "__main__":
    unittest.main()
