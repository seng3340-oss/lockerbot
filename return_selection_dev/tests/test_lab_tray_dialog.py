"""재배치 응답의 전체 기한/정확한 확인/키보드 전환. 실제 마이크 미사용."""
import json
from pathlib import Path
import subprocess
import sys
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
from lab_dialog import Dialog


class Clock:
    def __init__(self):
        self.now = 0.
    def monotonic(self):
        return self.now


class RearrangementTests(unittest.TestCase):
    def dialog(self, heard=(), typed=(), *, mic_error=False, clock=None):
        clock = clock or Clock()
        sentences, answers = iter(heard), iter(typed)
        calls = []
        def worker(args, stdin=None, timeout=60):
            if args[0] == "speak":
                return ""
            self.assertEqual("listen", args[0])  # GPT intent를 호출하지 않는다.
            calls.append(timeout)
            if mic_error:
                raise OSError("no microphone")
            clock.now += min(20., float(args[1]))
            text = next(sentences, "")
            return "LOCKERBOT_VOICE=" + json.dumps(["result" if text else "timeout", text])
        dialog = Dialog("/unused", runner=worker, input_fn=lambda prompt: next(answers))
        return dialog, clock, calls

    def test_only_final_whole_ne_confirms(self):
        dialog, clock, calls = self.dialog(["네 아직 안 됐어요", "네abc", "아직", "네."])
        with patch("lab_dialog.time.monotonic", clock.monotonic):
            self.assertEqual("confirmed", dialog.wait_for_rearrangement("겹침", timeout=120.))
        self.assertEqual(4, len(calls))

    def test_total_deadline_is_not_reset_by_silence_or_no(self):
        dialog, clock, calls = self.dialog(["아니요", "", "아직", "", "", ""])
        with patch("lab_dialog.time.monotonic", clock.monotonic):
            self.assertEqual("timeout", dialog.wait_for_rearrangement("겹침", timeout=45.))
        self.assertEqual(45., clock.now)
        self.assertLessEqual(max(calls), 45.)

    def test_microphone_failure_uses_keyboard(self):
        dialog, clock, _ = self.dialog(typed=["네"], mic_error=True)
        with patch("lab_dialog.time.monotonic", clock.monotonic):
            self.assertEqual("confirmed", dialog.wait_for_rearrangement("겹침"))
        self.assertTrue(dialog._mic_failed)

    def test_keyboard_eof_does_not_confirm(self):
        dialog = Dialog("/unused", speak=False, typed=True, input_fn=Mock(side_effect=EOFError))
        self.assertEqual("input_error", dialog.wait_for_rearrangement("겹침"))

    def test_real_terminal_input_has_remaining_time_limit(self):
        dialog = Dialog("/unused", speak=False, typed=True)
        clock = Clock()
        def timed_select(read, write, errors, timeout):
            clock.now += timeout
            return [], [], []
        with patch("lab_dialog.time.monotonic", clock.monotonic), patch("lab_dialog.select.select", timed_select):
            self.assertEqual("timeout", dialog.wait_for_rearrangement("겹침", timeout=10.))
        self.assertEqual(10., clock.now)

    def test_cancel_never_becomes_confirmation(self):
        dialog, clock, _ = self.dialog(["취소"])
        with patch("lab_dialog.time.monotonic", clock.monotonic):
            self.assertEqual("cancelled", dialog.wait_for_rearrangement("겹침"))

    def test_worker_timeout_cannot_restart_overall_wait(self):
        clock = Clock()
        def runner(args, **kwargs):
            if args[0] == "speak":
                return ""
            clock.now += kwargs["timeout"]
            raise subprocess.TimeoutExpired(args, kwargs["timeout"])
        dialog = Dialog("/unused", runner=runner, input_fn=Mock(side_effect=AssertionError("late keyboard")))
        with patch("lab_dialog.time.monotonic", clock.monotonic):
            self.assertEqual("timeout", dialog.wait_for_rearrangement("겹침", timeout=10.))


if __name__ == "__main__":
    unittest.main()
