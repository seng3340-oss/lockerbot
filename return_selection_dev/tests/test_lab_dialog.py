"""Terminal conversation (speak / listen / understand) with a fake voice worker; no mic, network or robot."""

import json
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
import lab_dialog as dialog_module
import lab_entry as lab


class FakeWorker:
    """Plays back scripted microphone sentences and GPT intents; records what the robot said."""

    def __init__(self, heard=(), intents=(), mic_ok=True, llm_ok=True):
        self.heard, self.intents = list(heard), list(intents)
        self.mic_ok, self.llm_ok = mic_ok, llm_ok
        self.spoken, self.payloads = [], []

    def __call__(self, args, stdin=None, timeout=60):
        if args[0] == "speak":
            self.spoken.append(args[1])
            return "LOCKERBOT_SPOKE=edge-tts\n"
        if args[0] == "listen":
            if not self.mic_ok:
                raise OSError("no microphone")
            text = self.heard.pop(0) if self.heard else ""
            return "LOCKERBOT_VOICE=" + json.dumps(["result" if text else "timeout", text], ensure_ascii=False) + "\n"
        if args[0] == "intent":
            self.payloads.append(json.loads(stdin))
            if not self.llm_ok:
                raise OSError("no network")
            return "LOCKERBOT_INTENT=" + json.dumps({"intent": self.intents.pop(0)}) + "\n"
        raise AssertionError(args)


def make(worker, typed_answers=()):
    answers = list(typed_answers)
    return dialog_module.Dialog("/nonexistent", runner=worker, input_fn=lambda prompt: answers.pop(0))


class DialogTests(unittest.TestCase):
    def test_everything_the_robot_says_is_spoken_and_printed(self):
        worker = FakeWorker()
        make(worker).say("안녕하세요")
        self.assertEqual(["안녕하세요"], worker.spoken)

    def test_check_in_by_voice_uses_the_llm_intent(self):
        worker = FakeWorker(heard=["나 출근했어"], intents=["CHECK_IN"])
        self.assertEqual("CHECK_IN", make(worker).ask_task("유지환"))
        self.assertEqual("나 출근했어", worker.payloads[0]["transcript"])
        self.assertEqual("유지환", worker.payloads[0]["employee"])

    def test_an_ambiguous_arrival_is_clarified_before_acting(self):
        worker = FakeWorker(heard=["나 왔어", "외출했다가 돌아왔어"], intents=["ARRIVAL", "RESUME"])
        dialog = make(worker)
        self.assertEqual("RESUME", dialog.ask_task("유지환"))
        self.assertTrue(any("출근하시는 건가요" in line for line in worker.spoken))

    def test_an_arrival_is_resolved_from_the_world_without_asking_again(self):
        worker = FakeWorker(heard=["나 왔어"], intents=["ARRIVAL"])
        self.assertEqual("CHECK_IN", make(worker).ask_task("유지환", resolve_arrival=lambda: "CHECK_IN"))
        self.assertNotIn("출근하시는 건가요, 아니면 외출하고 돌아오신 건가요?", worker.spoken)

    def test_an_arrival_the_world_cannot_resolve_is_still_asked(self):
        worker = FakeWorker(heard=["나 왔어", "복귀했어"], intents=["ARRIVAL", "RESUME"])
        self.assertEqual("RESUME", make(worker).ask_task("유지환", resolve_arrival=lambda: None))
        self.assertIn("출근하시는 건가요, 아니면 외출하고 돌아오신 건가요?", worker.spoken)

    def test_silence_is_asked_again_and_gives_up_after_the_attempts(self):
        worker = FakeWorker(heard=["", "", ""])
        self.assertIsNone(make(worker).ask_task("유지환", attempts=3))
        self.assertEqual(3, sum("잘 듣지 못했어요" in line for line in worker.spoken))

    def test_without_the_llm_a_keyword_fallback_still_understands_check_in(self):
        worker = FakeWorker(heard=["출근했어요"], llm_ok=False)
        self.assertEqual("CHECK_IN", make(worker).ask_task("유지환"))

    def test_a_broken_microphone_falls_back_to_typing_once_and_stays_there(self):
        worker = FakeWorker(mic_ok=False, intents=["CHECK_IN"])
        dialog = make(worker, typed_answers=["나 출근했어"])
        self.assertEqual("CHECK_IN", dialog.ask_task("유지환"))
        self.assertTrue(dialog._mic_failed)

    def test_consent_yes_no_and_unclear(self):
        yes = FakeWorker(heard=["응 가져가"], intents=["YES"])
        self.assertTrue(make(yes).ask_yes_no("가져가도 될까요?", "유지환"))
        self.assertEqual(dialog_module.CONSENT_QUESTION, yes.payloads[0]["pending_offer"])
        no = FakeWorker(heard=["아니요"], intents=["NO"])
        self.assertFalse(make(no).ask_yes_no("가져가도 될까요?", "유지환"))
        unclear = FakeWorker(heard=["음...", "글쎄"], intents=["UNKNOWN", "UNKNOWN"])
        self.assertIsNone(make(unclear).ask_yes_no("가져가도 될까요?", "유지환"))

    def test_keyword_fallback_never_confuses_negated_or_other_tasks(self):
        for text, expected in (("나 출근 안 했어", "UNKNOWN"), ("퇴근할게", "CHECK_OUT"), ("외출 갔다 왔어", "RESUME"),
                               ("잠깐 외출할게", "GO_OUT"), ("네", "YES"), ("아니요", "NO")):
            with self.subTest(text=text):
                self.assertEqual(expected, dialog_module.keyword_intent(text))


class IdentityTests(unittest.TestCase):
    def args(self, **values):
        return SimpleNamespace(test_unknown_face=False, test_user="jihwan", **values)

    def test_registered_faces_map_to_their_own_user_and_card(self):
        for name in ("jihwan", "seungmuk", "hojin", "soeun"):
            self.assertEqual(name, lab.identify_user(name, self.args()))
        self.assertEqual("seungmuk", dialog_module.card_owner("seungmuk_card"))
        self.assertEqual("유지환", dialog_module.display_name("jihwan"))

    def test_an_unknown_face_is_refused_unless_the_explicit_test_option_is_given(self):
        with self.assertRaisesRegex(RuntimeError, "등록된 얼굴이 아닙니다"):
            lab.identify_user("Unknown", self.args())
        self.assertEqual("jihwan", lab.identify_user("Unknown", SimpleNamespace(test_unknown_face=True, test_user="jihwan")))

    def test_face_database_is_found_next_to_the_models_folder_and_prefers_insightface(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder) / "face_recognition_test"
            (root / "models").mkdir(parents=True)
            args = SimpleNamespace(face_models=root / "models", test_unknown_face=False)
            self.assertEqual("insightface", lab.face_settings(args)["backend"])  # missing file: default, error is explicit later
            (root / "face_db_insightface.npz").write_bytes(b"x")
            settings = lab.face_settings(args)
            self.assertEqual(root / "face_db_insightface.npz", settings["db"])
            self.assertEqual("insightface", settings["backend"])
            (root / "face_db_insightface.npz").unlink()
            (root / "models" / "face_db_sface.npz").write_bytes(b"x")
            self.assertEqual("sface", lab.face_settings(args)["backend"])

    def test_announce_goes_through_the_dialog_when_one_is_active(self):
        spoken = Mock()
        lab.DIALOG = SimpleNamespace(say=spoken)
        try:
            lab.announce("안내")
        finally:
            lab.DIALOG = None
        spoken.assert_called_once_with("안내")


FAKE_WORKER = """
import json, sys
if sys.argv[1] == "speak":
    print("LOCKERBOT_SPOKE=fake", flush=True)
elif sys.argv[1] == "listen" and "--armed" in sys.argv:
    print("LOCKERBOT_READY", flush=True)
    line = sys.stdin.readline()
    print("LOCKERBOT_VOICE=" + json.dumps(["result", "armed " + line.split()[1]]), flush=True)
else:
    print("LOCKERBOT_VOICE=" + json.dumps(["result", "cold"]), flush=True)
"""


class PrewarmedListenerTests(unittest.TestCase):
    def dialog(self, folder):
        worker = Path(folder) / "worker.py"
        worker.write_text(FAKE_WORKER)
        dialog = dialog_module.Dialog(folder, speak=True)
        dialog.python = sys.executable
        patcher = patch.object(dialog_module, "WORKER", worker)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.addCleanup(dialog.close)
        return dialog

    def test_the_microphone_process_starts_while_the_robot_speaks_and_is_used_by_hear(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            dialog = self.dialog(folder)
            dialog.say("안녕하세요")
            self.assertIsNotNone(dialog._listener)
            self.assertEqual("armed 7.0", dialog.hear(7.))
            self.assertIsNone(dialog._listener)  # consumed

    def test_without_a_prewarmed_process_hear_still_listens(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            dialog = self.dialog(folder)
            self.assertEqual("cold", dialog.hear(5.))

    def test_a_dead_prewarmed_process_falls_back_to_a_cold_listen(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            dialog = self.dialog(folder)
            dialog.say("안녕하세요")
            dialog._listener.kill(); dialog._listener.wait()
            self.assertEqual("cold", dialog.hear(5.))


class SpeakWhileMovingTests(unittest.TestCase):
    def make(self, speak):
        return dialog_module.Dialog("x", speak=True, runner=lambda args, stdin=None, timeout=60: speak(args))

    def test_the_sentence_is_spoken_while_the_action_runs_and_both_finish_before_it_returns(self):
        import threading
        spoke, moved = threading.Event(), threading.Event()
        order = []

        def speak(args):
            order.append("speech start")
            spoke.set()
            self.assertTrue(moved.wait(2))  # the move is in progress while the robot is still talking
            order.append("speech end")

        def action():
            self.assertTrue(spoke.wait(2))  # the speech began before the move finished
            order.append("move")
            moved.set()
            return "moved"

        dialog = self.make(speak)
        with patch("builtins.print"):
            result = dialog.say_during("안녕하세요", action)
        self.assertEqual("moved", result)
        self.assertEqual(["speech start", "move", "speech end"], order)

    def test_a_failing_action_still_waits_for_the_sentence_and_raises(self):
        done = []
        dialog = self.make(lambda args: done.append("spoke"))
        with patch("builtins.print"), self.assertRaises(RuntimeError):
            dialog.say_during("안녕", Mock(side_effect=RuntimeError("이동 실패")))
        self.assertEqual(["spoke"], done)

    def test_the_face_phase_sentences_do_not_start_the_microphone_process_that_would_slow_recognition(self):
        dialog = self.make(lambda args: None)
        with patch.object(dialog, "_prewarm") as prewarm, patch("builtins.print"):
            dialog.say_during("고개를 듭니다", lambda: None)
            prewarm.assert_not_called()
            dialog.say("안녕하세요, 지환님")  # after the face is known the microphone is prepared as before
            prewarm.assert_called_once()

    def test_a_silent_run_still_performs_the_action(self):
        dialog = dialog_module.Dialog("x", speak=False, runner=lambda *a, **k: self.fail("must not speak"))
        with patch("builtins.print"):
            self.assertEqual(5, dialog.say_during("조용히", lambda: 5))


class FaceRetryTests(unittest.TestCase):
    """A face that is not found / not registered lowers the head and waits for the wake word again."""

    def run_flow(self, faces, wake_times=3):
        from lab_entry_vision import LabVisionTimeout
        robot, vision, dialog = Mock(), Mock(), Mock()
        dialog.say_during.side_effect = lambda text, action: action()  # the real one speaks while the action runs
        results = iter(faces)

        def get_face():
            value = next(results)
            if isinstance(value, Exception):
                raise value
            return value
        vision.get_face.side_effect = get_face
        poses = {"waiting": [0.] * 6, "greeting": [1.] * 6}
        args = SimpleNamespace(test_unknown_face=False, test_user="jihwan")
        with patch.object(lab, "listen_for_wake_word") as wake:
            user = lab.wait_for_registered_face(robot, vision, dialog, poses, args)
        return user, robot, dialog, wake, poses, LabVisionTimeout

    def test_a_timeout_lowers_the_head_waits_again_and_the_next_call_succeeds(self):
        from lab_entry_vision import LabVisionTimeout
        user, robot, dialog, wake, poses, _ = self.run_flow([LabVisionTimeout("no face"), "jihwan"])
        self.assertEqual("jihwan", user)
        self.assertEqual(2, wake.call_count)  # waited for the wake word a second time
        self.assertEqual([call(poses["waiting"], poses["greeting"]), call(poses["greeting"], poses["waiting"]),
                          call(poses["waiting"], poses["greeting"])], robot.move_camera_view.call_args_list)
        self.assertTrue(any("얼굴을 확인하지 못했어요" in str(c) for c in dialog.say_during.call_args_list))

    def test_an_unregistered_face_does_the_same_instead_of_stopping(self):
        user, robot, dialog, wake, poses, _ = self.run_flow(["Unknown", "soeun"])
        self.assertEqual("soeun", user)
        self.assertEqual(2, wake.call_count)
        self.assertEqual(call(poses["greeting"], poses["waiting"]), robot.move_camera_view.call_args_list[1])

    def test_a_recognised_face_goes_straight_on_without_lowering_the_head(self):
        user, robot, dialog, wake, poses, _ = self.run_flow(["jihwan"])
        self.assertEqual("jihwan", user)
        self.assertEqual(1, wake.call_count)
        robot.move_camera_view.assert_called_once_with(poses["waiting"], poses["greeting"])

    def test_it_keeps_trying_for_several_failed_calls(self):
        from lab_entry_vision import LabVisionTimeout
        user, robot, dialog, wake, poses, _ = self.run_flow([LabVisionTimeout("x"), "Unknown", LabVisionTimeout("y"), "hojin"])
        self.assertEqual("hojin", user)
        self.assertEqual(4, wake.call_count)

    def test_a_wake_word_timeout_still_ends_the_run(self):
        robot, vision, dialog = Mock(), Mock(), Mock()
        dialog.say_during.side_effect = lambda text, action: action()
        with patch.object(lab, "listen_for_wake_word", side_effect=RuntimeError("호출을 기다리는 시간이 지났습니다")), \
                self.assertRaises(RuntimeError):
            lab.wait_for_registered_face(robot, vision, dialog, {"waiting": [0.] * 6, "greeting": [1.] * 6},
                                         SimpleNamespace(test_unknown_face=False, test_user="x"))


if __name__ == "__main__":
    unittest.main()
