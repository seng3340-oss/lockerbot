"""부가 이벤트 로그의 지연 생성/실패 격리 시험. 임시 폴더와 합성 자료만 사용한다."""
from pathlib import Path
import json
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
from lab_stage_observation.eventlog import EventWriter, build_event_writer_factory


class EventLogTests(unittest.TestCase):
    def test_build_factory_writer_and_view_do_not_create_files_or_read_context(self):
        class Forbidden:
            def __getattribute__(self, name):
                raise AssertionError("raw observation/resource access forbidden")
        with tempfile.TemporaryDirectory() as temp:
            target = Path(temp) / "events"
            with patch.object(Path, "mkdir", side_effect=AssertionError("early mkdir")), \
                 patch.object(Path, "open", side_effect=AssertionError("early file open")):
                factory = build_event_writer_factory({"observation_logging": {"enabled": True, "directory": str(target)}})
                writer = factory(Forbidden())
                self.assertIsNone(writer.view(Forbidden()))
            self.assertFalse(target.exists())

    def test_original_event_times_phase_counts_and_unicode_are_preserved_as_json_lines(self):
        with tempfile.TemporaryDirectory() as temp:
            writer = EventWriter(Path(temp) / "events")
            events = [dict(event="visit", at=12.345, candidate="기준", visit=1, frames_per_view=8),
                      dict(event="observation", at=17.125, captured_at=[12., 13.],
                           processing_seconds={"total_s": 1.25}, actual_gain=.2)]
            for value in events:
                writer.event(value)
            lines = (writer.session_directory / "events.jsonl").read_text(encoding="utf-8").splitlines()
            self.assertEqual([json.loads(line) for line in lines], events)
            self.assertFalse(writer.disabled)
            self.assertEqual(list(writer.session_directory.iterdir()), [writer.session_directory / "events.jsonl"])

    def test_factory_creates_unique_session_directories_only_on_first_event(self):
        with tempfile.TemporaryDirectory() as temp:
            factory = build_event_writer_factory({"observation_logging": {"directory": temp}})
            first, second = factory(object()), factory(object())
            self.assertIsNone(first.session_directory)
            self.assertEqual(list(Path(temp).iterdir()), [])
            first.event({"event": "started", "at": 1.})
            second.event({"event": "started", "at": 2.})
            self.assertNotEqual(first.session_directory, second.session_directory)
            self.assertEqual(len(list(Path(temp).glob("session-*/events.jsonl"))), 2)

    def test_invalid_settings_are_rejected_before_filesystem_writes(self):
        invalid = [None, True, [], {"enabled": "true"}, {"enabled": 1}, {"directory": 5},
                   {"directory": ""}, {"directory": "   "}, {"directory": "bad\0name"}, {"unexpected": True}]
        with patch.object(Path, "mkdir", side_effect=AssertionError("filesystem write forbidden")):
            for value in invalid:
                with self.subTest(value=value), self.assertRaises(ValueError):
                    build_event_writer_factory({"observation_logging": value})
        self.assertIsNone(build_event_writer_factory({}))
        self.assertIsNone(build_event_writer_factory({"observation_logging": {"enabled": False}}))

    def test_relative_directory_uses_project_root_without_filesystem_access(self):
        with patch("lab_stage_observation.eventlog.PROJECT_ROOT", Path("/synthetic/project")):
            factory = build_event_writer_factory({"observation_logging": {"enabled": True, "directory": "logs/events"}})
            writer = factory(None)
        self.assertEqual(writer.directory, Path("/synthetic/project/logs/events"))
        self.assertIsNone(writer.session_directory)

    def test_io_failure_is_same_error_and_disables_all_later_io(self):
        with tempfile.TemporaryDirectory() as temp:
            writer = EventWriter(Path(temp) / "events")
            error = OSError("synthetic disk full")
            with patch.object(Path, "mkdir", side_effect=error) as mkdir:
                with self.assertRaises(OSError) as caught:
                    writer.event({"event": "started", "at": 1.})
                self.assertIs(caught.exception, error)
                self.assertTrue(writer.disabled)
                writer.event({"event": "observation", "at": 2.})
            self.assertEqual(mkdir.call_count, 1)

    def test_session_event_preserves_original_hardware_error_when_logging_fails(self):
        from lab_stage_observation.session import Session
        with tempfile.TemporaryDirectory() as temp:
            session = object.__new__(Session)
            session.clock, session.events, session.writer = lambda: 42., [], EventWriter(Path(temp) / "events")
            original = RuntimeError("synthetic controller failure")
            with patch.object(Path, "mkdir", side_effect=OSError("synthetic log denied")):
                with self.assertRaises(RuntimeError) as caught:
                    try:
                        raise original
                    except RuntimeError:
                        session.event("capture_error", reason=str(original))
                        raise
                session.event("finished", reason="stopped")
            self.assertIs(caught.exception, original)
            self.assertEqual([e["event"] for e in session.events], ["capture_error", "event_sink_error", "finished"])

    def test_serialization_failure_is_only_a_disabled_diagnostic_sink(self):
        with tempfile.TemporaryDirectory() as temp:
            writer = EventWriter(Path(temp) / "events")
            with self.assertRaisesRegex(OSError, "직렬화"):
                writer.event({"event": "invalid", "at": float("nan")})
            self.assertTrue(writer.disabled)
            self.assertFalse(writer.directory.exists())


if __name__ == "__main__":
    unittest.main()
