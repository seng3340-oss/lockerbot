"""Both supported directory layouts must resolve without relying on CWD."""

from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from _support import DEV_ROOT, REFERENCE
from lockerbot_return_selection.reference import reference_root


class ReferenceLayoutTests(unittest.TestCase):
    def seed(self, root):
        for name in ("ws_cobot2/src/lockerbot_storage/lockerbot_storage/__init__.py",
                     "ws_cobot2/src/lockerbot_interfaces/action/ExecuteRobotStep.action"):
            target = root / name
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text("")

    def test_current_installation_is_resolved_from_script_location(self):
        self.assertEqual(REFERENCE, reference_root(DEV_ROOT))

    def test_repository_checkout_layout(self):
        with TemporaryDirectory() as directory:
            root = Path(directory) / "checkout"
            self.seed(root)
            self.assertEqual(root, reference_root(root / "return_selection_dev"))

    def test_original_sibling_layout(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            self.seed(root / "lockerbot")
            self.assertEqual(root / "lockerbot", reference_root(root / "return_selection_dev"))

    def test_missing_or_ambiguous_references_are_rejected(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            with self.assertRaises(ValueError):reference_root(root / "return_selection_dev")
            self.seed(root)
            self.seed(root / "lockerbot")
            with self.assertRaises(ValueError):reference_root(root / "return_selection_dev")
