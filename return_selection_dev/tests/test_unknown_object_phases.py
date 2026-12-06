"""Every phase the scan worker can report must have a label in RViz (live_rviz) and in the browser (app.js).

A missing RViz label used to raise KeyError in the display loop and close the whole live session.
"""

import ast
from pathlib import Path
import re
import unittest

SIM = Path(__file__).resolve().parents[1] / "unknown_object_sim"


def reported_phases():
    phases = {"ready", "scanning", "complete", "failed", "orbit", "extra", "overview"}  # capture kinds + states
    for name in ("web.py", "pipeline.py", "experiment.py"):
        text = (SIM / name).read_text()
        phases |= set(re.findall(r'phase="([a-z_]+)"', text))
        phases |= set(re.findall(r'progress\("([a-z_]+)"', text))
        phases |= set(re.findall(r'on_move\([^)]*"([a-z_]+)"', text))
    return phases - {"scanning"}


class PhaseLabelTests(unittest.TestCase):
    def test_rviz_has_a_label_for_every_phase(self):
        tree = ast.parse((SIM / "live_rviz.py").read_text())
        labels = next(ast.literal_eval(node.value) for node in tree.body
                      if isinstance(node, ast.Assign) and getattr(node.targets[0], "id", "") == "LABELS")
        self.assertEqual(sorted(reported_phases() - set(labels)), [])

    def test_browser_has_a_text_for_every_running_phase(self):
        script = (SIM / "web_assets" / "app.js").read_text()
        block = script[script.index("const phases = {"):script.index("};", script.index("const phases = {"))]
        texts = set(re.findall(r"^\s*([a-z_]+):", block, re.M))
        missing = reported_phases() - texts - {"complete", "failed"}   # those two use their own messages
        self.assertEqual(sorted(missing), [])


if __name__ == "__main__":
    unittest.main()
