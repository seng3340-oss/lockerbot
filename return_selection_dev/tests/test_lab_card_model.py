"""The PR #15 card model names its classes without the '_card' suffix; the lab flow keys on '<user>_card'."""

from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
WEIGHTS = ROOT / "training/card_model_release/models/EXP03_YOLO26n.pt"


class _Model:
    def __init__(self, names):
        self.model = type("Inner", (), {"names": dict(names)})()

    @property
    def names(self):
        return self.model.names


class CardModelNameTests(unittest.TestCase):
    def load(self, names):
        import lab_entry_vision as vision
        owner = vision.LabVision.__new__(vision.LabVision)
        owner._load_yolo = lambda weights: _Model(names)
        return vision._model_names(owner._load_card_model("x"))

    def test_suffixless_release_names_get_the_card_suffix(self):
        names = self.load({0: "hojin", 1: "jihwan", 2: "seungmuk", 3: "soeun"})
        self.assertEqual(["hojin_card", "jihwan_card", "seungmuk_card", "soeun_card"], [names[i] for i in range(4)])

    def test_already_suffixed_names_are_unchanged(self):
        self.assertEqual({0: "hojin_card"}, self.load({0: "hojin_card"}))

    def test_default_weights_are_the_pr15_release_and_exist(self):
        import lab_entry
        self.assertEqual(WEIGHTS, lab_entry.CARD_WEIGHTS)
        self.assertTrue(WEIGHTS.is_file())


class OnePerCardTests(unittest.TestCase):
    def test_overlapping_detections_of_one_card_collapse_but_separate_cards_stay(self):
        import lab_entry_vision as vision
        same = [{"label": "jihwan_card", "conf": 0.9, "box": [100, 100, 300, 200]},
                {"label": "soeun_card", "conf": 0.75, "box": [104, 98, 304, 202]}]
        self.assertEqual(["jihwan_card"], [f["label"] for f in vision._one_per_card(same)])
        apart = same + [{"label": "hojin_card", "conf": 0.8, "box": [400, 100, 600, 200]}]
        self.assertEqual(["jihwan_card", "hojin_card"], [f["label"] for f in vision._one_per_card(apart)])


if __name__ == "__main__":
    unittest.main()
