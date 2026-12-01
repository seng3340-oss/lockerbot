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


if __name__ == "__main__":
    unittest.main()
