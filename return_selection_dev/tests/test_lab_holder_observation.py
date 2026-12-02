"""이름별 고정 꽂이와 실제 카드 분류 대조. 합성 프레임만 사용한다."""

from pathlib import Path
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
import lab_entry_vision as vision_module


class HolderObservationTests(unittest.TestCase):
    def fixture(self, point=(0., 0., 100.)):
        vision = object.__new__(vision_module.LabVision)
        vision._lock = threading.RLock()
        vision._require_open, vision._preview = Mock(), Mock()
        vision._source = SimpleNamespace(intr=None)
        vision._still_frame = Mock(return_value=(np.zeros((10, 10, 3), np.uint8), np.zeros((10, 10)), [0.] * 6))
        vision._mask_point = Mock(return_value=np.asarray(point))
        vision._tracker = SimpleNamespace(transform_points=lambda p, *args: p)
        vision._card_model, vision._imgsz, vision._device = None, 640, "cpu"
        vision._any_card_as = "jihwan_card"
        holders = {uid: dict(posx=[x, y, 100., 0., 0., 0.]) for uid, x, y in
                   (("jihwan", 0., 0.), ("hojin", 100., 0.), ("soeun", 0., 100.), ("seungmuk", 100., 100.))}
        return vision, holders

    def detection(self, label):
        return dict(label=label, mask=np.zeros((10, 10), np.uint8), box=(0, 0, 9, 9))

    def test_one_card_in_its_named_holder_is_enough(self):
        vision, holders = self.fixture()
        with patch.object(vision_module, "_predict", return_value=[self.detection("jihwan")]):
            result = vision.observe_holder_card(Mock(), None, holders, "jihwan", confirm_frames=2)
        self.assertEqual("jihwan", result["user_id"])
        self.assertEqual(2, vision._still_frame.call_count)

    def test_any_card_test_option_cannot_substitute_another_users_card(self):
        vision, holders = self.fixture()
        with patch.object(vision_module, "_predict", return_value=[self.detection("soeun")]), patch.object(
                vision_module.time, "monotonic", side_effect=[0., 0., 1.]):
            with self.assertRaises(vision_module.LabVisionTimeout):
                vision.observe_holder_card(Mock(), None, holders, "jihwan", timeout=.5)

    def test_missing_card_duplicate_or_wrong_holder_is_refused(self):
        for detections, point in (([], (0., 0., 100.)),
                                  ([self.detection("jihwan"), self.detection("jihwan")], (0., 0., 100.)),
                                  ([self.detection("jihwan")], (100., 100., 100.))):
            vision, holders = self.fixture(point)
            with patch.object(vision_module, "_predict", return_value=detections), patch.object(
                    vision_module.time, "monotonic", side_effect=[0., 0., 1.]):
                with self.assertRaises(vision_module.LabVisionTimeout):
                    vision.observe_holder_card(Mock(), None, holders, "jihwan", timeout=.5)


if __name__ == "__main__":
    unittest.main()
