"""관리자 서랍 점검 화면: RealSense 물품 인식 결과를 바운딩 박스로 보낸다."""

from pathlib import Path
import sys
import threading
import time
import types
import unittest
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
import lab_entry_vision as lev  # noqa: E402
import lab_web  # noqa: E402

FRAME = np.zeros((480, 848, 3), np.uint8)
LIP_BALM = {"label": "lip_balm", "conf": 0.87, "box": [424., 120., 636., 240.]}


class PanelItemBoxTests(unittest.TestCase):
    def test_viewing_drawer_sends_item_boxes_to_the_admin_screen(self):
        panel = lab_web.Panel(admin=True)
        panel.update(phase="idle", drawer="viewing", level=2)
        self.assertTrue(panel.wants_items())
        panel.publish(FRAME, items=[LIP_BALM])
        boxes = panel.snapshot(admin=True)["boxes"]
        self.assertEqual(1, len(boxes))
        self.assertEqual("립밤 0.87", boxes[0]["name"])
        self.assertEqual("item", boxes[0]["kind"])
        np.testing.assert_allclose(boxes[0]["xyxy"], [0.5, 0.25, 0.75, 0.5])

    def test_item_boxes_only_while_a_drawer_is_being_viewed(self):
        panel = lab_web.Panel(admin=True)
        panel.update(phase="face", drawer="idle")
        self.assertFalse(panel.wants_items())
        panel.publish(FRAME, items=[LIP_BALM])  # a stale item result never lands on the face screen
        self.assertEqual([], panel.snapshot()["boxes"])

    def test_plain_frames_still_have_no_boxes(self):
        panel = lab_web.Panel(admin=True)
        panel.update(phase="idle", drawer="viewing", level=1)
        panel.publish(FRAME)
        shot = panel.snapshot(admin=True)
        self.assertTrue(shot["camera"])
        self.assertEqual([], shot["boxes"])


class TaskScanViewTests(unittest.TestCase):
    """외출·퇴근 작업(working) 중 관측·스캔할 때만 태블릿 작업 화면에 카메라와 물품 박스를 띄운다."""

    def panel(self):
        panel = lab_web.Panel()
        panel.update(phase="working", step="store", drawer="idle")
        return panel

    def test_no_camera_while_working_outside_a_scan(self):
        panel = self.panel()
        panel.publish(FRAME, items=[LIP_BALM])
        shot = panel.snapshot()
        self.assertFalse(shot["camera"])
        self.assertIsNone(shot["scan"])

    def test_scan_frames_carry_item_boxes(self):
        panel = self.panel()
        with panel.scan_view("서랍 관측"):
            panel.publish(FRAME, items=[LIP_BALM])
            shot = panel.snapshot()
        self.assertTrue(shot["camera"])
        self.assertEqual("서랍 관측", shot["scan"])
        self.assertEqual(["립밤 0.87"], [box["name"] for box in shot["boxes"]])

    def test_last_scan_stays_up_briefly_then_disappears(self):
        panel = self.panel()
        with panel.scan_view("물품 스캔"):
            panel.publish(FRAME, items=[LIP_BALM])
        self.assertTrue(panel.snapshot()["camera"])  # 관측이 끝난 직후에도 결과를 보여 준다
        panel.scan_until = time.monotonic() - 1
        shot = panel.snapshot()
        self.assertFalse(shot["camera"])
        self.assertIsNone(shot["scan"])

    def test_face_screen_is_unchanged(self):
        panel = lab_web.Panel()
        panel.update(phase="face", drawer="idle")
        panel.publish(FRAME, [{"bbox": [0, 0, 10, 10], "name": "soeun"}])
        self.assertEqual(["이소은"], [box["name"] for box in panel.snapshot()["boxes"]])


class VisionItemBoxTests(unittest.TestCase):
    def vision(self, viewing):
        vision = lev.LabVision.__new__(lev.LabVision)
        vision._lock = threading.RLock()
        vision._item_model, vision._imgsz, vision._device = object(), 640, "cpu"
        vision._tablet = types.SimpleNamespace(wants_items=lambda: viewing)
        return vision

    def test_items_are_detected_only_for_the_drawer_check(self):
        found = [LIP_BALM]
        with mock.patch.object(lev, "_predict", return_value=found) as predict:
            self.assertIs(found, self.vision(True)._tablet_items(FRAME))
            self.assertIsNone(self.vision(False)._tablet_items(FRAME))
        predict.assert_called_once()

    def test_scan_outlines_become_boxes_without_ignored_detections(self):
        published = []
        vision = self.vision(False)
        vision._tablet = types.SimpleNamespace(scan_view=None, publish=lambda image, items: published.append(items))
        mask = np.zeros(FRAME.shape[:2], np.uint8)
        mask[100:200, 300:500] = 255
        vision._tablet_scan_frame(FRAME, [(mask, "lip_balm 0.91 w=12mm"), (mask, "car_key 0.70 (서랍 밖, 무시)"),
                                          (mask, "ear_phone_case 0.66 (no depth)")])
        self.assertEqual([("lip_balm", 0.91, [300, 100, 500, 200]), ("ear_phone_case", 0.66, [300, 100, 500, 200])],
                         [(i["label"], i["conf"], i["box"]) for i in published[0]])

    def test_scan_view_is_skipped_without_a_tablet(self):
        vision = self.vision(False)
        vision._tablet = None
        with vision._tablet_scan("서랍 관측"):
            pass
        vision._tablet_scan_frame(FRAME, [])  # 태블릿이 없으면 아무것도 보내지 않는다

    def test_a_busy_model_is_not_waited_for(self):
        vision = self.vision(True)
        held = threading.Event()
        release = threading.Event()

        def hold():
            with vision._lock:
                held.set()
                release.wait(2)

        worker = threading.Thread(target=hold)
        worker.start()
        held.wait(2)
        try:
            with mock.patch.object(lev, "_predict", side_effect=AssertionError("model used while busy")):
                self.assertIsNone(vision._tablet_items(FRAME))
        finally:
            release.set()
            worker.join()


if __name__ == "__main__":
    unittest.main()
