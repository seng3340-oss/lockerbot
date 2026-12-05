"""Always-on RealSense viewer: shared source, annotation lifetime, thread start/stop (no camera, no window)."""

from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
import lab_entry_vision as vm


class FakeRealSense:
    def __init__(self):
        self.reads, self.block = 0, threading.Event()
        self.block.set()
        self.intr = "intrinsics"

    def read(self):
        self.block.wait(2)
        self.reads += 1
        return np.full((48, 64, 3), self.reads % 255, np.uint8), np.zeros((48, 64), np.uint16)

    def release(self):
        self.released = True


def bare_vision(preview=True):
    vision = object.__new__(vm.LabVision)
    vision._preview_enabled = preview
    vision._published = None
    vision._viewer_stop = threading.Event()
    vision._viewer_thread = None
    vision._vision = Mock()
    vision._source = vm.SharedSource(FakeRealSense())
    return vision


class SharedSourceTests(unittest.TestCase):
    def test_attributes_pass_through_and_every_read_is_remembered(self):
        source = vm.SharedSource(FakeRealSense())
        self.assertEqual("intrinsics", source.intr)
        image, depth = source.read()
        self.assertIs(image, source.latest)

    def test_the_viewer_never_steals_a_frame_while_a_recognition_step_is_reading(self):
        raw = FakeRealSense()
        raw.block.clear()
        source = vm.SharedSource(raw)
        worker = threading.Thread(target=source.read)
        worker.start()
        time.sleep(0.1)
        self.assertIsNone(source.try_read())  # busy: the viewer skips this round
        raw.block.set()
        worker.join(2)
        self.assertIsNotNone(source.try_read())
        self.assertEqual(2, raw.reads)


class ViewerContentTests(unittest.TestCase):
    def test_idle_shows_the_plain_live_frame_and_recognition_shows_annotations_briefly(self):
        vision = bare_vision()
        self.assertIsNone(vision.viewer_frame())  # nothing read yet
        vision._source.read()
        plain = vision.viewer_frame()
        self.assertEqual((48, 64, 3), plain.shape)
        vision._preview(vision._source.latest, ["FACE ID"], boxes=[((5, 5, 30, 30), "jihwan 0.91")])
        annotated = vision.viewer_frame()
        self.assertFalse(np.array_equal(plain, annotated))  # box and text were drawn
        vision._published = (annotated, time.monotonic() - vm.VIEWER_ANNOTATION_SECONDS - 0.1)
        self.assertTrue(np.array_equal(plain[30:, :], vision.viewer_frame()[30:, :]))  # stale: back to plain video

    def test_segmentation_outlines_and_labels_are_drawn_on_the_published_frame(self):
        vision = bare_vision()
        vision._source.read()
        frame = np.zeros((48, 64, 3), np.uint8)
        mask = np.zeros((48, 64), np.uint8)
        mask[10:30, 12:40] = 255
        vision._preview(frame, ["ITEM SCAN"], outlines=[(mask, "car_key 0.95")])
        shown = vision._published[0]
        self.assertGreater(int(shown[29, 12:40].sum()), 0)  # yellow contour on the mask edge (below the text)
        self.assertEqual(0, int(shown[40:, 50:].sum()))  # untouched area

    def test_preview_off_publishes_nothing(self):
        vision = bare_vision(preview=False)
        vision._preview(np.zeros((8, 8, 3), np.uint8), ["x"])
        self.assertIsNone(vision._published)


class FaceDecisionTests(unittest.TestCase):
    """get_face: each frame stands alone; a decision needs the same name in 3 frames within a short window."""

    def make(self, frames):
        vision = bare_vision(preview=False)
        vision._lock = threading.RLock()
        vision._closed = False
        vision._face_test = SimpleNamespace(UNKNOWN="Unknown")
        vision._read = lambda: (np.zeros((48, 64, 3), np.uint8), None)
        vision._preview = Mock()
        scripted = iter(frames)
        last = frames[-1]
        vision._analyze_faces = lambda image: next(scripted, last)
        return vision

    @staticmethod
    def face(name, score=0.9, width=120):
        return {"name": name, "score": score, "bbox": [0, 0, width, width]}

    def test_a_face_that_only_appears_after_empty_frames_is_still_recognised(self):
        vision = self.make([[]] * 8 + [[self.face("jihwan")]] * 3)
        self.assertEqual("jihwan", vision.get_face(timeout=2))

    def test_one_blurred_or_flickering_frame_does_not_restart_the_count(self):
        frames = [[self.face("jihwan")], [self.face("jihwan")], [], [self.face("jihwan")]]
        self.assertEqual("jihwan", self.make(frames).get_face(timeout=2))
        frames = [[self.face("jihwan")], [self.face("Unknown")], [self.face("jihwan")], [self.face("jihwan")]]
        self.assertEqual("jihwan", self.make(frames).get_face(timeout=2))

    def test_slow_frames_still_reach_a_decision(self):
        vision = self.make([[self.face("jihwan")]] * 3)
        clock = iter([0., 0., 4., 8., 12., 16., 20.])  # 4 s per frame (busy PC): wider than the 2.5 s window
        with patch.object(vm.time, "monotonic", lambda: next(clock)):
            self.assertEqual("jihwan", vision.get_face(timeout=30))

    def test_two_different_registered_people_alternating_are_never_accepted(self):
        frames = [[self.face("jihwan")], [self.face("soeun")]] * 100
        vision = self.make(frames)
        with self.assertRaises(vm.LabVisionTimeout):
            vision.get_face(timeout=.2)

    def test_a_steady_unregistered_face_is_reported_as_unknown(self):
        self.assertEqual("Unknown", self.make([[self.face("Unknown")]] * 3).get_face(timeout=2))

    def test_the_timeout_says_why_the_frames_were_rejected(self):
        vision = self.make([[self.face("jihwan", score=0.4)], [self.face("jihwan", width=30)], []])
        with self.assertRaises(vm.LabVisionTimeout) as caught:
            vision.get_face(timeout=.2)
        text = str(caught.exception)
        self.assertIn("frames", text)
        self.assertIn("no face", text)
        self.assertIn("face too small or low score", text)
        self.assertIn("best detector score 0.90", text)

    def test_closest_central_face_stays_selected_when_a_bystander_moves_closer(self):
        presenter = {**self.face("jihwan"), "bbox": [210, 100, 290, 200]}
        bystander = {**self.face("soeun"), "bbox": [325, 100, 405, 200]}
        vision = self.make([[presenter, bystander]] * 3)
        image = np.zeros((300, 500, 3), np.uint8)
        first = np.full(image.shape[:2], 600.)
        first[100:200, 325:405] = 1000.
        later = first.copy()
        later[100:200, 325:405] = 400.
        frames = iter([first, later, later])
        vision._read = lambda: (image, next(frames))
        self.assertEqual("jihwan", vision.get_face(timeout=2))

    def test_several_genuine_faces_in_view_are_not_decided(self):
        vision = self.make([[self.face("jihwan"), self.face("soeun")]])
        with self.assertRaises(vm.LabVisionTimeout) as caught:
            vision.get_face(timeout=.2)
        self.assertIn("2 faces", str(caught.exception))

    def test_tracked_face_resets_after_disappearing_so_real_user_can_be_confirmed(self):
        transient = {**self.face("Unknown"), "bbox": [160, 100, 240, 200]}
        presenter = {**self.face("jihwan"), "bbox": [270, 100, 350, 200]}
        vision = self.make([[transient], [presenter], [presenter], [presenter], [presenter], [presenter], [presenter]])
        image = np.zeros((300, 500, 3), np.uint8)
        depth = np.full(image.shape[:2], 600.)
        vision._read = lambda: (image, depth)
        self.assertEqual("jihwan", vision.get_face(timeout=2))


class BadgeWithoutColorFinderTests(unittest.TestCase):
    """Badge recognition uses only the trained card model; the red/green color finder is gone."""

    def make(self, *hits, any_card_as=None):
        vision = bare_vision(preview=False)
        vision._lock = threading.RLock()
        vision._closed = False
        vision._card_model, vision._imgsz, vision._device = object(), 640, None
        vision._any_card_as = any_card_as
        vision._read = lambda: (np.zeros((48, 64, 3), np.uint8), None)
        frames = iter(hits)
        # separate cards sit at separate places (overlapping boxes would count as one physical card)
        card = lambda index, label: {"label": label, "conf": .9, "box": [10 * index, 0, 10 * index + 5, 5],
                                     "mask": np.zeros((4, 4), np.uint8)}
        return vision, patch.object(vm, "_predict", side_effect=lambda *a, **k: [
            card(index, x) for index, x in enumerate(next(frames))])

    def test_the_card_tilt_preview_runs_with_the_yolo_finder_and_shows_the_live_frame(self):
        vision, predict = self.make(*[["jihwan_card"]] * 100000)
        vision._preview_enabled = True
        vision._vision.detection_from_mask = lambda *a, **k: None
        vision._preview = Mock()
        vision._detection_lines = lambda detections: []
        with predict:
            vision.show_card_preview(.05, "Tilt the card toward the robot")
        vision._preview.assert_called()

    def test_the_viewer_class_has_no_color_finder_left(self):
        self.assertFalse(hasattr(vm.LabVision, "_pose_finder_for"))
        self.assertNotIn("import model_detectors", Path(vm.__file__).read_text())

    def test_strict_badge_needs_exactly_one_card_of_the_trained_class_three_frames_in_a_row(self):
        vision, predict = self.make(["soeun_card"] * 1, ["soeun_card"], ["soeun_card"])
        with predict:
            self.assertEqual("soeun_card", vision.get_badge(timeout=2))

    def test_strict_badge_rejects_two_cards(self):
        vision, predict = self.make(*[["soeun_card", "hojin_card"]] * 100000)
        with predict, self.assertRaises(vm.LabVisionTimeout):
            vision.get_badge(timeout=.2)

    def test_any_card_test_mode_reports_the_requested_owner_for_whatever_card_the_model_sees(self):
        vision, predict = self.make(["hojin_card"], ["seungmuk_card"], ["hojin_card"], any_card_as="jihwan_card")
        with predict:
            self.assertEqual("jihwan_card", vision.get_badge(timeout=2))


class ViewerThreadTests(unittest.TestCase):
    def test_the_viewer_keeps_showing_frames_until_stopped_and_closes_its_window(self):
        vision = bare_vision()
        shown = []
        with (patch.object(vm.cv2, "namedWindow") as named, patch.object(vm.cv2, "waitKey", return_value=-1),
              patch.object(vm.cv2, "imshow", side_effect=lambda title, frame: shown.append(title)),
              patch.object(vm.cv2, "destroyWindow") as destroyed):
            vision.start_viewer()
            time.sleep(0.4)
            vision.stop_viewer()
        named.assert_called_once()
        self.assertGreater(len(shown), 3)
        self.assertEqual({vm.VIEWER_WINDOW}, set(shown))
        destroyed.assert_called_with(vm.VIEWER_WINDOW)
        self.assertIsNone(vision._viewer_thread)

    def test_q_does_not_close_the_viewer(self):
        vision = bare_vision()
        with (patch.object(vm.cv2, "namedWindow"), patch.object(vm.cv2, "waitKey", return_value=ord("q")),
              patch.object(vm.cv2, "imshow"), patch.object(vm.cv2, "destroyWindow")):
            vision.start_viewer()
            time.sleep(0.3)
            self.assertTrue(vision._viewer_thread.is_alive())
            vision.stop_viewer()


if __name__ == "__main__":
    unittest.main()
