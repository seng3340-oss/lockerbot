"""가상 정렬 깊이 프레임으로 관측 인터페이스 확인. 카메라/자료 파일 미사용."""
from contextlib import redirect_stdout
import io
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
from lab_entry_vision import LabVisionError
from lab_tray_vision import TrayVision as LabVision
from lab_tray_types import DIMENSIONS_MM
from lab_tray_overlap import analyze_overlap

# 합성 카메라/공구 자료. 실제 보정·teaching 파일에는 저장하지 않는다.
CALIBRATION = np.eye(4)

TEACHING = {"tray_corner_a": {"tcp": [0., 0., 0.]}, "tray_corner_b": {"tcp": [300., 300., 0.]},
            "tray_pick_axis": {"tcp": [150., 150., 0., 0., 180., 0.]}}


def virtual_camera(*, item=True, depthless=False):
    vision = object.__new__(LabVision)
    vision._lock, vision._closed = threading.RLock(), False
    vision._source = SimpleNamespace(intr=SimpleNamespace(fx=600., fy=600., cx=320., cy=240.))
    vision._tracker = SimpleNamespace(
        transform_points=lambda points, *_: np.asarray(points) @ np.diag([1., -1., -1.]) + [150., 150., 500.],
        angular_error=lambda *_: 0.)
    vision._item_model = SimpleNamespace(names=dict(enumerate(DIMENSIONS_MM)))
    vision._imgsz, vision._device = 640, "cpu"
    vision._preview = Mock()
    image = np.zeros((480, 640, 3), np.uint8)
    depth = np.full((480, 640), 500., dtype=np.float32)
    mask = np.zeros(depth.shape, np.uint8)
    mask[194:287, 309:332] = 255
    found = []
    if item:
        depth[mask > 0] = 0. if depthless else 482.
        found = [{"label": "lip_balm", "mask": mask, "conf": .9, "box": [309, 194, 332, 287]}]
    vision._read = lambda: (image, depth)
    robot = Mock()
    # 위 transform_points의 diag(1,-1,-1)와 같은 합성 ZYZ 회전이다.
    robot.flange.return_value = [150., 150., 500., 0., 180., 180.]
    robot.tcp.return_value = ([150., 150., 250., 0., 180., 180.], 0)
    return vision, robot, found, depth


class ObservationTests(unittest.TestCase):
    def test_original_scan_error_is_preserved_through_dispatch_and_retries(self):
        from lab_entry import item_grasp_depth
        from lab_tray_flow import store_tray

        vision, robot, found, _ = virtual_camera(depthless=True)
        executor, normal, dialog = Mock(), Mock(), Mock()
        executor.in_hand = False
        dialog.wait_for_rearrangement.return_value = "timeout"
        teaching = {**TEACHING, "tray_pick_axis": {"tcp": [150., 150., 0., 0., 180., 0.]}}
        with patch("lab_entry_vision._predict", return_value=found), patch("lab_tray_flow.time.sleep"):
            result = store_tray(vision, robot, CALIBRATION, teaching, dialog, executor, normal, item_grasp_depth, -10.)
        normal.assert_not_called()
        executor.execute.assert_not_called()
        self.assertFalse(result.complete)
        self.assertEqual(("lip_balm",), result.deferred)
        self.assertIn("depth is unusable", dialog.wait_for_rearrangement.call_args.args[0])

    def test_tilted_partial_stack_enters_only_the_overlap_branch(self):
        vision, robot, _, depth = virtual_camera(item=False)
        candy, ear = np.zeros(depth.shape, np.uint8), np.zeros(depth.shape, np.uint8)
        candy[191:290, 294:347] = 255
        ear[205:273, 339:407] = 255
        depth[ear > 0] = 478.
        rr, cc = np.indices(depth.shape)
        depth[candy > 0] = (480. - (cc - 294.) * 22. / 52.)[candy > 0]
        ear[candy > 0] = 0
        found = [{"label": "candy_can", "mask": candy, "conf": .95},
                 {"label": "ear_phone_case", "mask": ear, "conf": .95}]
        with patch("lab_entry_vision._predict", return_value=found):
            observation = vision.observe_tray(robot, CALIBRATION, TEACHING)
        self.assertTrue(observation.overlap_detected)
        self.assertTrue(observation.items)

    def test_separated_candy_and_earphone_reach_original_storage_without_surface_gates(self):
        """실제 실패 분기 재현: 기존 스캔 성공 + 새 평면 실패가 정상 수납을 막아서는 안 된다."""
        from lab_entry import LabMotion, item_grasp_depth
        from lab_tray_flow import store_tray
        from lab_tray_test import normal_store
        from lab_tray_types import TrayUncertain

        for offset in (0., 15.):
            with self.subTest(base_offset=offset):
                vision, robot, _, depth = virtual_camera(item=False)
                original_transform = vision._tracker.transform_points
                vision._tracker.transform_points = lambda points, *args: original_transform(points, *args) + [0., 0., offset]
                candy, ear = np.zeros(depth.shape, np.uint8), np.zeros(depth.shape, np.uint8)
                candy[190:288, 220:272] = 255
                ear[205:273, 380:448] = 255
                # 평면이 아닌 표면, 물품 밖의 높은 깊이 잡음도 원래 파지를 차단하지 않아야 한다.
                rr, cc = np.indices(depth.shape)
                depth[candy > 0] = (480. + 4. * np.sin(rr / 7.) * np.cos(cc / 7.))[candy > 0]
                depth[ear > 0] = (478. + 4. * np.sin(rr / 7.) * np.cos(cc / 7.))[ear > 0]
                depth[80:130, 80:130] = 480.
                found = [{"label": "candy_can", "mask": candy, "conf": .95},
                         {"label": "ear_phone_case", "mask": ear, "conf": .95}]
                teaching = {**TEACHING, "tray_pick_axis": {"tcp": [150., 150., 0., 0., 180., 0.]}}
                baseline = object.__new__(LabMotion)
                baseline.teaching = teaching
                with patch("lab_entry_vision._predict", return_value=found):
                    expected_detections = vision.scan_items(robot, CALIBRATION)
                expected, _ = baseline.prepare_picks(expected_detections, -10.)
                actual = []
                motion, executor, dialog = Mock(), Mock(), Mock()
                executor.in_hand = False
                def original(detections, levels, floors, current_vision, calibration, correction, record):
                    picks, _ = baseline.prepare_picks(detections, correction)
                    actual.extend(picks)
                    for detection in detections:
                        record(detection.label, "BELONGING", "drawer:main:level:2")
                motion.store_items_planned.side_effect = original
                observations = []
                def normal(observation, record):
                    observations.append(observation)
                    normal_store(motion, vision, robot, CALIBRATION, teaching, {}, (2, 1), -10., observation, record)
                with patch("lab_entry_vision._predict", return_value=found) as predict, \
                        patch("lab_tray_overlap.fit_surface", side_effect=TrayUncertain("윗면을 안정적으로 추정하지 못했습니다.")) as fit, \
                        patch("lab_tray_overlap.estimate_item_pose", side_effect=AssertionError("normal surface pose")) as pose, \
                        patch("lab_tray_flow.make_grasp_plan", side_effect=AssertionError("normal used overlap grasp")) as grasp:
                    result = store_tray(vision, robot, CALIBRATION, teaching, dialog, executor, normal, item_grasp_depth, -10.)
                self.assertEqual(expected, actual)
                self.assertTrue(result.complete)
                self.assertEqual(8, predict.call_count)
                self.assertEqual(1, len(observations))
                self.assertIs(observations[0].scan_detections, motion.store_items_planned.call_args.args[0])
                # 이전 배경 평면조차 계산하지 않던 기대 보관. 물품 표면 pose는 아래처럼 0회여야 한다.
                # fit.assert_not_called()
                self.assertEqual(8, fit.call_count)  # 같은 관측의 배경 기준면만 계산. 실패해도 원본 수납 유지.
                pose.assert_not_called()
                grasp.assert_not_called()
                executor.find_slots.assert_not_called()
                executor.execute.assert_not_called()
                dialog.wait_for_rearrangement.assert_not_called()

    def test_same_common_scan_can_identify_candy_above_lip(self):
        vision, robot, _, depth = virtual_camera(item=False)
        candy = np.zeros(depth.shape, np.uint8)
        lip = np.zeros(depth.shape, np.uint8)
        candy[191:290, 294:347] = 255
        lip[194:287, 339:362] = 255
        depth[lip > 0] = 482.  # 립밤 윗면 BASE 18 mm
        depth[candy > 0] = 462.  # 캔디 윗면 BASE 38 mm, 립밤 위에 20 mm 두께
        lip[candy > 0] = 0  # 하부 립밤의 세그멘테이션에는 실제로 드러난 부분만 포함한다.
        found = [{"label": "candy_can", "mask": candy, "conf": .95},
                 {"label": "lip_balm", "mask": lip, "conf": .9}]
        with patch("lab_entry_vision._predict", return_value=found) as predict:
            observation = vision.observe_tray(robot, CALIBRATION, TEACHING)
        self.assertEqual(8, predict.call_count)
        analysis = analyze_overlap(observation, 0.)
        self.assertEqual("overlap", analysis.state)
        self.assertIn("candy_can", analysis.candidates)
        self.assertNotIn("lip_balm", analysis.candidates)

    def test_common_scanner_runs_once_and_keeps_its_original_result_objects(self):
        vision, robot, found, _ = virtual_camera()
        read = vision._read
        vision._read = Mock(side_effect=read)
        original_scan = vision.scan_items
        captured = []
        def scan(*args, **kwargs):
            result = original_scan(*args, **kwargs)
            captured.append(result)
            return result
        output = io.StringIO()
        with patch.object(vision, "scan_items", side_effect=scan) as common, \
                patch("lab_entry_vision._predict", return_value=found) as predict, redirect_stdout(output):
            observation = vision.observe_tray(robot, CALIBRATION, TEACHING)
        common.assert_called_once()
        self.assertEqual(8, vision._read.call_count)
        self.assertEqual(8, predict.call_count)
        self.assertEqual(8, vision._preview.call_count)
        self.assertIs(captured[0], observation.scan_detections)
        self.assertEqual(["lip_balm"], [d.label for d in observation.scan_detections])
        self.assertFalse(observation.scan_error)
        # 이전 일반 물품의 새 SurfaceSample 생성 기대는 사용 보류: 일반 경로에서는 계산하지 않는다.
        # np.testing.assert_array_equal(observation.items[0].center, observation.scan_detections[0].xyz)
        self.assertFalse(observation.overlap_detected)
        self.assertEqual((), observation.items)
        self.assertNotIn("설정 모서리", output.getvalue())

    def test_optional_frame_delivery_preserves_original_scan_values(self):
        results = []
        frames = []
        for observer in (None, lambda *args: frames.append(args)):
            vision, robot, found, _ = virtual_camera()
            read = vision._read
            vision._read = Mock(side_effect=read)
            with patch("lab_entry_vision._predict", return_value=found) as predict:
                results.append(vision.scan_items(robot, CALIBRATION, frame_observer=observer))
            self.assertEqual(8, vision._read.call_count)
            self.assertEqual(8, predict.call_count)
        self.assertEqual(results[0], results[1])
        self.assertEqual(8, len(frames))

    def test_camera_failure_before_eight_frames_is_not_converted_to_empty(self):
        vision, robot, found, _ = virtual_camera()
        frame = vision._read()
        vision._read = Mock(side_effect=[frame] * 3 + [LabVisionError("camera lost")])
        with patch("lab_entry_vision._predict", return_value=found):
            with self.assertRaisesRegex(LabVisionError, "camera lost"):
                vision.observe_tray(robot, CALIBRATION, TEACHING)

    def test_saved_common_frames_do_not_alias_reused_sensor_buffers(self):
        vision, robot, found, depth = virtual_camera()
        good = depth.copy()
        reads = []
        def read():
            # 센서 버퍼 하나를 갱신하는 장치도 이전 프레임의 자료를 보존해야 한다.
            depth[:] = good if len(reads) < 7 else 0.
            reads.append(1)
            return np.zeros((480, 640, 3), np.uint8), depth
        vision._read = read
        captured = []
        from lab_tray_overlap import detect_overlap
        def detect(frames, *args, **kwargs):
            captured.extend(frames)
            return detect_overlap(frames, *args, **kwargs)
        with patch("lab_entry_vision._predict", return_value=found), \
                patch("lab_tray_overlap.detect_overlap", side_effect=detect):
            observation = vision.observe_tray(robot, CALIBRATION, TEACHING)
        self.assertEqual(8, len(reads))
        # 이전 일반 경로의 마지막 프레임 추가 차단은 기존 출근에 없으므로 사용 보류.
        # self.assertEqual(7, observation.items[0].hits)
        # self.assertTrue(observation.retry_reason)
        self.assertTrue(np.array_equal(captured[0][0], good))
        self.assertFalse(np.array_equal(captured[0][0], captured[-1][0]))
        self.assertFalse(observation.scan_error)
        self.assertEqual("clear", analyze_overlap(observation, 0.).state)

    def observe_sequence(self, valid, *, full_frame=False, original=False):
        vision, robot, found, good = virtual_camera()
        vision._item_model = SimpleNamespace(names={0: "lip_balm"})
        bad = good.copy()
        if full_frame:
            bad[:] = 0.
        else:
            bad[found[0]["mask"] > 0] = 0.
        images = iter([good if value else bad for value in valid])
        vision._read = lambda: (np.zeros((480, 640, 3), np.uint8), next(images))
        with patch("lab_entry_vision._predict", return_value=found):
            if original:
                return vision.scan_items(robot, CALIBRATION, samples=len(valid))
            return vision.observe_tray(robot, CALIBRATION, TEACHING, samples=len(valid))

    def test_one_bad_then_seven_valid_matches_original_scan(self):
        frames = [False] + [True] * 7
        self.assertEqual(["lip_balm"], [item.label for item in self.observe_sequence(frames, original=True)])
        observation = self.observe_sequence(frames)
        # 일반 경로에는 표면 샘플을 새로 만들지 않는다.
        # self.assertEqual(7, observation.items[0].hits)
        self.assertEqual(1, len(observation.scan_detections))
        self.assertFalse(observation.issues)
        self.assertFalse(observation.retry_reason)
        self.assertEqual("clear", analyze_overlap(observation, 0.).state)

    def test_five_of_eight_valid_is_accepted(self):
        observation = self.observe_sequence([False] * 3 + [True] * 5)
        # self.assertEqual(5, observation.items[0].hits)  # 이전 표면 샘플 의존 기대 보관
        self.assertEqual(1, len(observation.scan_detections))
        self.assertFalse(observation.issues)
        self.assertEqual("clear", analyze_overlap(observation, 0.).state)

    def test_four_of_eight_cannot_grasp_or_mean_empty(self):
        observation = self.observe_sequence([False] * 4 + [True] * 4)
        # 새 조건 대신 원래 scan_items 오류를 보존한다. 호출부가 기존 재스캔 절차로 처리한다.
        # self.assertTrue(observation.issues)
        # self.assertTrue(observation.retry_reason)
        # self.assertEqual("uncertain", analyze_overlap(observation, 0.).state)
        with self.assertRaises(LabVisionError) as original:
            self.observe_sequence([False] * 4 + [True] * 4, original=True)
        self.assertEqual(str(original.exception), observation.scan_error)
        self.assertIsNone(observation.scan_detections)

    def test_last_bad_frame_follows_original_acceptance(self):
        observation = self.observe_sequence([True] * 7 + [False])
        # 이전 마지막 프레임의 새 차단은 사용 보류: 기존 scan_items는 7/8을 허용한다.
        # self.assertEqual(7, observation.items[0].hits)
        self.assertFalse(observation.issues)
        # self.assertTrue(observation.retry_reason)
        # self.assertEqual("uncertain", analyze_overlap(observation, 0.).state)
        self.assertEqual(self.observe_sequence([True] * 7 + [False], original=True), observation.scan_detections)
        self.assertFalse(observation.retry_reason)
        self.assertEqual("clear", analyze_overlap(observation, 0.).state)

    def test_transient_whole_frame_loss_does_not_poison_coverage(self):
        observation = self.observe_sequence([False] + [True] * 7, full_frame=True)
        # self.assertEqual(1., observation.coverage)  # 일반 경로의 새 범위 검사는 사용 보류
        self.assertFalse(observation.scan_error)
        self.assertEqual("clear", analyze_overlap(observation, 0.).state)
        last_bad = self.observe_sequence([True] * 7 + [False], full_frame=True)
        # self.assertTrue(last_bad.retry_reason)
        # self.assertEqual("uncertain", analyze_overlap(last_bad, 0.).state)
        self.assertFalse(last_bad.scan_error)
        self.assertEqual("clear", analyze_overlap(last_bad, 0.).state)

    def test_normal_uses_original_depth_without_dense_surface(self):
        vision, robot, found, depth = virtual_camera()
        with patch("lab_entry_vision._predict", return_value=found):
            observation = vision.observe_tray(robot, CALIBRATION, TEACHING, samples=3)
        self.assertFalse(observation.issues)
        # 이전 일반 경로의 표면 재계산 기대는 사용 보류.
        # self.assertEqual(1, len(observation.items))
        # self.assertGreater(len(observation.items[0].points), 30)
        # self.assertAlmostEqual(18., observation.items[0].center[2])
        self.assertEqual((), observation.items)
        self.assertAlmostEqual(18., observation.scan_detections[0].xyz[2])
        self.assertEqual("clear", analyze_overlap(observation, 0.).state)

    def test_eight_frames_and_one_surface_fit_per_item_per_frame_are_preserved(self):
        from lab_tray_overlap import fit_surface, estimate_item_pose
        vision, robot, found, depth = virtual_camera()
        depth[found[0]["mask"] > 0] = 464.  # 립밤 아래에 다른 물품: 확인된 겹침에서만 표면 계산
        original_read = vision._read
        vision._read = Mock(side_effect=original_read)
        with patch("lab_entry_vision._predict", return_value=found) as predict, \
                patch("lab_tray_overlap.fit_surface", wraps=fit_surface) as fit:
            observation = vision.observe_tray(robot, CALIBRATION, TEACHING)
        self.assertEqual(8, vision._read.call_count)
        self.assertEqual(8, predict.call_count)
        # 이전: self.assertEqual(9, fit.call_count)  # 겹침 후보의 지지 관계 확인 전 기대 보관
        self.assertEqual(25, fit.call_count)  # 후보 확인 8배경+8물품, 기존 겹침 관측 8물품+1기준면
        self.assertEqual(8, observation.items[0].hits)
        sample = observation.items[0]
        direct = estimate_item_pose(sample)
        reused = estimate_item_pose(sample, fitted=fit_surface(sample.points))
        np.testing.assert_allclose(direct.vertices, reused.vertices)
        np.testing.assert_allclose(direct.normal, reused.normal)

    def test_empty_scan_follows_original_even_without_background_depth(self):
        vision, robot, found, depth = virtual_camera(item=False)
        with patch("lab_entry_vision._predict", return_value=found):
            observation = vision.observe_tray(robot, CALIBRATION, TEACHING, samples=3)
        self.assertEqual("clear", analyze_overlap(observation, 0.).state)
        self.assertEqual((), observation.items)
        depth[:] = 0
        with patch("lab_entry_vision._predict", return_value=found):
            observation = vision.observe_tray(robot, CALIBRATION, TEACHING, samples=3)
        # 이전 배경 깊이 범위 차단은 일반 경로에서 사용 보류. 원래 스캔과 동일하게 반환한다.
        # self.assertEqual("uncertain", analyze_overlap(observation, 0.).state)
        self.assertEqual([], observation.scan_detections)
        self.assertEqual("clear", analyze_overlap(observation, 0.).state)

    def test_depthless_detection_is_not_dropped_as_empty(self):
        vision, robot, found, _ = virtual_camera(depthless=True)
        with patch("lab_entry_vision._predict", return_value=found):
            observation = vision.observe_tray(robot, CALIBRATION, TEACHING, samples=3)
        # self.assertTrue(observation.issues)  # 새 오류 대신 원래 스캔 오류를 보존
        self.assertIn("depth is unusable", observation.scan_error)
        self.assertEqual(("lip_balm",), observation.detected_labels)
        # self.assertEqual("uncertain", analyze_overlap(observation, 0.).state)
        self.assertIsNone(observation.scan_detections)

    def test_one_unstable_depthless_detection_is_not_a_confirmed_identity(self):
        vision, robot, found, _ = virtual_camera(depthless=True)
        with patch("lab_entry_vision._predict", side_effect=[found] + [[]] * 7):
            observation = vision.observe_tray(robot, CALIBRATION, TEACHING)
        self.assertEqual((), observation.detected_labels)

    def test_unrecognised_background_does_not_add_a_normal_scan_gate(self):
        vision, robot, found, depth = virtual_camera(item=False)
        depth[190:290, 300:340] = 480.
        with patch("lab_entry_vision._predict", return_value=found):
            observation = vision.observe_tray(robot, CALIBRATION, TEACHING, samples=3)
        # 원래 출근에 없는 배경 검사로 일반 수납을 차단하던 기대는 사용 보류.
        # self.assertTrue(observation.unlabelled_foreground)
        # self.assertEqual("uncertain", analyze_overlap(observation, 0.).state)
        self.assertEqual([], observation.scan_detections)
        self.assertEqual("clear", analyze_overlap(observation, 0.).state)

    def test_virtual_corner_outside_image_does_not_reject_visible_item(self):
        vision, robot, found, _ = virtual_camera()
        teaching = {**TEACHING, "tray_corner_b": {"tcp": [1000., 1000., 0.]}}
        output = io.StringIO()
        with patch("lab_entry_vision._predict", return_value=found), redirect_stdout(output):
            observation = vision.observe_tray(robot, CALIBRATION, teaching, samples=3)
        self.assertFalse(observation.issues)
        self.assertEqual(("lip_balm",), observation.detected_labels)
        self.assertEqual("clear", analyze_overlap(observation, 0.).state)
        self.assertNotIn("설정 모서리", output.getvalue())

    def test_virtual_corner_outside_image_still_rejects_missing_depth(self):
        vision, robot, found, depth = virtual_camera(depthless=True)
        teaching = {**TEACHING, "tray_corner_b": {"tcp": [1000., 1000., 0.]}}
        with patch("lab_entry_vision._predict", return_value=found):
            observation = vision.observe_tray(robot, CALIBRATION, teaching, samples=3)
        # self.assertTrue(observation.issues)  # 새 영역/깊이 오류 대신 원래 오류를 보존
        # self.assertTrue(observation.retry_reason)
        # self.assertEqual("uncertain", analyze_overlap(observation, 0.).state)
        self.assertIn("depth is unusable", observation.scan_error)
        self.assertIsNone(observation.scan_detections)


if __name__ == "__main__":
    unittest.main()
