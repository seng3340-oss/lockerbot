"""실물 실행 진입점의 연결/중단 처리 검증. 이 시험 자체는 장비를 구동하지 않는다."""
from contextlib import ExitStack
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
import lab_entry as lab
import lab_tray_test as entry
from lab_tray_types import TrayResult, TrayUncertain


def teaching():
    return {
        "tray_scan": {"tcp": [0., 0., 300., 0., 180., 0.], "joints": [0.] * 6},
        "tray_pick_axis": {"tcp": [0., 0., 0., 0., 180., 0.]},
        "tray_corner_a": {"tcp": [0., 0., 0., 0., 180., 0.]},
        "tray_corner_b": {"tcp": [300., 300., 0., 0., 180., 0.]},
    }


class HardwareEntryTests(unittest.TestCase):
    def test_explicit_execute_required_before_device_access(self):
        with patch.object(entry, "run") as run, patch("sys.stderr"):
            with self.assertRaises(SystemExit) as error:
                entry.main(["--drawer-io", "controller"])
        self.assertEqual(error.exception.code, 2)
        run.assert_not_called()

    def test_invalid_teaching_is_rejected(self):
        points = teaching()
        points["tray_scan"]["joints"][0] = float("nan")
        with self.assertRaises(ValueError):
            entry.validate_teaching(points)

    def run_hardware_entry(self, *, failure=None, camera_failure=False):
        """실제 run()을 호출하되 물리 입출력만 모의 객체로 대체한다."""
        import lab_drawer_space as space
        import lab_entry_vision
        import lab_tray_vision
        import lab_tray_flow
        import lab_tray_grasp
        import lab_tray_motion

        robot, vision, dialog, motion, executor = (Mock() for _ in range(5))
        prepare, stop = Mock(), Mock()
        poses = {"waiting": [0.] * 6, "card_view": [0.] * 6}
        result = TrayResult(("car_key",), (), True, "")
        with tempfile.TemporaryDirectory() as directory, ExitStack() as stack:
            args = entry.parser().parse_args([
                "--execute", "--drawer-io", "controller", "--model-layout",
                "--card-view-dx", "0", "--card-view-tilt", "0",
                "--typed-input", "--no-voice", "--log-dir", directory])
            stack.enter_context(patch.dict(sys.modules, {
                "track_card": SimpleNamespace(load_calibration=lambda _: np.eye(4)),
                "track_card_v4": SimpleNamespace(stop_if_needed=stop),
                "track_card_v5": SimpleNamespace(load_views=lambda _: poses, prepare_handover=prepare),
            }))
            stack.enter_context(patch.object(lab, "open_robot", return_value=robot))
            stack.enter_context(patch.object(lab, "new_dialog", return_value=dialog))
            stack.enter_context(patch.object(lab, "model_teaching", return_value=teaching()))
            stack.enter_context(patch.object(lab, "LabMotion", return_value=motion))
            stack.enter_context(patch.object(space, "load_space", return_value={1: {}, 2: {}}))
            camera = stack.enter_context(patch.object(lab_tray_vision, "TrayVision", return_value=vision))
            if camera_failure:
                camera.side_effect = RuntimeError("camera unavailable")
            stack.enter_context(patch.object(lab_tray_grasp, "RG2Geometry"))
            def create_executor(*positional, **kwargs):
                executor.record = positional[5]
                return executor

            stack.enter_context(patch.object(lab_tray_motion, "TrayMotion", side_effect=create_executor))

            def store(*positional, **kwargs):
                # 운영 DB 대신 실제 진입점에서 주입한 시험 기록 콜백을 사용한다.
                executor.record("car_key", "BELONGING", "drawer:main:level:2")
                return result

            flow = stack.enter_context(patch.object(lab_tray_flow, "store_tray", side_effect=failure or store))
            if failure or camera_failure:
                with self.assertRaises(type(failure) if failure else RuntimeError):
                    entry.run(args)
            else:
                self.assertEqual(entry.run(args), result)
            events = [json.loads(line) for line in next(Path(directory).glob("*/events.jsonl")).read_text().splitlines()]
        return SimpleNamespace(robot=robot, vision=vision, dialog=dialog, prepare=prepare,
                               stop=stop, camera=camera, flow=flow, events=events)

    def test_real_entry_calls_shared_flow_and_closes_connections(self):
        state = self.run_hardware_entry()
        state.camera.assert_called_once_with(None, None, lab.ITEM_WEIGHTS, load_face=False,
                                             load_card=False, preview=True)
        state.prepare.assert_called_once()
        state.flow.assert_called_once()
        state.stop.assert_not_called()
        state.vision.close.assert_called_once()
        state.dialog.close.assert_called_once()
        state.robot.close.assert_called_once()
        self.assertEqual(state.events[-1]["event"], "finished")
        self.assertTrue(state.events[-1]["complete"])
        self.assertEqual(state.events[1]["event"], "stored")

    def test_tray_camera_does_not_load_face_or_card_models(self):
        from lab_tray_vision import TrayVision as LabVision
        fake_source = Mock()
        with ExitStack() as stack:
            stack.enter_context(patch.object(LabVision, "_import_tracker", lambda self: setattr(
                self, "_vision", SimpleNamespace(RealSenseSource=Mock(return_value=fake_source)))))
            face = stack.enter_context(patch.object(LabVision, "_load_face"))
            card = stack.enter_context(patch("lab_entry_vision.LabVision._load_card_model"))
            stack.enter_context(patch.object(LabVision, "_load_yolo", return_value=Mock()))
            vision = LabVision(None, None, lab.ITEM_WEIGHTS, load_face=False, load_card=False)
            vision.close()
        face.assert_not_called()
        card.assert_not_called()

    def test_motion_failure_uses_existing_stop_and_releases_connections(self):
        state = self.run_hardware_entry(failure=RuntimeError("motion failed"))
        state.stop.assert_called_once_with(state.robot)
        state.robot.gripper.assert_not_called()
        state.vision.close.assert_called_once()
        state.robot.close.assert_called_once()
        self.assertEqual(state.events[-1]["event"], "aborted")

    def test_keyboard_interrupt_uses_existing_stop(self):
        state = self.run_hardware_entry(failure=KeyboardInterrupt())
        state.stop.assert_called_once_with(state.robot)
        state.robot.close.assert_called_once()

    def test_camera_failure_prevents_preparation_motion(self):
        state = self.run_hardware_entry(camera_failure=True)
        state.prepare.assert_not_called()
        state.flow.assert_not_called()
        state.robot.close.assert_called_once()

    def test_clear_tray_reuses_original_planned_storage(self):
        motion, vision, robot, record = (Mock() for _ in range(4))
        detected = SimpleNamespace(label="car_key", xyz=[50., 50., 17.])
        original_detections = [detected]
        observed = SimpleNamespace(scan_detections=original_detections, scan_error="")
        with patch.object(lab, "scan_with_retries", side_effect=AssertionError("duplicate scan")):
            entry.normal_store(motion, vision, robot, None, teaching(), {}, (2, 1), -10., observed, record)
        motion.store_items_planned.assert_called_once_with(
            [detected], (2, 1), {}, vision, None, -10., record)
        self.assertIs(original_detections, motion.store_items_planned.call_args.args[0])

    def test_original_scan_error_does_not_start_storage_or_rescan(self):
        motion, vision, robot, record = (Mock() for _ in range(4))
        # 이전 두 번째 관측/5 mm 비교 시험은 공통 단일 스캔 요구에 따라 이 시험으로 대체.
        observed = SimpleNamespace(scan_detections=None, scan_error="original scan rejected")
        with patch.object(lab, "scan_with_retries", side_effect=AssertionError("duplicate scan")):
            with self.assertRaisesRegex(TrayUncertain, "original scan rejected"):
                entry.normal_store(motion, vision, robot, None, teaching(), {}, (2, 1), -10., observed, record)
        motion.store_items_planned.assert_not_called()


if __name__ == "__main__":
    unittest.main()
