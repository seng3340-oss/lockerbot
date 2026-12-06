"""실제 run()의 출근/복귀 분기와 부분 보류 안내 연결. 모든 장비/저장소는 모의 객체."""
from contextlib import ExitStack
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
import lab_entry as lab
import lab_tray_vision
from lab_tray_types import TrayResult


class EntryIntegrationTests(unittest.TestCase):
    def run_entry(self, intent, result, *, enabled=True, normal_observation=None):
        teaching = {
            "tray_corner_a": {"tcp": [0., 0., 0.]}, "tray_corner_b": {"tcp": [300., 300., 0.]},
            "tray_pick_axis": {"tcp": [0., 0., 0., 0., 180., 0.]},
            "card_drop_above": {"tcp": [0., 0., 180., 0., 180., 0.]},
            "card_drop_release": {"tcp": [0., 0., 100., 0., 180., 0.]},
        }
        robot, motion, vision, dialog, storage = Mock(), Mock(), Mock(), Mock(), Mock()
        robot.request.return_value.info = "grip"
        robot.tcp.return_value = ([0., 0., 300., 0., 180., 0.], 0)
        robot.flange.return_value = [0., 0., 50., 0., 180., 0.]
        dialog.ask_task.return_value = intent
        dialog.ask_yes_no.return_value = True
        vision.get_badge.return_value = "jihwan_card"
        args = SimpleNamespace(
            teaching=None, poses=None, calibration=None, card_drop_top=True, drawer_plan=False,
            card_weights=None, item_weights=None, accept_any_card=False, no_preview=True,
            prefix="/fake", card_view_dx=0., card_view_tilt=0., model_layout=False,
            drawer_io="controller", card_reach_mm=25., card_entry="movej", no_soft_grip=False,
            no_wall_push=True, card_holder_view=False, no_card_follow=False, db=None,
            contact_z=-10., level=2, space_file=Path("/missing"), tray_overlap=enabled,
        )
        fake_track = SimpleNamespace(angular_error=lambda *_: 0., load_calibration=lambda _: np.eye(4))
        fake_v4 = SimpleNamespace(stop_if_needed=Mock())
        fake_v5 = SimpleNamespace(HandoverRobot=Mock(return_value=robot), prepare_handover=Mock(),
                                  load_views=lambda _: {"waiting": [0.] * 6, "greeting": [0.] * 6, "card_view": [0.] * 6})
        # 기존 검증 자료형/사용자 인증 로직은 실제 코드를 사용한다.
        sys.path[:0] = [str(lab.ROOT / "return_selection_dev")]
        with ExitStack() as stack:
            stack.enter_context(patch.dict(sys.modules, {"track_card": fake_track, "track_card_v4": fake_v4, "track_card_v5": fake_v5}))
            stack.enter_context(patch.object(lab, "DIALOG", dialog))
            stack.enter_context(patch.object(lab, "load_teaching", return_value=teaching))
            stack.enter_context(patch.object(lab, "face_settings", return_value={}))
            stack.enter_context(patch("lab_entry_vision.LabVision", return_value=vision))
            stack.enter_context(patch("lab_tray_vision.TrayVision", return_value=vision))
            stack.enter_context(patch.object(lab, "LabMotion", return_value=motion))
            stack.enter_context(patch.object(lab, "wait_for_registered_face", return_value="jihwan"))
            stack.enter_context(patch.object(lab, "open_storage", return_value=storage))
            stack.enter_context(patch.object(lab, "record_store"))
            scan = stack.enter_context(patch.object(lab, "scan_with_retries", return_value=[]))
            announce = stack.enter_context(patch.object(lab, "announce"))
            flow = stack.enter_context(patch("lab_tray_flow.store_tray", return_value=result))
            if normal_observation is not None:
                def run_normal(*args, **kwargs):
                    args[6](normal_observation, Mock())
                    return result
                flow.side_effect = run_normal
            lab.run(args)
            if normal_observation is not None:
                scan.assert_not_called()  # 공통 스캔 뒤 기존 수납 어댑터가 다시 스캔하면 안 된다.
        return storage, motion, vision, robot, announce, flow

    def test_partial_storage_records_attendance_and_announces_hold_for_both_tasks(self):
        for intent, task in (("CHECK_IN", "CHECK_IN"), ("RESUME", "RETURN")):
            with self.subTest(intent=intent):
                result = TrayResult(("lip_balm",), ("car_key",), False, "재배치 대기 종료")
                storage, motion, vision, robot, announce, flow = self.run_entry(intent, result)
                self.assertEqual(("jihwan", task), storage.record_attendance.call_args.args)
                self.assertIn("근태는 기록", announce.call_args.args[0])
                self.assertIn("car_key", announce.call_args.args[0])
                self.assertNotIn("모두 마쳤", announce.call_args.args[0])
                self.assertEqual(intent == "CHECK_IN", motion.store_badge.called)
                flow.assert_called_once()
                vision.close.assert_called_once()
                robot.close.assert_called_once()

    def test_disabled_feature_uses_original_storage(self):
        storage, motion, _, _, announce, flow = self.run_entry("RESUME", None, enabled=False)
        flow.assert_not_called()
        motion.store_items.assert_called_once()
        self.assertIn("모두 마쳤", announce.call_args.args[0])

    def test_completed_feature_announces_completion(self):
        _, _, _, _, announce, _ = self.run_entry("RESUME", TrayResult(("car_key",), (), True))
        self.assertIn("모두 마쳤", announce.call_args.args[0])

    def test_normal_branch_passes_common_scan_result_unchanged_to_original_storage(self):
        detections = [SimpleNamespace(label="car_key", xyz=(150., 150., 17.))]
        observation = SimpleNamespace(scan_detections=detections, scan_error="")
        _, motion, _, _, _, _ = self.run_entry(
            "RESUME", TrayResult(("car_key",), (), True), normal_observation=observation)
        motion.store_items.assert_called_once()
        self.assertIs(detections, motion.store_items.call_args.args[0])


if __name__ == "__main__":
    unittest.main()
