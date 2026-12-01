"""실장비 없이 모델 결과 → 카드 끝점 → 로봇 좌표 경계를 검증."""
from unittest.mock import Mock
import time

import numpy as np
import pytest

from lockerbot_perception import adapters, core, track_card_v5
from lockerbot_perception.handover_perception import BadgePerception
from lockerbot_perception.vendor.card_motion.track_card_v2 import PathRejected
from lockerbot_perception.vendor import card_seg


INTR = card_seg.Intrinsics(1000., 1000., 320., 240.)


def info(name="hojin_card", **changes):
    c = card_seg.CardInfo(
        conf=.9, box_xyxy=[234., 186., 406., 294.], center_px=[320., 240.],
        angle_deg=0., size_px=[172., 108.],
        rect_pts=[[234., 186.], [406., 186.], [406., 294.], [234., 294.]],
        area_px=172 * 108, depth_m=.5, xyz_m=[0., 0., .5], size_m=[.086, .054],
        normal=[0., 0., -1.], tilt_deg=0., valid_depth_ratio=1.,
        extra={"name": name, "merged_from": 1},
    )
    for key, value in changes.items():
        setattr(c, key, value)
    return c


def setup_perception(sequence):
    frame = adapters.Frame(np.zeros((480, 640, 3), np.uint8),
                           np.full((480, 640), .5, np.float32), INTR, time.time())
    camera = Mock()
    camera.stream.side_effect = lambda: iter([frame] * len(sequence))
    detector = Mock()
    detector.names = {0: "hojin_card", 1: "soeun_card"}
    detector.detect.side_effect = sequence
    return BadgePerception(camera, detector), detector


def test_plane_geometry_preserves_units_and_short_edge_midpoints():
    g = core.badge_edge_geometry(info(), INTR)
    np.testing.assert_allclose(g["center_m"], [0., 0., .5])
    ends = g["short_edge_midpoints_m"]
    np.testing.assert_allclose(np.sort(ends[:, 0]), [-.043, .043])
    np.testing.assert_allclose(ends[:, 1:], [[0., .5], [0., .5]])
    assert np.linalg.norm(g["long_axis"]) == pytest.approx(1.)


def test_tilted_card_corners_follow_fitted_plane_and_reproject_to_image():
    c = info(normal=[0., .5, -np.sqrt(3) / 2])
    c.extra["plane_center_m"] = [.01, .02, .5]
    g = core.badge_edge_geometry(c, INTR)
    residual = (g["corners_m"] - c.extra["plane_center_m"]) @ g["normal"]
    np.testing.assert_allclose(residual, 0., atol=1e-12)
    corners = g["corners_m"]
    projected = np.column_stack((INTR.fx * corners[:, 0] / corners[:, 2] + INTR.ppx,
                                 INTR.fy * corners[:, 1] / corners[:, 2] + INTR.ppy))
    np.testing.assert_allclose(projected, c.rect_pts)
    assert np.ptp(corners[:, 2]) > .02


@pytest.mark.parametrize("changes", [
    {"xyz_m": None}, {"normal": [0., 0., 0.]}, {"rect_pts": [[0., 0.]]},
    {"xyz_m": [0., 0., -.5]}, {"normal": [float("nan"), 0., 1.]},
])
def test_invalid_edge_geometry_is_rejected(changes):
    with pytest.raises(ValueError):
        core.badge_edge_geometry(info(**changes), INTR)


def test_yolo_class_names_replace_color_labels_after_three_confirmations():
    p, detector = setup_perception([[info("soeun_card")]] * 3)
    name, overlay = p.recognize(Mock())
    assert name == "soeun_card"
    assert detector.detect.call_count == 3
    assert overlay.shape == (480, 640, 3)


def test_multiple_cards_reset_confirmation_instead_of_selecting_one():
    p, detector = setup_perception(
        [[info()], [info(), info("soeun_card")], [info()], [info()], [info()]],
    )
    assert p.recognize(Mock())[0] == "hojin_card"
    assert detector.detect.call_count == 5


def test_grasp_uses_shared_badge_rules_and_converts_meters_to_mm():
    p, _ = setup_perception([[info()]] * 3)
    g = p.acquire_grasp("hojin_card", Mock())
    np.testing.assert_allclose(g["center_mm"], [0., 0., 500.])
    assert np.max(np.abs(g["corners_mm"][:, 0])) == pytest.approx(43.)


def test_wrong_card_is_not_used_after_observation_pose_changes():
    p, _ = setup_perception([[info("soeun_card")]] * 5)
    with pytest.raises(RuntimeError, match="집기점 관측 실패"):
        p.acquire_grasp("hojin_card", Mock())


@pytest.mark.parametrize("changes", [
    {"xyz_m": None, "depth_m": None}, {"tilt_deg": 50.},
    {"valid_depth_ratio": .1}, {"size_m": [.2, .1]}, {"area_px": 6000},
])
def test_unreliable_badge_pose_is_rejected_before_motion(changes):
    p, _ = setup_perception([[info(**changes)]] * 3)
    with pytest.raises(RuntimeError, match="집기점 관측 실패"):
        p.acquire_grasp("hojin_card", Mock())


def test_camera_edge_is_transformed_once_to_robot_mm_and_points_inward():
    p, _ = setup_perception([[info()]] * 3)
    robot = Mock()
    robot.flange.side_effect = [[0.] * 6, [0.] * 6]
    calibration = np.eye(4)
    calibration[:3, 3] = [100., 200., 300.]
    view = [50., 200., 800., 0., 0., 0.]
    target = track_card_v5.read_model_target(p, "hojin_card", robot, calibration, view, Mock())
    np.testing.assert_allclose(target.edge, [57., 200., 800.])
    np.testing.assert_allclose(target.inward, [1., 0., 0.])
    assert target.camera_depth_mm == pytest.approx(500.)
    assert target.label == "hojin_card"


def test_robot_movement_during_capture_invalidates_target():
    p, _ = setup_perception([[info()]] * 3)
    robot = Mock()
    robot.flange.side_effect = [[0.] * 6, [2., 0., 0., 0., 0., 0.]]
    with pytest.raises(PathRejected, match="관측 중 로봇이 움직여"):
        track_card_v5.read_model_target(p, "hojin_card", robot, np.eye(4), [0.] * 6, Mock())
    robot.gripper.assert_not_called()


def test_full_handover_orders_perception_before_motion(monkeypatch):
    robot, perception, render = Mock(), Mock(), Mock()
    poses = {key: [float(i)] * 6 for i, key in enumerate(track_card_v5.VIEW_KEYS)}
    timeline = Mock()
    perception.recognize = timeline.recognize
    perception.recognize.return_value = "hojin_card", None
    perception.overlay = None
    target = Mock()
    target.edge = np.array([120., 0., 0.])
    target.inward = np.array([1., 0., 0.])
    target.normal = np.array([0., 1., 0.])
    target.camera_depth_mm = 500.
    for name, replacement in [("countdown", timeline.wait), ("move_view", timeline.move),
                              ("read_model_target", timeline.observe),
                              ("execute_card_grasp", timeline.execute)]:
        monkeypatch.setattr(track_card_v5, name, replacement)
    timeline.observe.return_value = target
    track_card_v5.handover(robot, poses, perception, np.eye(4), render)
    assert [call[0] for call in timeline.mock_calls] == [
        "wait", "move", "recognize", "move", "wait", "observe", "execute",
    ]
