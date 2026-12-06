"""Phase-2 unknown-object inspection tests: hand keypoint pinch-clutch, camera-frame YRP teleop,
safety validation, HMI endpoints, and full pick -> present -> teleop -> return controller."""

from __future__ import annotations

import http.client
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from threading import Thread
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "scripts")]

import lab_entry as lab
import lab_hand_teleop as ht
import lab_unknown_inspect as ui_ctrl
import lab_unknown_scan as scan
import lab_web
from lab_unknown_bin_store import UnknownBinStore, unknown_bin_store_path
from return_selection_dev.unknown_object_sim import geometry, grasp, robot, scene


def _synthetic_hand(pinch_dist=0.08, rot_matrix=None):
    """Build a valid 21-point 3D hand in palm coordinates, optionally rotated by ``rot_matrix``."""
    pts = np.zeros((21, 3), float)
    pts[ht.WRIST] = [0.0, 0.0, 0.0]
    pts[ht.INDEX_MCP] = [0.03, -0.09, 0.0]
    pts[ht.MIDDLE_MCP] = [0.0, -0.10, 0.0]
    pts[ht.PINKY_MCP] = [-0.03, -0.085, 0.0]
    pts[ht.THUMB_TIP] = [0.02 + pinch_dist / 2.0, -0.12, 0.0]
    pts[ht.INDEX_TIP] = [0.02 - pinch_dist / 2.0, -0.12, 0.0]
    if rot_matrix is not None:
        pts = (np.asarray(rot_matrix, float) @ pts.T).T
    return pts


def test_inspect_camera_config_and_workcell_camera_obstacle():
    cfg = ht.InspectCameraConfig.load()
    R = cfg.camera_rotation_base()
    np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-6)
    assert np.linalg.det(R) == pytest.approx(1.0, abs=1e-6)
    # Looks along +Y and +Z from the -Y edge between drawer cabinet and perforated plate.
    assert R[1, 2] > 0.5 and R[2, 2] > 0.3
    pivot = cfg.pivot_base_m()
    assert pivot[2] > 0.15
    assert pivot[1] > cfg.camera_origin_base_m()[1]

    world = scan.build_scan_world(scene.Workcell())
    assert "inspect_camera" in world.names
    assert world.distance(cfg.camera_box_center_m[None])[0] < 0.0


def test_extract_hand_frame_computes_pinch_ratio_and_orthonormal_basis():
    open_obs = ht.extract_hand_frame(_synthetic_hand(pinch_dist=0.07), mirror_x=False)
    closed_obs = ht.extract_hand_frame(_synthetic_hand(pinch_dist=0.015), mirror_x=False)
    assert open_obs.detected and closed_obs.detected
    assert open_obs.pinch_ratio == pytest.approx(0.70, abs=0.02)
    assert closed_obs.pinch_ratio == pytest.approx(0.15, abs=0.02)
    np.testing.assert_allclose(open_obs.R_hand.T @ open_obs.R_hand, np.eye(3), atol=1e-6)
    assert np.linalg.det(open_obs.R_hand) == pytest.approx(1.0, abs=1e-6)


def test_pinch_clutch_teleop_hysteresis_debounce_pivot_and_watchdog():
    cfg = ht.InspectCameraConfig.load()
    R_base_cam = cfg.camera_rotation_base()
    params = ht.TeleopParams(
        pinch_engage_ratio=0.35, pinch_release_ratio=0.48, pinch_debounce_s=0.10,
        hand_loss_timeout_s=0.20, deadzone_deg=2.0, gain=1.0, filter_alpha=1.0,
        max_yaw_deg=90.0, max_pitch_deg=50.0, max_roll_deg=50.0, max_step_deg=90.0,
    )
    teleop = ht.PinchClutchTeleop(R_base_cam, params)
    pivot = np.array([0.22, -0.33, 0.20])
    # Place TCP offset 25 mm above object pivot to verify in-place pivoting around object centre!
    T_tcp_0 = np.eye(4)
    T_tcp_0[:3, :3] = np.diag([1., -1., -1.])
    T_tcp_0[:3, 3] = pivot + np.array([0.0, 0.0, 0.025])
    teleop.reset(T_tcp_0, pivot)

    open_obs = ht.extract_hand_frame(_synthetic_hand(0.07), mirror_x=False)
    out0 = teleop.update(open_obs, now=1.00)
    assert not out0.engaged and not out0.should_move

    # Pinch starts: before debounce it stays OFF; after debounce it engages ON.
    pinch_0 = ht.extract_hand_frame(_synthetic_hand(0.02), mirror_x=False)
    assert not teleop.update(pinch_0, now=1.05).engaged
    engaged = teleop.update(pinch_0, now=1.16)
    assert engaged.engaged and engaged.should_move

    # Rotate hand +22 deg around camera Y (yaw): after 2 deg deadzone -> +20 deg yaw.
    R_rot = Rotation.from_euler("y", 22.0, degrees=True).as_matrix()
    pinch_rot = ht.extract_hand_frame(_synthetic_hand(0.02, R_rot), mirror_x=False)
    out_rot = teleop.update(pinch_rot, now=1.25)
    assert out_rot.engaged and out_rot.should_move
    assert out_rot.yrp_deg[0] == pytest.approx(20.0, abs=0.5)
    # Verify pivot stayed fixed: T_target rotates TCP around pivot, preserving distance 25 mm!
    assert np.linalg.norm(out_rot.target_T_tcp[:3, 3] - pivot) == pytest.approx(0.025, abs=1e-4)
    # Check that base rotation equals R_base_cam @ R_y(20deg) @ R_base_cam.T @ R_tcp_0
    R_expected_delta = R_base_cam @ Rotation.from_euler("y", 20.0, degrees=True).as_matrix() @ R_base_cam.T
    np.testing.assert_allclose(out_rot.target_T_tcp[:3, :3], R_expected_delta @ T_tcp_0[:3, :3], atol=1e-2)

    # Release pinch -> robot immediately stops moving and preserves accumulated angle.
    out_rel = teleop.update(open_obs, now=1.35)
    assert not out_rel.engaged and not out_rel.should_move
    assert out_rel.yrp_deg[0] == pytest.approx(20.0, abs=0.5)

    # Re-pinch and exceed max_pitch_deg -> clamped cleanly with limit_hit=True.
    teleop.update(pinch_0, now=1.50)
    teleop.update(pinch_0, now=1.62)
    R_huge = Rotation.from_euler("x", 85.0, degrees=True).as_matrix()
    out_clamp = teleop.update(ht.extract_hand_frame(_synthetic_hand(0.02, R_huge), mirror_x=False), now=1.70)
    assert out_clamp.limit_hit
    assert abs(out_clamp.yrp_deg[2]) <= 50.1

    # Hand loss past watchdog disengages clutch immediately.
    assert teleop.update(None, now=1.75).engaged  # brief 50 ms blink tolerated
    out_lost = teleop.update(None, now=1.95)
    assert not out_lost.engaged and not out_lost.should_move


def test_plan_presentation_pose_and_validate_teleop_target_with_real_kinematics():
    wc = scene.Workcell()
    cfg = ht.InspectCameraConfig.load()
    mount = robot.load_hand_eye()
    q_home = np.array(scan.LAB_TRAY_SCAN_JOINTS, float)
    T_flange_home = robot.flange_pose(q_home)
    T_tcp_home = grasp.tcp_pose_from_flange(T_flange_home)
    flange_to_grip = grasp.tcp_pose_from_flange(np.eye(4))
    inv_grip = geometry.invert(flange_to_grip)

    class SimArm:
        def request(self, key, **kw):
            if key == "joints":
                return SimpleNamespace(pos=q_home)
            raise KeyError(key)

        def tcp(self):
            return scan.as_pose(T_tcp_home), 2

        def flange(self):
            return scan.as_pose(T_flange_home)

        def camera_ik_options(self, destination, current, solutions):
            sol = robot.solve_ik(scan.as_matrix(destination) @ inv_grip, [current], tol_mm=1.0, tol_deg=0.5)
            if sol is None:
                return []
            q = sol[0]
            changes = np.abs(q - current)
            return [((float(np.max(changes)), float(np.linalg.norm(changes))), solutions[0], q)]

    cal_mm = mount.copy()
    cal_mm[:3, 3] *= 1000.0
    target, goal_q, T_tcp_0 = ui_ctrl.plan_inspect_presentation_pose(SimArm(), cal_mm, cfg, wc, width_mm=35.0)
    np.testing.assert_allclose(T_tcp_0[:3, 3], cfg.pivot_base_m(), atol=1e-3)
    assert abs(goal_q[4]) <= ui_ctrl.PRESENT_J5_MAX_DEG

    # Validate safe small rotation passes, while plunging into the drawer table is rejected.
    world = scan.build_scan_world(wc)
    geo = robot.RobotGeometry()
    T_small = T_tcp_0.copy()
    T_small[:3, :3] = Rotation.from_euler("z", 10.0, degrees=True).as_matrix() @ T_tcp_0[:3, :3]
    ok_safe, _, reason_safe = ui_ctrl.validate_teleop_target(T_small, goal_q, world, geo, mount, flange_to_grip, 0.035)
    assert ok_safe, reason_safe

    T_bad = T_tcp_0.copy()
    T_bad[:3, 3] = [0.22, -0.47, -0.05]  # deep inside drawer table
    ok_bad, _, _ = ui_ctrl.validate_teleop_target(T_bad, goal_q, world, geo, mount, flange_to_grip, 0.035)
    assert not ok_bad


def test_panel_inspect_http_api_and_controller_lifecycle(tmp_path, monkeypatch):
    db_path = tmp_path / "lab.sqlite3"
    store = UnknownBinStore(unknown_bin_store_path(db_path))
    rec = store.add_item(
        owner_id="jihwan", owner_name="유지환", task="CHECK_IN",
        outline_mm=[[-15., -15.], [15., -15.], [15., 15.], [-15., 15.]],
        cloud_mm=[[0., 0., 20.], [10., 0., 40.]],
        dimensions_mm=[30., 30., 40.],
        grasp_plan={
            "place_above": [391.6, -472.4, 160.0, 0.0, 180.0, 0.0],
            "place_target": [391.6, -472.4, 26.0, 0.0, 180.0, 0.0],
            "grip_width_m": 0.028,
            "open_width_m": 0.048,
        },
    )
    panel = lab_web.Panel(db_path, admin=True)
    panel.update(phase="idle", drawer="viewing", level="unknown")

    # 1. Verify HTTP endpoints /api/unknown/inspect and /api/inspect-frame
    with lab_web.serve(panel, "127.0.0.1", 0) as server:
        origin = f"http://127.0.0.1:{server.server_port}"

        def post(path, payload):
            conn = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=3)
            conn.request("POST", path, body=json.dumps(payload),
                         headers={"Host": f"127.0.0.1:{server.server_port}", "Origin": origin})
            resp = conn.getresponse()
            resp.read()
            conn.close()
            return resp.status

        assert post("/api/unknown/inspect", {"action": "start", "item_id": rec["item_id"]}) == 204
        assert panel.state["drawer"] == "inspecting"
        assert panel.next_input(0)[0] == ("unknown", "inspect", rec["item_id"])

        panel.publish_inspect_frame("inspect", np.zeros((120, 160, 3), np.uint8))
        panel.publish_inspect_frame("hand", np.zeros((120, 160, 3), np.uint8))
        snap = panel.snapshot(admin=True)
        assert snap["inspect_frame"] is not None and snap["hand_frame"] is not None

        conn = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=3)
        conn.request("GET", f"/api/inspect-frame?kind=hand&frame={snap['hand_frame']}",
                     headers={"Host": f"127.0.0.1:{server.server_port}"})
        img_resp = conn.getresponse()
        body = img_resp.read()
        conn.close()
        assert img_resp.status == 200 and body[:2] == b"\xff\xd8"

        assert post("/api/unknown/inspect", {"action": "reset"}) == 204
        assert panel.inspect_reset_event.is_set()
        assert post("/api/unknown/inspect", {"action": "finish"}) == 204
        assert panel.inspect_stop_event.is_set()

    # 2. Verify UnknownInspectController full lifecycle: pick -> present -> 1 teleop tick -> return to bin -> waiting
    panel.clear_inspect_events()
    panel.update(phase="idle", drawer="inspecting", level="unknown")
    events = []
    widths = iter([48., 28., 28., 28., 48.])

    class FakeArm:
        node = None
        rclpy = None

        def require_standby(self):
            pass

        def request(self, key, **kw):
            if key == "joints":
                return SimpleNamespace(pos=np.array(scan.LAB_TRAY_SCAN_JOINTS, float))
            events.append((key, kw))
            return SimpleNamespace(success=True)

        def tcp(self):
            return [220., -330., 197., 0., 180., 0.], 2

        def flange(self):
            return [220., -330., 447., 0., 180., 0.]

        def require_path_start(self, _):
            pass

        def gripper(self, cmd):
            if cmd in ("c",) or cmd.isdigit():
                events.append(("grip", cmd))

        def check_segments(self, start, dests, deadline):
            events.append(("check_seg", len(dests)))
            return True

        def move(self, dest, *, speed_mm_s):
            events.append(("movel", [round(v, 1) for v in dest[:3]]))

    restored = Mock()
    cfg = ht.InspectCameraConfig.load()
    cfg.device = None
    cfg.hand_camera = None
    ctrl = ui_ctrl.UnknownInspectController(FakeArm(), np.eye(4), cfg, store, panel, restore_waiting=restored)
    ctrl.settled_width = lambda: next(widths)
    ctrl._move_joint_checked = lambda pose, w, **kw: events.append(("movej", [round(v, 1) for v in pose[:3]]))

    # Trigger finish right after the first teleop frame is published.
    orig_update = ctrl._update_status

    def stop_on_teleop(item, phase, **fields):
        orig_update(item, phase, **fields)
        if phase == "teleop":
            panel.inspect_stop_event.set()

    ctrl._update_status = stop_on_teleop
    present_T = np.eye(4)
    present_T[:3, :3] = np.diag([1., -1., -1.])
    present_T[:3, 3] = cfg.pivot_base_m()
    with patch.object(ui_ctrl, "plan_inspect_presentation_pose", return_value=(scan.as_pose(present_T), [0.] * 6, present_T)), \
            patch.dict(sys.modules, {"track_card_v4": SimpleNamespace(verify_move_arrival=lambda *_: None)}), \
            patch.object(scan.time, "sleep", lambda *_: None):
        ctrl.run(rec["item_id"])

    movels = [e[1] for e in events if e[0] == "movel"]
    movejs = [e[1] for e in events if e[0] == "movej"]
    # Pick down -> pick up -> return down -> return up
    assert len(movels) == 4
    assert movels[0] == [391.6, -472.4, 26.0]
    assert movels[1] == [391.6, -472.4, 160.0]
    assert movels[2] == [391.6, -472.4, 26.0]
    assert movels[3] == [391.6, -472.4, 160.0]
    # Above bin -> present -> above bin
    assert len(movejs) == 3
    assert movejs[0] == [391.6, -472.4, 160.0]
    assert movejs[2] == [391.6, -472.4, 160.0]
    restored.assert_called_once()
    assert store.get_item(rec["item_id"])["status"] == "STORED"
    assert panel.state["drawer"] == "idle"
    assert panel.state["inspect"] is None


def test_snappy_teleop_defaults_halt_stop_and_sync_to_tcp():
    cfg = ht.InspectCameraConfig.load()
    assert 35.0 <= cfg.teleop.max_ang_speed_deg_s <= 55.0
    assert 0.20 <= cfg.teleop.filter_alpha <= 0.45
    assert cfg.teleop.pinch_release_ratio <= 0.52

    R_base_cam = cfg.camera_rotation_base()
    teleop = ht.PinchClutchTeleop(R_base_cam, cfg.teleop)
    pivot = np.array([0.22, -0.33, 0.20])
    T_tcp_0 = np.eye(4)
    T_tcp_0[:3, :3] = np.diag([1., -1., -1.])
    T_tcp_0[:3, 3] = pivot + np.array([0.0, 0.0, 0.025])
    teleop.reset(T_tcp_0, pivot)

    # Simulate controller stopped at +18 deg camera yaw (behind commanded target)
    R_actual_delta = R_base_cam @ Rotation.from_euler("y", 18.0, degrees=True).as_matrix() @ R_base_cam.T
    T_stopped = T_tcp_0.copy()
    T_stopped[:3, :3] = R_actual_delta @ T_tcp_0[:3, :3]
    T_stopped[:3, 3] = pivot + R_actual_delta @ (T_tcp_0[:3, 3] - pivot)

    calls = []

    class FakeStopArm:
        def request(self, key, **kw):
            calls.append((key, kw))
            return SimpleNamespace(success=True)

        def tcp(self):
            return scan.as_pose(T_stopped), 2

    ui_ctrl._halt_servol_and_sync(FakeStopArm(), teleop)
    assert calls == [("move_stop", {"timeout": 0.5, "stop_mode": 2})]
    _, yrp, _ = ht._clamp_camera_euler_yxz(
        teleop.R_cam_current, cfg.teleop.max_yaw_deg, cfg.teleop.max_pitch_deg, cfg.teleop.max_roll_deg,
    )
    assert yrp[0] == pytest.approx(18.0, abs=0.3)
