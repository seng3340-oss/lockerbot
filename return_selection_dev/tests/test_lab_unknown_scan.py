from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "scripts")]
import lab_unknown_scan as scan
from lab_unknown_scan import RealSession, crop_jpeg, require_grip_width
from return_selection_dev.unknown_object_sim.web import ScanBusy


def test_lift_requires_a_reviewed_scan_and_is_consumed_once():
    session = RealSession()
    with pytest.raises(ScanBusy):
        session.start_lift()
    with pytest.raises(ScanBusy):
        session.start_scan()
    session.start_inspect()
    assert session.actions.get_nowait() == "inspect"
    session.update(status="ready", can_scan=True)
    session.start_scan()
    with pytest.raises(ScanBusy):
        session.start_scan()
    assert session.actions.get_nowait() == "scan"
    session.update(status="complete", can_lift=True)
    session.start_lift()
    assert session.actions.get_nowait() == "lift"
    with pytest.raises(ScanBusy):
        session.start_lift()


def test_rgb_crop_clamps_to_image_and_returns_a_jpeg():
    image = np.zeros((70, 100, 3), np.uint8)
    encoded = crop_jpeg(image, (0, 2, 25, 20))
    assert encoded.startswith("data:image/jpeg;base64,")


def test_scan_moves_to_the_taught_pose_before_capturing(monkeypatch):
    bench = scan.Bench.__new__(scan.Bench)
    original = [300., 0., 400., 0., 178., 0.]
    target = [320., 0., 400., 0., 178., 0.]
    joints = [0., 1., 2., 3., 4., 5.]
    positions = [original, target]
    bench.arm = SimpleNamespace(tcp=lambda: (positions.pop(0), 0), view_joints={},
                                request=lambda *_: SimpleNamespace(pos=joints))
    bench.tray_scan = {"tcp": target, "joints": joints}
    bench.session = RealSession()
    bench.check_mount = lambda: None
    bench.settled_width = lambda: 30.
    movements = []
    bench.move_joint = lambda pose, width: movements.append((pose, width))

    def observe(**_):
        assert movements == [(target, 30.)]
        assert bench.home == target
        assert bench.arm.view_joints[tuple(target)] == joints
        raise RuntimeError("test frame")

    bench.observe = observe
    monkeypatch.setitem(sys.modules, "track_card", SimpleNamespace(angular_error=lambda *_: 0.))
    with pytest.raises(RuntimeError, match="test frame"):
        bench.scan()


def test_tray_scan_without_teaching_uses_recorded_lab_joints(monkeypatch):
    bench = scan.Bench.__new__(scan.Bench)
    bench.tray_scan = None
    target = [195.7, -31.2, 162.7, -.5, 163.6, 90.3]
    requests = []

    def request(service, **kwargs):
        requests.append((service, kwargs))
        return SimpleNamespace(conv_posx=target)

    bench.arm = SimpleNamespace(tcp=lambda: ([300., 0., 400., 0., 178., 0.], 0),
                                request=request, view_joints={})
    movements = []
    bench.move_joint = lambda pose, width: movements.append((pose, width))
    monkeypatch.setitem(sys.modules, "track_card", SimpleNamespace(angular_error=lambda *_: 0.))
    bench.move_to_tray_scan(30.)
    assert requests == [("view_fk", {"pos": list(scan.LAB_TRAY_SCAN_JOINTS), "ref": 0})]
    assert bench.arm.view_joints[tuple(target)] == list(scan.LAB_TRAY_SCAN_JOINTS)
    assert movements == [(target, 30.)]


@pytest.mark.parametrize("arrives", [True, False])
def test_move_joint_sends_checked_target_even_with_large_wrist_rotation(monkeypatch, arrives):
    bench = scan.Bench.__new__(scan.Bench)
    bench.world = bench.geometry = bench.sim_mount = None
    start = [400., 0., 400., 0., 170., 0.]
    target = [195.7, -31.2, 162.7, -.5, 163.6, 90.3]
    current = np.array([0., 10., 90., 0., 90., -40.5])
    goal = np.array(scan.LAB_TRAY_SCAN_JOINTS)
    commands = []
    starts = []

    class ArrivalMismatch(RuntimeError):
        pass

    def verify(*_):
        if not arrives:
            raise ArrivalMismatch("target rejected")

    def request(service, **fields):
        if service == "joints":
            return SimpleNamespace(pos=current)
        commands.append((service, fields["pos"]))

    def clear_path(world, geometry, q, target_q, width, mount, **kwargs):
        assert kwargs["check_model_limits"] is False
        assert target_q[5] - q[5] > 100.
        return True, .1, ("", 0.)

    bench.arm = SimpleNamespace(tcp=lambda: (start, 0), request=request, view_joints={},
                                camera_target_joints=lambda *_: goal,
                                require_path_start=starts.append)
    monkeypatch.setitem(sys.modules, "track_card_v2", SimpleNamespace(PathRejected=RuntimeError))
    monkeypatch.setitem(sys.modules, "track_card_v4", SimpleNamespace(verify_move_arrival=verify,
                                                                        MoveArrivalMismatch=ArrivalMismatch))
    monkeypatch.setattr(scan.collision, "path_clearance", clear_path)
    if arrives:
        bench.move_joint(target, 30.)
    else:
        with pytest.raises(scan.ViewRejected, match="목표 자세"):
            bench.move_joint(target, 30.)
    assert starts == [start] * (1 if arrives else 2)
    assert commands == [("view_movej", goal.tolist())]


def test_floor_filter_drops_floor_rays_and_preserves_object_depth():
    camera = scan.robot.CameraModel(width=3, height=1)
    depth = np.array([[400., 396., 375.]])
    transform = scan.as_matrix([0., 0., 400., 0., 180., 0.])
    filtered = scan.depth_above_floor(depth, camera, transform, (np.array([0., 0., 1.]), 0.), .006)
    np.testing.assert_array_equal(filtered, [[0., 0., 375.]])


def test_scan_needs_both_surface_coverage_and_depth_density():
    coverage = scan.nbs.PARAMS["coverage_target"]
    density = scan.nbs.PARAMS["density_target"]
    assert scan.scan_is_sufficient(coverage, density)
    assert not scan.scan_is_sufficient(coverage - .01, 1.)
    assert not scan.scan_is_sufficient(1., density - .01)
    assert scan.scan_model(SimpleNamespace(object_mesh=lambda **_: ([], [])))[3:] == ([], 0., 0.)


def test_filled_faces_are_published_for_display_and_cleared_for_the_next_scan():
    bench = scan.Bench.__new__(scan.Bench)
    bench.center = np.zeros(3)
    bench.camera = scan.robot.CameraModel(width=1, height=1)
    bench.session = RealSession()
    vertices = np.array([[0., 0., .01], [.01, 0., .01], [0., .01, .01]])
    triangles = np.array([[0, 1, 2]])
    volume = SimpleNamespace(
        frames=1, integrate=lambda *_: None,
        object_cloud=lambda **_: (vertices[:1], vertices[:1]),
        object_mesh=lambda **_: (vertices, triangles),
        filled_mesh=lambda **_: (vertices, triangles, np.array([True])),
    )
    observation = (None, np.ones((1, 1)), np.eye(4), (np.array([0., 0., 1.]), 0.), .001, None)
    points, _ = bench.integrate(volume, observation)
    np.testing.assert_array_equal(points, vertices[:1])
    assert bench.session.snapshot()["filled"]["estimated"] == [1]
    bench.session.update(can_scan=True)
    bench.session.start_scan()
    assert bench.session.snapshot()["filled"] is None


def test_real_observation_uses_depth_candidate_without_a_yolo_model(monkeypatch):
    bench = scan.Bench.__new__(scan.Bench)
    pose = [0., 0., 400., 0., 180., 0.]
    bench.arm = SimpleNamespace(require_standby=lambda: None, flange=lambda: pose)
    bench.source = SimpleNamespace(depth_scale_mm=1., read=lambda: (np.zeros((480, 848, 3), np.uint8), np.full((480, 848), 400)))
    bench.camera = scan.robot.CameraModel(424, 240)
    bench.live_mount = np.eye(4)
    bench.roi = np.zeros((4, 2))
    bench.floor_z = 0.
    bench.session = RealSession()
    candidate = SimpleNamespace(pixel_bbox=(50, 70, 120, 130))
    detection = SimpleNamespace(status="OK", floor_rms_m=.001, floor_band_m=.002, floor_plane=(np.array([0., 0., 1.]), 0.),
                                candidates=[candidate])
    monkeypatch.setitem(sys.modules, "track_card", SimpleNamespace(angular_error=lambda *_: 0.))
    monkeypatch.setattr(scan.perception, "find_candidates", lambda *_args, **_kwargs: detection)
    assert bench.observe(show_candidate=True)[-1] is candidate
    assert bench.session.snapshot()["crop"].startswith("data:image/jpeg;base64,")


def test_grip_width_rejects_empty_or_implausible_close():
    assert require_grip_width(38, 42) == 38
    for actual in (0, 62, float("nan")):
        with pytest.raises(RuntimeError, match="RG2"):
            require_grip_width(actual, 42)


def test_only_nearby_fragments_of_the_original_object_are_joined():
    def cluster(x0, x1, bbox):
        xy = np.array([[x0, 0.], [x1, 0.], [x1, .02], [x0, .02]])
        return SimpleNamespace(label="UNKNOWN", footprint_xy=xy,
                               points_base=np.column_stack((xy, np.full(4, .03))),
                               valid_ratio=1., pixel_bbox=bbox)

    reference = cluster(0., .06, (0, 0, 60, 20))
    left = cluster(0., .025, (0, 0, 25, 20))
    right = cluster(.035, .06, (35, 0, 60, 20))
    floor = (np.array([0., 0., 1.]), 0.)
    joined = scan.join_observation_fragments([left, right], reference, floor)
    assert joined.pixel_bbox == (0, 0, 60, 20)
    assert len(joined.points_base) == 8
    separate = cluster(.045, .06, (45, 0, 60, 20))
    outside = cluster(.065, .085, (65, 0, 85, 20))
    assert scan.join_observation_fragments([left, separate], reference, floor) is None
    assert scan.join_observation_fragments([right, outside], reference, floor) is None


def test_observation_rejects_unreachable_j5_and_finds_another_roll_before_moving():
    bench = scan.Bench.__new__(scan.Bench)
    bench.center = np.array([.32, 0., .025])
    camera_to_flange = scan.geometry.make_transform(translation=[0., .08, -.03])
    camera_to_grip = scan.geometry.make_transform(translation=[0., .08, .22])
    bench.live_mount = scan.geometry.invert(camera_to_flange)
    bench.flange_to_grip = bench.live_mount @ camera_to_grip
    bench.object_box = None
    attempts = []
    checked = []

    def ik(target, current, solutions):
        attempts.append(scan.as_matrix(target))
        goal = np.zeros(6)
        goal[4] = 153. if len(attempts) == 1 else 132.
        yield (0., 0.), solutions[0], goal

    def check_path(start, goal, *_):
        checked.append(goal[4])

    bench.arm = SimpleNamespace(camera_ik_options=ik)
    bench.check_joint_path = check_path
    initial = scan.orbit.camera_pose(bench.center, 180., 35., .42, 0.)
    previous = scan.JointWaypoint([], np.zeros(6), 0)
    selected = bench.plan_observation(initial, 40., previous)
    assert selected.joints[4] == 132.
    assert checked == [132.]
    assert len(attempts) == 2
    for grip in attempts:
        camera = grip @ scan.geometry.invert(camera_to_grip)
        np.testing.assert_allclose(camera[:3, 2:], initial[:3, 2:], atol=1e-9)
        flange = camera @ camera_to_flange
        assert camera[2, 3] < flange[2, 3]
        assert np.linalg.norm(grip[:2, 3] - bench.center[:2]) < np.linalg.norm(camera[:2, 3] - bench.center[:2])
    assert not np.allclose(attempts[1][:3, 0], attempts[0][:3, 0])


@pytest.mark.parametrize("offset", [[0., 0., .42], [.12, 0., .4]])
def test_scan_views_make_an_ordered_arc_without_reaiming_away_from_the_target(offset):
    center = np.array([.32, .02, .05])
    initial = np.eye(4)
    initial[:3, 3] = center + offset
    start = scan.oblique_arc_start(initial, center)
    before = scan.geometry.invert(start) @ np.r_[center, 1.]
    np.testing.assert_allclose(before[:2], 0., atol=1e-9)
    assert before[2] > 0
    views = list(scan.camera_arc(start, center, 1))
    assert [angle for angle, _ in views] == list(range(12, 109, 12))
    assert np.linalg.norm(start[:2, 3] - center[:2]) >= .06
    for _, view in views:
        np.testing.assert_allclose(scan.geometry.invert(view) @ np.r_[center, 1.], before, atol=1e-9)
        np.testing.assert_allclose(view[2, 3], start[2, 3])
    assert scan.camera_azimuth(views[-1][1], center) == pytest.approx((scan.camera_azimuth(start, center) + 108. + 180.) % 360. - 180.)


@pytest.mark.parametrize(("widths", "commands", "result"), [([0], ["c"], None),
                                                             ([54], ["c"], None),
                                                             ([39, 38], ["c", "i"], 38),
                                                             ([42, 35], ["c", "i"], None)])
def test_soft_close_requires_contact_before_adding_force(monkeypatch, widths, commands, result):
    monkeypatch.setattr(scan.time, "sleep", lambda _seconds: None)
    calls = []
    arm = SimpleNamespace(gripper=calls.append)
    read = iter(widths).__next__
    if result is None:
        with pytest.raises(RuntimeError):
            scan.close_with_feedback(arm, read, 42, 56)
    else:
        assert scan.close_with_feedback(arm, read, 42, 56) == result
    assert calls == commands




def test_initial_arc_is_planned_before_moving_and_sweeps_from_end_to_end():
    bench = scan.Bench.__new__(scan.Bench)
    bench.center = np.array([.32, 0., .03])
    bench.session = RealSession()
    origin = SimpleNamespace(joints=np.zeros(6), solution=0)
    planned = []
    captured = []

    def plan(pose, width, start, **_):
        planned.append(start)
        return SimpleNamespace(camera=pose, joints=np.zeros(6), solution=0)

    def capture(view, previous):
        assert len(planned) == 19
        assert previous is planned[len(captured)]
        captured.append(scan.camera_azimuth(view.camera, bench.center))
        return "fused"

    bench.plan_observation = plan
    start = scan.oblique_arc_start(np.eye(4), bench.center)
    bench.capture_initial_arc(start, 40., origin, capture, lambda: len(captured))
    assert planned[0] is origin
    angles = np.degrees(np.unwrap(np.radians(captured)))
    np.testing.assert_allclose(np.diff(angles), 12.)
    assert captured[0] == pytest.approx(72.)
    assert captured[-1] == pytest.approx(-72.)


def test_next_view_scoring_prefers_new_surface_and_ignores_attempted_variant(monkeypatch):
    center = np.array([.32, 0., .03])
    poses = [scan.orbit.camera_pose(center, az, 35., .42, 0.) for az in (-90., 90., 105.)]
    candidates = [scan.nbs.Candidate(pose, center, center[None], "boundary") for pose in poses[:2]]
    monkeypatch.setattr(scan.nbs, "replanned_views", lambda c, *_:
                        [(pose, 0., 0., 1.) for pose in (poses[1:] if c is candidates[1] else poses[:1])])

    def utility(c, *_):
        return (0.8 if c.T_cam[1, 3] > 0 else 0.1), {}

    monkeypatch.setattr(scan.nbs, "utility", utility)
    ranked = scan.nbs.rank_candidates(candidates, None, None, None, scan.nbs.PARAMS, .42, 3, center,
                                      eligible=lambda pose: not np.allclose(pose, poses[1]))
    assert len(ranked) == 2
    np.testing.assert_allclose(ranked[0][2][0][0], poses[2])
    assert ranked[0][0] > ranked[1][0]


def test_real_next_best_scan_rechecks_model_after_capturing_ranked_view(monkeypatch):
    bench = scan.Bench.__new__(scan.Bench)
    bench.center = np.array([.32, 0., .03])
    bench.candidate = SimpleNamespace(extent_m=[.06, .04], height_m=.04)
    bench.camera = scan.robot.CameraModel(424, 240)
    bench.session = RealSession()
    mesh = SimpleNamespace(vertices=np.array([[.29, -.02, .01], [.35, .02, .05]]))
    reports = iter([(mesh, [], {}, [], .6, .4), (mesh, [], {}, [], .95, .4)])
    poses = [scan.orbit.camera_pose(bench.center, az, 35., .42, 0.) for az in (-90., 90.)]
    candidates = [scan.nbs.Candidate(pose, bench.center, mesh.vertices, "boundary") for pose in poses]
    monkeypatch.setattr(scan, "scan_model", lambda _: next(reports))
    monkeypatch.setattr(scan.nbs, "detect_boundaries", lambda *_: [])
    monkeypatch.setattr(scan.nbs, "boundary_candidates", lambda *_: candidates)
    monkeypatch.setattr(scan.nbs, "voxel_features", lambda *_: {})
    monkeypatch.setattr(scan.nbs, "replanned_views", lambda c, *_: [(c.T_cam, 0., 0., 1.)])
    monkeypatch.setattr(scan.nbs, "utility", lambda c, *_: (0.9 if c.T_cam[1, 3] > 0 else 0.2, {}))
    captures = []
    checked = []
    bench.current_waypoint = lambda: "start"

    def plan(pose, width, start, **_):
        checked.append(pose)
        if pose[1, 3] > 0:
            raise scan.ViewRejected("controller J5")
        return SimpleNamespace(camera=pose)

    def capture(view, previous):
        assert previous == "start"
        captures.append(view.camera)
        return "fused"

    bench.plan_observation = plan
    result = bench.capture_extra_views(None, None, capture, .42, [], lambda: bench.center, width=40.)
    assert result == (.95, .4, "복원 기준 충족")
    assert len(checked) == 2
    assert len(captures) == 1
    np.testing.assert_allclose(captures[0], poses[0])


def test_sweep_starts_at_other_end_if_plus_y_endpoint_is_unreachable():
    bench = scan.Bench.__new__(scan.Bench)
    bench.center = np.array([.32, 0., .03])
    bench.session = RealSession()
    origin = object()
    captured = []

    def plan(pose, width, previous, **_):
        if previous is origin and pose[1, 3] > 0:
            raise scan.ViewRejected("approach blocked")
        return SimpleNamespace(camera=pose)

    def capture(view, _previous):
        captured.append(scan.camera_azimuth(view.camera, bench.center))
        return "fused"

    bench.plan_observation = plan
    start = scan.oblique_arc_start(np.eye(4), bench.center)
    reached, fused = bench.capture_initial_arc(start, 40., origin, capture, lambda: len(captured))
    np.testing.assert_allclose(np.diff(np.degrees(np.unwrap(np.radians(captured)))), -12.)
    assert (captured[0], captured[-1]) == pytest.approx((-72., 72.))
    assert len(reached) == fused == 19


def test_remaining_arc_tries_shallower_poses_and_sweeps_across_base_positive_x():
    bench = scan.Bench.__new__(scan.Bench)
    bench.center = np.array([.32, 0., .03])
    bench.session = RealSession()
    bench.current_waypoint = lambda: "start"
    attempted = []
    fused = []

    def plan(pose, _width, _previous, **_):
        attempted.append(pose)
        if -pose[2, 2] < .85:
            raise scan.ViewRejected("J5")
        return SimpleNamespace(camera=pose)

    def capture(view, _previous):
        fused.append(scan.camera_azimuth(view.camera, bench.center))
        return "fused"

    bench.plan_observation = plan
    start = scan.orbit.camera_pose(bench.center, 180., 35., .38, 0.)
    bench.capture_remaining_arc(start, [-108., 108.], 40., capture)
    assert fused[0] == pytest.approx(-60.)
    assert any(abs(azimuth) < .1 for azimuth in fused)
    assert fused[-1] == pytest.approx(72.)
    np.testing.assert_allclose(np.diff(fused), 12.)
    assert len(attempted) > len(fused)


def test_computed_grasp_enables_lift_even_on_partial_reconstruction(monkeypatch):
    bench = scan.Bench.__new__(scan.Bench)
    bench.session = RealSession()
    bench.center = np.zeros(3)
    bench.arm = SimpleNamespace(request=lambda *_: SimpleNamespace(pos=np.zeros(6)))
    bench.floor = bench.geometry = bench.workcell = bench.world = bench.sim_mount = None
    contacts = np.array([[0., -.02, .03], [0., .02, .03]])
    plan = SimpleNamespace(contact_centers=contacts, pad_patches=[contacts, contacts], grip_width_m=.04)
    monkeypatch.setattr(scan.grasp, "plan_grasp", lambda *_args, **_kwargs: plan)
    prepared, result = bench.prepare_scan_grasp(contacts, contacts, .68, .42, "스캔 종료", np.zeros(6))
    bench.session.update(**result)
    state = bench.session.snapshot()
    assert state["grasp"]["closing_axis"] == [[0., -20., 30.], [0., 20., 30.]]
    assert not state["grasp"]["review_only"]
    assert state["status"] == "complete"
    assert state["can_lift"]
    assert prepared is plan

    bench.session = RealSession(scan_only=True)
    prepared_only, result_only = bench.prepare_scan_grasp(contacts, contacts, .68, .42, "스캔 종료", np.zeros(6))
    assert prepared_only is plan
    assert result_only["grasp"]["review_only"]
    assert not result_only["can_lift"]


def test_scan_cache_roundtrip_enables_lift_without_rescanning(tmp_path):
    cache = tmp_path / "last-unknown-scan.json"
    writer = scan.Bench.__new__(scan.Bench)
    writer.session = RealSession()
    writer.home = [195.7, -31.2, 162.7, -.5, 163.6, 90.3]
    writer.center = np.array([.32, .01, .03])
    writer.floor = (np.array([0., 0., 1.]), -.002)
    writer.candidate = SimpleNamespace(centroid=np.array([.32, .01, .03]), height_m=.045)
    writer.object_box = (np.array([.32, .01, .025]), np.array([.06, .04, .045]))
    plan = SimpleNamespace(T_tcp=np.eye(4), grip_width_m=.041, open_width_m=.061)
    result = dict(status="complete", phase="grasp_planning", can_lift=True, coverage=.91,
                  grasp=dict(ok=True, review_only=False, grip_width_mm=41.0),
                  message="복원 기준 미달 · 계산된 파지 축 · 확인 후 파지·들기")
    writer.save_scan_cache(cache, plan, result)

    reader = scan.Bench.__new__(scan.Bench)
    reader.session = RealSession()
    reader.load_scan_cache(cache)
    state = reader.session.snapshot()
    assert state["status"] == "complete"
    assert state["can_lift"]
    assert not state["grasp"]["review_only"]
    assert reader.home == writer.home
    np.testing.assert_allclose(reader.plan.T_tcp, np.eye(4))
    assert reader.plan.grip_width_m == pytest.approx(.041)
    assert reader.plan.open_width_m == pytest.approx(.061)
    reader.session.start_lift()
    assert reader.session.actions.get_nowait() == "lift"


def test_floor_band_follows_tray_noise_and_preserves_a_low_object():
    camera = scan.robot.CameraModel(120, 100, 150., 150., 59.5, 49.5)
    transform = scan.as_matrix([0., 0., 400., 0., 180., 0.])
    tray = np.array([[-.13, -.10], [.13, -.10], [.13, .10], [-.13, .10]])
    depth = np.full((100, 120), 400., dtype=np.float32)
    depth[38:62, 48:72] = 396.
    report = scan.perception.find_candidates(
        depth, camera, transform, tray, 0., floor_depth_step_m=.001,
    )
    assert report.status == "OK"
    assert len(report.candidates) == 1
    assert report.candidates[0].height_m == pytest.approx(.004)
    assert report.floor_band_m == pytest.approx(.001)
    filtered = scan.depth_above_floor(depth, camera, transform, report.floor_plane, report.floor_band_m)
    assert np.count_nonzero(filtered) == 24 * 24

    rng = np.random.default_rng(2)
    depth = np.round(400. + rng.normal(0., 1.0, depth.shape)).astype(np.float32)
    depth[38:62, 48:72] = 393.
    noisy = scan.perception.find_candidates(
        depth, camera, transform, tray, 0., floor_depth_step_m=.001,
    )
    assert noisy.floor_band_m > report.floor_band_m
    assert noisy.status == "OK"
    assert len(noisy.candidates) == 1


def test_axis_can_be_viewed_while_return_is_pending(monkeypatch):
    bench = scan.Bench.__new__(scan.Bench)
    bench.session = RealSession()
    bench.center = np.zeros(3)
    bench.floor = bench.geometry = bench.workcell = bench.world = bench.sim_mount = None
    contacts = np.array([[0., -.02, .03], [0., .02, .03]])
    plan = SimpleNamespace(contact_centers=contacts, pad_patches=[contacts, contacts], grip_width_m=.04)
    home = np.arange(6.)

    def plan_from_home(context, *_args, **_kwargs):
        np.testing.assert_array_equal(context.q_current, home)
        return plan

    monkeypatch.setattr(scan.grasp, "plan_grasp", plan_from_home)
    bench.session.update(can_scan=True)
    bench.session.start_scan()
    prepared, result = bench.prepare_scan_grasp(contacts, contacts, .98, .42, "스캔 종료", home)
    assert prepared is plan
    pending = bench.session.snapshot()
    assert pending["grasp"]["review_only"]
    assert not pending["can_lift"]
    assert result["can_lift"]


def test_move_joint_timeout_accounts_for_long_joint_motion(monkeypatch):
    bench = scan.Bench.__new__(scan.Bench)
    bench.world = bench.geometry = bench.sim_mount = None
    start = [400., 0., 400., 0., 170., 0.]
    goal_pose = [195., 0., 160., 0., 170., 0.]
    current = np.zeros(6)
    goal = np.array([0., 0., 0., 0., 0., 350.])
    calls = []
    bench.arm = SimpleNamespace(
        tcp=lambda: (start, 0), view_joints={}, require_path_start=lambda _: None,
        camera_target_joints=lambda *_: goal,
        request=lambda service, **kwargs: SimpleNamespace(pos=current) if service == "joints" else calls.append(kwargs),
    )
    monkeypatch.setitem(sys.modules, "track_card_v2", SimpleNamespace(PathRejected=RuntimeError))
    monkeypatch.setitem(sys.modules, "track_card_v4", SimpleNamespace(verify_move_arrival=lambda *_: None,
                                                                      MoveArrivalMismatch=RuntimeError))
    monkeypatch.setattr(scan.collision, "path_clearance", lambda *_args, **_kwargs: (True, .1, ("", 0.)))
    bench.move_joint(goal_pose, 30.)
    assert calls[0]["timeout"] > 350. / calls[0]["vel"] + 10.


def test_check_joint_path_rejects_self_collision_pose(monkeypatch):
    bench = scan.Bench.__new__(scan.Bench)
    bench.world = None
    bench.sim_mount = None
    bench.geometry = scan.robot.RobotGeometry(points_per_link=300)
    monkeypatch.setattr(scan.collision, "path_clearance", lambda *_args, **_kwargs: (True, .1, ("", 0.)))
    safe = np.array(scan.LAB_TRAY_SCAN_JOINTS)
    bad = np.array([-132.22, -48.16, 133.86, -138.20, -124.23, -345.38])
    bench.check_joint_path(safe, safe, 40., None)
    with pytest.raises(scan.ViewRejected, match="자기 충돌"):
        bench.check_joint_path(safe, bad, 40., None)


def test_classify_candidate_blocks_registered_item_and_allows_unknown():
    class FakeTensor:
        def __init__(self, arr):
            self._arr = np.asarray(arr)
        def cpu(self):
            return self
        def numpy(self):
            return self._arr

    class FakeBoxes:
        def __init__(self, conf):
            self.xyxy = FakeTensor([[10., 10., 60., 60.]])
            self.conf = FakeTensor([conf])
            self.cls = FakeTensor([3])
        def __len__(self):
            return 1

    class FakeModel:
        names = {0: "candy_can", 1: "car_key", 2: "ear_phone_case", 3: "lip_balm"}
        def __init__(self, conf):
            self._conf = conf
            self.seen_gray = False
        def predict(self, img, **_):
            self.seen_color = bool(not np.array_equal(img[:, :, 0], img[:, :, 2]))
            return [SimpleNamespace(boxes=FakeBoxes(self._conf))]

    img = np.zeros((100, 100, 3), np.uint8)
    img[:, :, 2] = 200  # color input preserved for v2 model
    cand = SimpleNamespace(pixel_bbox=(12, 12, 58, 58))
    bench = scan.Bench.__new__(scan.Bench)
    bench.item_conf = 0.50

    bench.item_model = FakeModel(0.82)
    is_known, label, conf, summary = bench.classify_candidate(img, cand)
    assert bench.item_model.seen_color
    assert is_known and label == "lip_balm" and conf == pytest.approx(0.82)
    assert "등록 물품" in summary and "82%" in summary

    bench.item_model = FakeModel(0.32)
    is_known, label, conf, summary = bench.classify_candidate(img, cand)
    assert not is_known and label == "lip_balm" and conf == pytest.approx(0.32)
    assert "미확인 물체" in summary and "32%" in summary


def test_inspect_enables_scan_only_for_unknown_object():
    bench = scan.Bench.__new__(scan.Bench)
    bench.session = RealSession()
    bench.check_mount = lambda: None
    bench.settled_width = lambda: 40.
    bench.move_to_tray_scan = lambda _w: None
    bench.current_waypoint = lambda: scan.JointWaypoint([0.] * 6, np.zeros(6), 0)
    cand = SimpleNamespace(pixel_bbox=(10, 10, 50, 50))
    bench.observe = lambda **_: (np.zeros((100, 100, 3), np.uint8), None, np.eye(4), (np.array([0., 0., 1.]), 0.), .002, cand)

    bench.classify_candidate = lambda *_: (True, "lip_balm", 0.96, "등록 물품: lip_balm (96%)")
    bench.inspect()
    state_known = bench.session.snapshot()
    assert state_known["status"] == "ready"
    assert not state_known["can_scan"]
    assert "lip_balm" in state_known["classification"]

    bench.classify_candidate = lambda *_: (False, "car_key", 0.16, "미확인 물체 · 최고 유사 car_key (16%)")
    bench.inspect()
    state_unknown = bench.session.snapshot()
    assert state_unknown["status"] == "ready"
    assert state_unknown["can_scan"]
    assert "미확인 물체" in state_unknown["classification"]


def test_workcell_models_all_four_drawer_table_corner_posts():
    from return_selection_dev.unknown_object_sim import scene

    wc = scene.Workcell()
    boxes = wc.boxes()
    post_names = (
        "drawer_post_back_near",
        "drawer_post_back_far",
        "drawer_post_front_near",
        "drawer_post_front_far",
    )
    for name in post_names:
        assert name in boxes
        center, size, group = boxes[name]
        assert group == "drawer_table"
        np.testing.assert_allclose(size, [0.04, 0.04, 0.27])
        np.testing.assert_allclose(center[2] - size[2] / 2., wc.support_top_z)
        np.testing.assert_allclose(center[2] + size[2] / 2., wc.support_top_z + 0.27)


def test_build_scan_world_raises_drawer_table_and_blocks_corner_posts():
    from return_selection_dev.unknown_object_sim import scene

    wc = scene.Workcell()
    world = scan.build_scan_world(wc)
    # Point at Z=+20 mm over the drawer table (above physical -35 mm top) is now inside the raised safety top.
    over_drawer = np.array([[0.40, -0.47, 0.020]])
    assert world.distance(over_drawer)[0] < 0.0
    # Gap between main_table (-0.325) and locker_support (-0.340) is bridged.
    in_gap = np.array([[0.40, -0.332, 0.010]])
    assert world.distance(in_gap)[0] < 0.0
    # Foreground corner post near main table (+X, +Y) at Z=+200 mm is blocked.
    front_near_post = np.array([[0.905, -0.360, 0.200]])
    assert world.distance(front_near_post)[0] < 0.0
    # Point safely above the raised drawer table (+80 mm) remains clear.
    above_drawer = np.array([[0.40, -0.47, 0.080]])
    assert world.distance(above_drawer)[0] >= 0.045


def test_compute_place_poses_centers_object_on_unknown_bin_with_release_gap():
    from return_selection_dev.unknown_object_sim import scene

    wc = scene.Workcell()
    zone = wc.zone
    zone_c = zone.center()
    # Pick TCP offset +10 mm in X from object centroid, 42 mm above tray floor (Z=24 mm).
    floor = (np.array([0., 0., 1.]), -0.024)
    obj_xy = np.array([0.325, 0.000])
    pick_T = np.eye(4)
    pick_T[:3, :3] = np.diag([1., -1., -1.])
    pick_T[:3, 3] = [0.335, 0.000, 0.066]

    above, target = scan.compute_place_poses(pick_T, obj_xy, floor, zone)
    np.testing.assert_allclose(target[:2], (zone_c[:2] + np.array([0.010, 0.0])) * 1000., atol=1e-3)
    expected_z_mm = (zone_c[2] + scan.PLACE_RELEASE_GAP_M + 0.042) * 1000.
    assert target[2] == pytest.approx(expected_z_mm, abs=1e-3)
    assert above[:2] == pytest.approx(target[:2], abs=1e-3)
    assert above[2] == pytest.approx(max(expected_z_mm + scan.PLACE_APPROACH_HEIGHT_M * 1000., scan.PLACE_MIN_ABOVE_Z_M * 1000.), abs=1e-3)

    # 90 deg yaw rotates the +10 mm X offset to +10 mm Y while keeping object center at zone center.
    _, target_90 = scan.compute_place_poses(pick_T, obj_xy, floor, zone, yaw_offset_deg=90.)
    np.testing.assert_allclose(target_90[:2], (zone_c[:2] + np.array([0.0, 0.010])) * 1000., atol=1e-3)
    assert target_90[2] == pytest.approx(expected_z_mm, abs=1e-3)


def test_lift_picks_carries_places_at_bin_center_and_returns_home(monkeypatch):
    from return_selection_dev.unknown_object_sim import scene

    bench = scan.Bench.__new__(scan.Bench)
    bench.workcell = scene.Workcell()
    bench.geometry = None
    bench.world = None
    bench.place_world = None
    bench.sim_mount = np.eye(4)
    bench.session = RealSession()
    bench.session.update(status="complete", can_lift=True)
    bench.session.start_lift()
    bench.home = [200., -30., 170., 0., 175., 90.]
    bench.floor = (np.array([0., 0., 1.]), -0.024)
    bench.candidate = SimpleNamespace(centroid=np.array([0.325, 0.0, 0.066]), height_m=0.084)
    bench.object_box = (np.array([0.325, 0.0, 0.066]), np.array([0.03, 0.03, 0.084]))
    pick_T = np.eye(4)
    pick_T[:3, :3] = np.diag([1., -1., -1.])
    pick_T[:3, 3] = [0.325, 0.0, 0.066]
    bench.plan = SimpleNamespace(T_tcp=pick_T, grip_width_m=0.028, open_width_m=0.048)

    events = []
    widths = iter([48., 28., 28., 28., 28., 48.])
    bench.check_mount = lambda: None
    bench.observe = lambda **_: None
    bench.validate_same = lambda *_: None
    bench.settled_width = lambda: next(widths)
    bench.check_joint_path = lambda *_: None
    bench.current_waypoint = lambda: scan.JointWaypoint(bench.home, np.zeros(6), 2)

    def move_joint(target, width_mm, obstacle=None, *, planned=None, previous=None):
        events.append(("movej", [round(v, 1) for v in target[:3]], round(width_mm, 1)))

    bench.move_joint = move_joint

    class FakeArm:
        def tcp(self):
            return bench.home, 2

        def require_path_start(self, _):
            pass

        def camera_ik_options(self, dest, current, solutions):
            return [((1., 1.), solutions[0], np.zeros(6))]

        def check_segments(self, start, destinations, deadline):
            events.append(("check_seg", len(destinations)))
            return True

        def move(self, dest, *, speed_mm_s):
            events.append(("movel", [round(v, 1) for v in dest[:3]], speed_mm_s))

        def gripper(self, cmd):
            if cmd in ("c",) or cmd.isdigit():
                events.append(("grip", cmd))

    bench.arm = FakeArm()
    monkeypatch.setitem(sys.modules, "track_card", SimpleNamespace(angular_error=lambda *_: 0.))
    monkeypatch.setitem(sys.modules, "track_card_v4", SimpleNamespace(verify_move_arrival=lambda *_: None))
    monkeypatch.setattr(scan.time, "sleep", lambda *_: None)

    bench.lift()

    # Verify key sequence: pre-grasp -> grasp -> lift(+100mm) -> carry to bin center -> lower -> open -> retreat -> home
    movels = [e for e in events if e[0] == "movel"]
    movejs = [e for e in events if e[0] == "movej"]
    zone_c = bench.workcell.zone.center() * 1000.
    assert len(movels) == 4
    assert movels[0][1] == [325.0, 0.0, 66.0]            # grasp target
    assert movels[1][1] == [325.0, 0.0, 166.0]           # lift +100 mm
    assert movels[2][1][:2] == [round(zone_c[0], 1), round(zone_c[1], 1)]  # place at bin center
    assert movels[3][1][:2] == [round(zone_c[0], 1), round(zone_c[1], 1)]  # retreat straight up
    assert movels[3][1][2] > movels[2][1][2] + 100.
    assert movejs[0][1] == [325.0, 0.0, 166.0]           # pre-grasp (+APPROACH_HEIGHT_M)
    assert movejs[1][1][:2] == [round(zone_c[0], 1), round(zone_c[1], 1)]  # carry above bin
    assert movejs[2][1] == [200.0, -30.0, 170.0]         # return home
    state = bench.session.snapshot()
    assert state["status"] == "complete"
    assert not state["lift_started"]
    assert not state["can_lift"]
    assert bench.plan is None


def test_unknown_bin_store_extracts_outline_cloud_and_persists_records(tmp_path):
    from scripts.lab_unknown_bin_store import UnknownBinStore, extract_outline_and_cloud, unknown_bin_store_path

    # Build a synthetic L-shaped 3D point cloud sitting on floor Z=0.024 m.
    xs = np.linspace(0.30, 0.36, 20)
    ys = np.linspace(-0.02, 0.04, 20)
    zs = np.linspace(0.026, 0.074, 10)
    grid = np.array(np.meshgrid(xs, ys, zs)).T.reshape(-1, 3)
    l_shape = grid[(grid[:, 0] < 0.325) | (grid[:, 1] < 0.005)]
    floor = (np.array([0., 0., 1.]), -0.024)

    outline_mm, cloud_mm, dims_mm = extract_outline_and_cloud(l_shape, floor, max_cloud_points=300)
    assert len(outline_mm) >= 4
    assert len(cloud_mm) == 300
    assert dims_mm[0] == pytest.approx(60.0, abs=1.0)
    assert dims_mm[2] == pytest.approx(48.0, abs=1.0)

    db_path = tmp_path / "lab.sqlite3"
    store = UnknownBinStore(unknown_bin_store_path(db_path))
    rec = store.add_item(
        owner_id="jihwan",
        owner_name="유지환",
        task="CHECK_IN",
        classification="미확인 물체 · 등록 모델 미검출",
        outline_mm=outline_mm,
        cloud_mm=cloud_mm,
        dimensions_mm=dims_mm,
        grasp_plan={"grip_width_m": 0.028, "open_width_m": 0.048},
    )
    items = store.list_items()
    assert len(items) == 1
    assert items[0]["item_id"] == rec["item_id"]
    assert items[0]["owner_name"] == "유지환"
    assert items[0]["task"] == "CHECK_IN"
    assert items[0]["has_grasp_plan"] is True
    assert len(items[0]["cloud_mm"]) == 300
    assert len(items[0]["outline_mm"]) >= 4


def test_run_integrated_unknown_storage_speaks_tts_scans_places_and_logs(tmp_path, monkeypatch):
    from scripts.lab_unknown_bin_store import UnknownBinStore, unknown_bin_store_path

    db_path = tmp_path / "lab.sqlite3"
    spoken, panel_updates, order = [], [], []

    orig_store = scan.Bench.store_record_to_bin

    class FakeBench:
        def __init__(self, *a, **kw):
            self.floor = (np.array([0., 0., 1.]), -0.024)
            self.last_cloud = np.array([[0.32, 0.0, 0.03], [0.35, 0.0, 0.03], [0.35, 0.03, 0.07], [0.32, 0.03, 0.07]])
            self.last_crop = None
            self.last_classification = "미확인 물체 · 등록 모델 미검출"
            self.last_place_info = {"grip_width_m": 0.03, "open_width_m": 0.05}
            self.closed = False

        def detect_unknown_on_tray(self):
            order.append("detect")
            return True, SimpleNamespace(points_base=self.last_cloud), None, self.last_classification

        def scan(self):
            order.append("scan")

        def lift(self):
            order.append("lift")

        def store_record_to_bin(self, *, owner_id, owner_name, task, store):
            order.append("record")
            return orig_store(self, owner_id=owner_id, owner_name=owner_name, task=task, store=store)

        def close(self):
            self.closed = True

    monkeypatch.setattr(scan, "Bench", FakeBench)
    panel = SimpleNamespace(update=lambda **kw: panel_updates.append(kw))
    vision = SimpleNamespace(_source=object(), _item_model=object())
    res = scan.run_integrated_unknown_storage(
        object(), vision, np.eye(4), {},
        db_path=db_path, owner_id="soeun", owner_name="이소은", task="RETURN",
        panel=panel, tell=spoken.append,
    )
    assert res["detected"] and res["stored"]
    assert spoken == [scan.UNKNOWN_STORAGE_TTS]
    assert order == ["detect", "scan", "lift", "record"]
    assert any(u.get("step") == "unknown_scan" for u in panel_updates)
    assert any(u.get("step") == "unknown_store" for u in panel_updates)
    stored = UnknownBinStore(unknown_bin_store_path(db_path)).list_items()
    assert len(stored) == 1
    assert stored[0]["owner_name"] == "이소은" and stored[0]["task"] == "RETURN"


def test_compute_unknown_bin_camera_view_aims_rgb_camera_vertically_at_bin_center():
    from return_selection_dev.unknown_object_sim import geometry, grasp, robot, scene

    wc = scene.Workcell()
    mount = robot.load_hand_eye()
    q_home = np.array(scan.LAB_TRAY_SCAN_JOINTS, float)
    T_flange_home = robot.flange_pose(q_home)
    T_tcp_home = grasp.tcp_pose_from_flange(T_flange_home)
    inv_grip = geometry.invert(grasp.tcp_pose_from_flange(np.eye(4)))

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
            T_flange = scan.as_matrix(destination) @ inv_grip
            sol = robot.solve_ik(T_flange, [current], tol_mm=1.0, tol_deg=0.5)
            if sol is None:
                return []
            q = sol[0]
            changes = np.abs(q - current)
            return [((float(np.max(changes)), float(np.linalg.norm(changes))), solutions[0], q)]

    cal_mm = mount.copy()
    cal_mm[:3, 3] *= 1000.0
    _, goal_joints = scan.compute_unknown_bin_camera_view(SimArm(), cal_mm, wc)
    T_cam = robot.flange_pose(np.asarray(goal_joints, float)) @ mount
    zone_c = wc.zone.center()
    np.testing.assert_allclose(T_cam[:2, 3], zone_c[:2], atol=0.003)
    np.testing.assert_allclose(T_cam[2, 3], zone_c[2] + scan.UNKNOWN_BIN_VIEW_HEIGHT_M, atol=0.003)
    np.testing.assert_allclose(T_cam[:3, 2], [0.0, 0.0, -1.0], atol=0.01)


def test_direct_script_execution_resolves_scripts_package_from_any_cwd():
    """Regression test: running lab_entry.py directly as a script (cwd=/tmp, sys.path[0]=scripts/) must resolve scripts.*."""
    import subprocess

    code = (
        "import sys; sys.path = ['/home/dbwlghks321/ws_cobot_pjt2/scripts'] + [p for p in sys.path if 'ws_cobot_pjt2' not in p]; "
        "import lab_entry; lab_entry.configure_imports(); "
        "from scripts.lab_unknown_scan import run_integrated_unknown_storage, compute_unknown_bin_camera_view; "
        "from scripts.lab_unknown_inspect import UnknownInspectController; "
        "print('SCRIPT_IMPORT_OK')"
    )
    proc = subprocess.run([sys.executable, "-c", code], cwd="/tmp", capture_output=True, text=True, check=True)
    assert "SCRIPT_IMPORT_OK" in proc.stdout


def test_detect_unknown_tucks_wide_gripper_and_join_first_fragments():
    from return_selection_dev.unknown_object_sim import perception

    # 1) Nearby fragments (8 mm apart) merge; separate objects (45 mm apart) stay rejected.
    floor = (np.array([0., 0., 1.]), -0.024)
    c1 = perception.Candidate("UNKNOWN", np.array([[0.320, 0.000, 0.035], [0.325, 0.002, 0.045]]),
                              (10, 10, 20, 20), np.array([0.322, 0.001, 0.040]), 0.021, 1.0,
                              np.array([[0.320, 0.0], [0.325, 0.0], [0.325, 0.005]]), np.array([0.005, 0.005, 0.01]))
    c2_near = perception.Candidate("UNKNOWN", np.array([[0.331, 0.001, 0.036], [0.335, 0.003, 0.046]]),
                                   (22, 10, 30, 20), np.array([0.333, 0.002, 0.041]), 0.022, 1.0,
                                   np.array([[0.331, 0.0], [0.335, 0.0], [0.335, 0.005]]), np.array([0.004, 0.005, 0.01]))
    c2_far = perception.Candidate("UNKNOWN", np.array([[0.380, 0.040, 0.036], [0.385, 0.042, 0.046]]),
                                  (60, 10, 70, 20), np.array([0.382, 0.041, 0.041]), 0.022, 1.0,
                                  np.array([[0.380, 0.04], [0.385, 0.04], [0.385, 0.045]]), np.array([0.005, 0.005, 0.01]))
    assert scan.join_first_fragments([c1, c2_near], floor) is not None
    assert scan.join_first_fragments([c1, c2_far], floor) is None

    # 2) Wide gripper (~108 mm after drawer pulse(2)) is narrowed to RG2_IDLE_OPENING (55 mm) before tray_scan.
    bench = scan.Bench.__new__(scan.Bench)
    grip_cmds, moved_widths = [], []
    widths = iter([108.0, 55.0])
    bench.check_mount = lambda: None
    bench.settled_width = lambda: next(widths)
    bench.arm = SimpleNamespace(gripper=grip_cmds.append)
    bench.move_to_tray_scan = moved_widths.append
    bench.observe = lambda **_: (_ for _ in ()).throw(RuntimeError("EMPTY"))
    is_unk, _, _, _ = bench.detect_unknown_on_tray()
    assert not is_unk
    assert grip_cmds == ["550"]
    assert moved_widths == [55.0]


def test_plan_fallback_top_grasp_computes_feasible_narrow_axis_grasp():
    wc = scan.scene.Workcell()
    geo = scan.robot.RobotGeometry()
    world = scan.build_scan_world(wc)
    mount = scan.robot.load_hand_eye()
    floor = (np.array([0.0, 0.0, 1.0]), -0.015)

    rng = np.random.default_rng(7)
    # 28 mm x 60 mm x 85 mm upright block on tray
    pts = np.column_stack((
        0.37 + rng.uniform(-0.014, 0.014, 400),
        0.00 + rng.uniform(-0.030, 0.030, 400),
        0.015 + rng.uniform(0.006, 0.085, 400),
    ))
    plan = scan.plan_fallback_top_grasp(pts, floor, scan.LAB_TRAY_SCAN_JOINTS, geo, world, mount)
    assert plan is not None
    assert 0.018 <= plan.grip_width_m <= 0.036
    assert plan.open_width_m > plan.grip_width_m
    assert plan.T_tcp[2, 2] == pytest.approx(-1.0, abs=1e-5)
    assert plan.contact_centers.shape == (2, 3)


def test_plan_fallback_top_grasp_skips_hollow_arc_and_front_shell():
    wc = scan.scene.Workcell()
    geo = scan.robot.RobotGeometry()
    world = scan.build_scan_world(wc)
    mount = scan.robot.load_hand_eye()
    floor = (np.array([0.0, 0.0, 1.0]), -0.015)

    rng = np.random.default_rng(0)
    theta = rng.uniform(0.0, 2.0 * np.pi, 1800)
    z = 0.015 + rng.uniform(0.005, 0.095, 1800)
    mask_arc = np.cos(theta) < 0.35
    arc_pts = np.column_stack((0.37 + 0.017 * np.cos(theta), 0.017 * np.sin(theta), z))[mask_arc]
    plan_arc = scan.plan_fallback_top_grasp(arc_pts, floor, scan.LAB_TRAY_SCAN_JOINTS, geo, world, mount)
    assert plan_arc is not None
    assert plan_arc.grip_width_m >= 0.028
    assert plan_arc.open_width_m >= 0.064

    # Single-view curved front shell (~6 mm deep in X, ~26 mm wide in Y, plus wider base): avoid 0 deg X thickness.
    front_shell = np.vstack((
        np.column_stack((0.380 + rng.uniform(-0.003, 0.003, 240), rng.uniform(-0.013, 0.013, 240), rng.uniform(0.045, 0.110, 240))),
        np.column_stack((0.388 + rng.uniform(-0.008, 0.008, 80), rng.uniform(-0.013, 0.013, 80), rng.uniform(0.022, 0.040, 80))),
    ))
    plan_shell = scan.plan_fallback_top_grasp(front_shell, floor, scan.LAB_TRAY_SCAN_JOINTS, geo, world, mount)
    assert plan_shell is not None
    assert plan_shell.grip_width_m >= 0.022
    assert abs(abs(plan_shell.yaw_deg) - 90.0) < 30.0


def test_prepare_scan_grasp_passes_view_dir_fallback_on_low_coverage(monkeypatch):
    bench = scan.Bench.__new__(scan.Bench)
    bench.session = RealSession()
    bench.center = np.array([0.38, 0.00, 0.06])
    bench.home = [195.0, -30.0, 165.0, 0.0, 175.0, 90.0]
    bench.floor = (np.array([0.0, 0.0, 1.0]), -0.015)
    bench.geometry = bench.workcell = bench.world = bench.sim_mount = None

    monkeypatch.setattr(scan.grasp, "plan_grasp", lambda *_a, **_kw: None)
    seen = {}
    contacts = np.array([[0.38, -0.013, 0.05], [0.38, 0.013, 0.05]])
    fallback_plan = SimpleNamespace(
        T_tcp=np.eye(4), grip_width_m=0.022, open_width_m=0.058,
        contact_centers=contacts, pad_patches=[contacts, contacts], fallback=True,
    )

    def fake_fallback(cloud_pts, floor, q_seed, geometry_obj, workcell_world, sim_mount, *, view_dir_xy=None):
        seen["view_dir_xy"] = view_dir_xy
        return fallback_plan

    monkeypatch.setattr(scan, "plan_fallback_top_grasp", fake_fallback)
    prepared, result = bench.prepare_scan_grasp(contacts, contacts, 0.35, 0.25, "단일 자세", np.zeros(6))
    assert prepared is fallback_plan
    assert result["can_lift"]
    assert seen["view_dir_xy"] is not None
    np.testing.assert_allclose(seen["view_dir_xy"], [0.185, 0.030], atol=1e-6)


def test_close_with_feedback_supports_fallback_width_margin():
    class FakeArm:
        def gripper(self, _cmd):
            pass

    widths = iter([39.5, 39.5])
    held = scan.close_with_feedback(FakeArm(), lambda: next(widths), 20.0, 58.0, upper_tol_mm=22.0)
    assert held == pytest.approx(39.5)
    with pytest.raises(RuntimeError, match="RG2"):
        scan.close_with_feedback(FakeArm(), lambda: 44.0, 20.0, 58.0, upper_tol_mm=22.0)
