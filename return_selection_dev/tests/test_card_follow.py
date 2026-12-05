"""카드 따라가기(scripts/card_tracker/card_follow.py): 추정·제어·합성 시뮬레이션과 lab_entry 연결(로봇·카메라 없음)."""

import math
from pathlib import Path
import sys
import types
import unittest
from dataclasses import replace
from unittest.mock import Mock, patch

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT / "scripts/card_tracker")]
import card_follow as cf
from track_card import angular_error
from track_card_v3 import CardPose
from track_card_v5 import make_approach_plan


def SP(**changes):
    """시뮬레이션 시험용: 실험 폴더에서 쓰던 빠른 값(150 mm/s, 40°/s, 손목 200 mm 안에서 회전), 한 단계 방식."""
    return cf.Params(**{"stage_mm": 0.0, "max_speed": 150.0, "max_ang_speed": 40.0, "rotate_within_mm": 200.0,
                        **changes})


def card_at(edge, inward=(1., 0., -0.1)):
    inward = np.asarray(inward, float) / np.linalg.norm(inward)
    normal = np.array([0.1, 0., 1.]) - 0.1 * inward
    return CardPose(np.asarray(edge, float), inward, normal / np.linalg.norm(normal), label="card")


def final_error(result, card, clock):
    truth = make_approach_plan(cf.SIM_VIEW, cf.CardPose(card.edge_at(clock.now()), card.inward, card.normal))
    return float(np.linalg.norm(np.array(result.stopped_pose[:3]) - np.array(truth.pre_grasp[:3])))


class PoseToolTests(unittest.TestCase):
    def test_tool_offset_round_trip(self):
        flange = [300., -40., 500., 20., 140., -60.]
        tcp = cf.pose_from(np.array([310., -20., 380.]), cf.to_rotation(flange) * Rotation.from_euler("z", 15, degrees=True))
        offset = cf.tool_offset(flange, tcp)
        moved = [320., 10., 450., 40., 100., -20.]
        expected = cf.tcp_from_flange(moved, offset)
        again = cf.tcp_from_flange(flange, offset)
        np.testing.assert_allclose(again[:3], tcp[:3], atol=1e-6)
        self.assertLess(angular_error(again, tcp), 1e-6)
        self.assertEqual(len(expected), 6)

    def test_history_interpolates_between_samples_and_refuses_old_or_far_future(self):
        history = cf.PoseHistory()
        history.add(0.0, [0., 0., 0., 0., 90., 0.])
        history.add(1.0, [100., 40., -20., 0., 90., 60.])
        mid = history.at(0.5)
        np.testing.assert_allclose(mid[:3], [50., 20., -10.], atol=1e-9)
        self.assertIsNotNone(history.at(-0.1))          # 첫 샘플 직전(0.15초 이내)은 첫 자세로
        self.assertIsNone(history.at(-0.5))
        self.assertIsNotNone(history.at(1.1))
        self.assertIsNone(history.at(1.5))


class FilterTests(unittest.TestCase):
    def test_recovers_a_clear_velocity_and_predicts_ahead(self):
        rng = np.random.default_rng(1)
        f = cf.PositionFilter(200.0, 3.0, 16.3)
        f.start(0.0, [0., 0., 0.])
        for k in range(1, 40):
            f.update(k * 0.1, [150. * k * 0.1, 0., 0.] + rng.normal(0, 3.0, 3))
        self.assertAlmostEqual(f.velocity[0], 150.0, delta=25.0)
        self.assertAlmostEqual(f.position_at(4.2, 1.0)[0], 150.0 * 4.2, delta=25.0)

    def test_noise_speed_of_a_still_card_is_not_used_for_prediction(self):
        rng = np.random.default_rng(2)
        f = cf.PositionFilter(400.0, 6.0, 16.3)
        f.start(0.0, [0., 0., 0.])
        for k in range(1, 60):
            f.update(k * 0.1, rng.normal(0, 6.0, 3))
        jitter = np.linalg.norm(f.position_at(f.t + 0.5, 0.5) - f.x[:3])
        self.assertLess(jitter, 0.5 * float(np.linalg.norm(f.velocity)) + 1e-9 + 20.0)
        self.assertLess(jitter, 20.0)

    def test_outlier_is_rejected_without_changing_state(self):
        f = cf.PositionFilter(800.0, 3.0, 16.3)
        f.start(0.0, [0., 0., 0.])
        for k in range(1, 15):
            f.update(k * 0.1, [0., 0., 0.])
        before = f.x.copy()
        ok, nis = f.update(1.5, [120., 0., 0.])
        self.assertFalse(ok)
        self.assertGreater(nis, 16.3)
        np.testing.assert_array_equal(f.x, before)

    def test_prediction_horizon_is_capped(self):
        f = cf.PositionFilter(800.0, 3.0, 16.3)
        f.start(0.0, [0., 0., 0.])
        f.x[3:] = [100., 0., 0.]
        f.P = np.diag([1.0] * 3 + [1.0] * 3)             # 속도가 확실한 상태
        self.assertAlmostEqual(f.position_at(10.0, 0.5)[0], 50.0)

    def test_speed_clip(self):
        f = cf.PositionFilter(800.0, 3.0, 1e9, speed_max=50.0)
        f.start(0.0, [0., 0., 0.])
        f.update(0.1, [500., 0., 0.])
        self.assertLessEqual(float(np.linalg.norm(f.velocity)), 50.0 + 1e-9)

    def test_stale_measurement_is_ignored_not_counted_as_a_reject(self):
        est = cf.CardEstimator(SP(), 1.0, card_at([700., 0., 200.]))
        self.assertEqual(est.update(0.5, card_at([700., 0., 200.])), (False, 0.0))
        self.assertEqual(est.rejects, 0)

    def test_estimator_blends_orientation_and_rejects_a_flipped_card(self):
        est = cf.CardEstimator(SP(), 0.0, card_at([700., 0., 200.]))
        self.assertTrue(est.update(0.1, card_at([700., 0., 200.], inward=(1., 0.2, -0.1)))[0])
        self.assertAlmostEqual(float(np.linalg.norm(est.inward)), 1.0)
        self.assertFalse(est.update(0.2, card_at([700., 0., 200.], inward=(-1., 0., 0.)))[0])
        self.assertEqual(est.rejects, 1)


class ControlTests(unittest.TestCase):
    params = SP()

    def test_speed_scale_ramps_down_while_the_card_is_unseen(self):
        p = SP()
        self.assertEqual(cf.speed_scale(0.0, p), 1.0)
        self.assertEqual(cf.speed_scale(p.slow_after_s, p), 1.0)
        self.assertAlmostEqual(cf.speed_scale(p.coast_s, p), p.min_scale)
        self.assertGreater(cf.speed_scale(0.5 * (p.slow_after_s + p.coast_s), p), p.min_scale)
        self.assertEqual(cf.speed_scale(10.0, p), p.min_scale)

    def test_servo_target_never_leads_the_tcp_by_more_than_the_limits(self):
        tcp = [500., 0., 300., 10., 90., 20.]
        far = [900., 200., 100., 120., 60., 150.]
        target = cf.servo_target(tcp, far, self.params)
        self.assertAlmostEqual(math.dist(tcp[:3], target[:3]), self.params.lead_mm, places=6)
        self.assertAlmostEqual(angular_error(tcp, target), self.params.lead_deg, delta=1e-6)
        near = [505., 0., 300., 10., 90., 21.]
        np.testing.assert_allclose(cf.servo_target(tcp, near, self.params)[:3], near[:3], atol=1e-9)

    def test_holding_commands_the_current_pose(self):
        tcp = [500., 0., 300., 10., 90., 20.]
        target = cf.servo_target(tcp, tcp, self.params)
        np.testing.assert_allclose(target[:3], tcp[:3], atol=1e-9)
        self.assertLess(angular_error(tcp, target), 1e-6)

    def test_stopping_margin_is_enforced(self):
        cf.check_stopping_margin(SP())
        with self.assertRaises(ValueError):
            cf.check_stopping_margin(SP(max_speed=400.0, accel=200.0, lead_mm=40.0))
        with self.assertRaises(ValueError):
            cf.check_stopping_margin(SP(max_ang_speed=120.0, ang_accel=100.0, lead_deg=15.0))

    def test_wrist_turns_late_as_the_goal_gets_close(self):
        plan = make_approach_plan(cf.SIM_VIEW, card_at([736., -6., 188.]))
        start = cf.to_rotation(cf.SIM_VIEW)
        far = cf.goal_pose(plan, start, [583.7, -5.3, 364.7, 0, 0, 0], self.params)
        near = cf.goal_pose(plan, start, [*plan.pre_grasp[:3], 0, 0, 0], self.params)
        self.assertLess(angular_error(far, cf.SIM_VIEW), 1.0)
        self.assertLess(angular_error(near, plan.pre_grasp), 1.0)
        immediately = cf.goal_pose(plan, start, [583.7, -5.3, 364.7, 0, 0, 0], replace(self.params, rotate_within_mm=0))
        self.assertLess(angular_error(immediately, plan.pre_grasp), 1.0)


class FollowSimulationTests(unittest.TestCase):
    def test_still_card_arrives_close_to_the_true_pre_grasp(self):
        result, arm, card, clock, _ = cf.run_simulation("still", SP())
        self.assertEqual(result.outcome, "ARRIVED")
        self.assertLess(final_error(result, card, clock), 12.0)

    def test_moving_card_is_followed_to_the_card_final_position(self):
        result, arm, card, clock, _ = cf.run_simulation("moving", SP())
        self.assertEqual(result.outcome, "ARRIVED")
        followed = final_error(result, card, clock)
        first = make_approach_plan(cf.SIM_VIEW, cf.CardPose(card.edge_at(0.0), card.inward, card.normal))
        truth = make_approach_plan(cf.SIM_VIEW, cf.CardPose(card.edge_at(clock.now()), card.inward, card.normal))
        fixed = float(np.linalg.norm(np.array(first.pre_grasp[:3]) - np.array(truth.pre_grasp[:3])))
        self.assertGreater(fixed, 40.0)             # 한 번만 보고 가면 이만큼 빗나간다
        self.assertLess(followed, 15.0)

    def test_following_has_no_stop_and_look_pauses(self):
        result, arm, card, clock, _ = cf.run_simulation("moving", SP())
        times = [item[0] for item in arm.published]
        gaps = np.diff(times)
        self.assertLess(float(np.max(gaps)), 0.15)           # 목표가 끊기지 않고 계속 발행된다
        self.assertGreater(len(times), 40)

    def test_every_published_target_stays_within_the_lead_of_the_tcp(self):
        result, arm, card, clock, _ = cf.run_simulation("moving", SP())
        params = SP()
        for _, target, tcp, _scale in arm.published:
            self.assertLessEqual(math.dist(target[:3], tcp[:3]), params.lead_mm + 1e-6)
            self.assertLessEqual(angular_error(target, tcp), params.lead_deg + 1e-6)

    def test_prediction_and_latency_compensation_reduce_the_error(self):
        fast = SP(follow_radius_mm=400.0, max_seconds=30.0, still_mm_s=40.0)
        errors = {}
        for name, params in (("on", fast), ("off", replace(fast, horizon_max_s=0.0, command_delay_s=0.0))):
            world = cf.build_simulation("moving", params, latency_s=0.25)
            clock, arm, perception, card, calibration, first = world
            card.motion = lambda t: np.array([0.0, 120.0 * min(t, 2.0), 0.0])
            result = cf.follow(arm, perception, cf.SIM_VIEW, first, calibration, params, clock, cf.RunLog(None),
                               say=lambda *_: None)
            self.assertEqual(result.outcome, "ARRIVED", name)
            errors[name] = final_error(result, card, clock)
        self.assertLess(errors["on"], errors["off"])

    def test_losing_the_card_far_away_holds_then_stops_without_arriving(self):
        result, arm, card, clock, _ = cf.run_simulation("lost_far", SP())
        self.assertEqual(result.outcome, "LOST_CARD")
        self.assertGreater(result.final_error_mm, 0.0)           # 목표에 도달하지 못하고 멈춘다
        last_time, last_target, last_tcp, _scale = arm.published[-1]
        self.assertLess(math.dist(last_target[:3], last_tcp[:3]), 1e-6)       # 마지막 명령은 제자리 유지

    def test_losing_the_card_close_to_the_goal_continues_blind_to_the_last_estimate(self):
        result, arm, card, clock, _ = cf.run_simulation("lost_near", SP())
        self.assertEqual(result.outcome, "ARRIVED")
        self.assertGreater(result.max_lost_s, SP().coast_s)
        self.assertLess(final_error(result, card, clock), 15.0)

    def test_slow_camera_like_the_real_log_does_not_flap_between_track_and_hold(self):
        result, arm, card, clock, _ = cf.run_simulation("slow_camera", SP())
        self.assertEqual(result.outcome, "ARRIVED")
        self.assertLess(final_error(result, card, clock), 25.0)
        self.assertGreaterEqual(result.accepted, 2)
        old = replace(SP(), coast_s=0.4, hold_limit_s=0.6, predict_min_hz=0.0)
        self.assertEqual(cf.run_simulation("slow_camera", old)[0].outcome, "LOST_CARD")      # 이전 설정은 실제 로그처럼 실패

    def test_slow_observations_turn_velocity_prediction_off(self):
        est = cf.CardEstimator(SP(), 0.0, card_at([700., 0., 200.]))
        for k in range(6):
            est.note_arrival(k * 0.6)
        self.assertLess(est.rate_hz(), SP().predict_min_hz)
        self.assertFalse(est.predicting())
        for k in range(6):
            est.note_arrival(10.0 + k * 0.1)
        self.assertTrue(est.predicting())

    def test_robot_that_ignores_the_stream_is_detected_and_stopped(self):
        result, arm, card, clock, _ = cf.run_simulation("no_motion", SP())
        self.assertEqual(result.outcome, "NO_MOTION")
        self.assertLess(clock.now(), SP().no_motion_s + 2.0)
        last_time, last_target, last_tcp, _scale = arm.published[-1]
        self.assertLess(math.dist(last_target[:3], last_tcp[:3]), 1e-6)

    def test_holding_is_not_mistaken_for_no_motion(self):
        result, *_ = cf.run_simulation("lost_far", SP())
        self.assertEqual(result.outcome, "LOST_CARD")

    def test_displaced_card_aborts(self):
        result, *_ = cf.run_simulation("jump", SP(follow_radius_mm=150.0))
        self.assertIn(result.outcome, ("CARD_JUMPED", "CARD_MOVED_FAR"))

    def test_large_card_move_still_arrives_without_radius_limit(self):
        params = SP(max_seconds=30.0)
        self.assertIsNone(params.follow_radius_mm)
        clock, arm, perception, card, calibration, first = cf.build_simulation("moving", params)
        card.motion = lambda t: np.array([0.0, 100.0 * min(t, 2.2), 0.0])  # 220 mm (> 기존 150 mm)
        result = cf.follow(arm, perception, cf.SIM_VIEW, first, calibration, params, clock, cf.RunLog(None),
                           say=lambda *_: None)
        self.assertEqual(result.outcome, "ARRIVED")

    def test_slow_ticks_abort_immediately(self):
        result, *_ = cf.run_simulation("stall", SP())
        self.assertEqual(result.outcome, "TICK_STALL")
        self.assertLessEqual(result.ticks, 2)

    def test_time_limit_aborts(self):
        result, *_ = cf.run_simulation("still", SP(max_seconds=0.5))
        self.assertEqual(result.outcome, "TIMEOUT")

    def test_shadow_mode_never_arrives_and_runs_for_the_time_limit(self):
        result, arm, *_ = cf.run_simulation("moving", SP(shadow=True, max_seconds=1.0))
        self.assertEqual(result.outcome, "SHADOW_DONE")

    def test_out_of_range_replan_aborts(self):
        with patch("card_follow.make_approach_plan", side_effect=[make_approach_plan(cf.SIM_VIEW, card_at([736., -6., 188.])), None]):
            result, *_ = cf.run_simulation("still", SP())
        self.assertEqual(result.outcome, "OUT_OF_RANGE")

    def test_never_touches_the_gripper(self):
        clock, arm, perception, card, calibration, first = cf.build_simulation("moving", SP())
        arm.gripper = Mock()
        cf.follow(arm, perception, cf.SIM_VIEW, first, calibration, SP(), clock, cf.RunLog(None), say=lambda *_: None)
        arm.gripper.assert_not_called()


class StuckRotationTests(unittest.TestCase):
    def test_rotation_only_stall_is_detected(self):
        clock, arm, perception, card, calibration, first = cf.build_simulation("still", SP())
        original = arm.integrate

        def stop_rotating(dt):
            before = list(arm.tcp)
            original(dt)
            if cf.angular_error(before, arm.tcp) > 0 and math.dist(before[:3], arm.target[:3]) < 6.0:
                arm.tcp = before                       # 실측처럼: 목표 5 mm 앞에서 회전이 멈춤
        clock.hooks[clock.hooks.index(original)] = stop_rotating
        result = cf.follow(arm, perception, cf.SIM_VIEW, first, calibration, SP(), clock, cf.RunLog(None),
                           say=lambda *_: None)
        self.assertIn(result.outcome, ("NO_MOTION", "BLIND_TIMEOUT"))


class WristTests(unittest.TestCase):
    def test_flipped_normal_does_not_flip_the_estimate(self):
        est = cf.CardEstimator(SP(), 0.0, card_at([700., 0., 200.]))
        before = est.normal.copy()
        flipped = card_at([700., 0., 200.])
        flipped = cf.CardPose(flipped.edge, flipped.inward, -flipped.normal, label="card")
        self.assertTrue(est.update(0.1, flipped)[0])
        self.assertGreater(float(np.dot(est.normal, before)), 0.99)

    def test_keep_roll_picks_the_finger_orientation_near_the_previous_goal(self):
        from track_card_v3 import opposite_grasp_roll
        plan = make_approach_plan(cf.SIM_VIEW, card_at([736., -6., 188.]))
        other = opposite_grasp_roll(plan)
        kept = cf.keep_roll(other, cf.to_rotation(plan.pre_grasp))
        self.assertLess(angular_error(kept.pre_grasp, plan.pre_grasp), 1.0)
        self.assertIs(cf.keep_roll(plan, None), plan)

    def test_two_stage_stream_keeps_the_wrist_still_and_stops_short_of_the_card(self):
        params = SP(stage_mm=100.0)
        result, arm, card, clock, _ = cf.run_simulation("moving", params)
        self.assertEqual(result.outcome, "ARRIVED")
        for _, target, tcp, _scale in arm.published:
            self.assertLess(angular_error(target, cf.SIM_VIEW), 1.0)      # 스트림 중 손목 방향은 카드 확인 자세 그대로
        truth = make_approach_plan(cf.SIM_VIEW, cf.CardPose(card.edge_at(clock.now()), card.inward, card.normal))
        gap = math.dist(result.stopped_pose[:3], truth.pre_grasp[:3])
        self.assertAlmostEqual(gap, 100.0, delta=params.arrive_mm + 15.0)     # 접근점에서 약 100 mm 앞에서 멈춘다


class ProjectDefaultsTests(unittest.TestCase):
    def test_project_defaults_are_the_values_tested_on_the_robot_and_still_arrive(self):
        p = cf.Params()
        self.assertEqual((p.max_speed, p.max_ang_speed, p.rotate_within_mm, p.stage_mm), (40.0, 15.0, 400.0, 80.0))
        cf.check_stopping_margin(p)
        result, *_ = cf.run_simulation("still", replace(p, max_seconds=30.0))
        self.assertEqual(result.outcome, "ARRIVED")


import lab_entry as lab  # noqa: E402


class LabEntryFollowTests(unittest.TestCase):
    """lab_entry.LabMotion.store_badge / follow_card 의 연결(로봇·카메라·ROS 없이 Mock)."""

    view = [583.7, -5.3, 364.7, 179.7, -148.6, -89.5]
    approach, grasp, retreat = [600.] * 6, [610.] * 6, [620.] * 6

    def motion(self):
        motion = object.__new__(lab.LabMotion)
        motion.teaching, motion.robot = {}, Mock()
        motion.card_holder, motion.card_user = Mock(), "jihwan"
        motion.card_holder.slot.return_value = types.SimpleNamespace(pre_place=types.SimpleNamespace(posx=[0.] * 6))
        motion.card_reach_mm, motion.soft_grip = 0., False
        motion.choose_card_route = Mock(return_value=(self.approach, self.grasp, self.retreat))
        motion.enter_card, motion.insert_card = Mock(), Mock()
        motion.card_via_tray = Mock()
        motion.card_vision, motion.card_calibration, motion.card_label = Mock(), np.eye(4), "jihwan_card"
        motion.card_follow_params = None
        return motion

    def store(self, motion, tracker):
        module = types.SimpleNamespace(make_approach_plan=Mock(return_value=Mock(pre_grasp=self.approach)),
                                       GRIPPER_SETTLE_SECONDS=2.)
        with patch.dict(sys.modules, {"track_card_v5": module}), patch.object(lab.time, "sleep"):
            motion.store_badge(tracker, self.view, Mock(), 0.)

    def test_follow_off_keeps_the_old_route_from_the_view(self):
        motion, tracker = self.motion(), Mock()
        motion.card_follow = False
        motion.follow_card = Mock()
        self.store(motion, tracker)
        motion.follow_card.assert_not_called()
        tracker.move_camera_view.assert_called_once_with(
            self.view, self.approach,
            speed_deg_s=lab.CARD_APPROACH_ROTATE_SPEED_DEG_S,
            accel_deg_s2=lab.CARD_APPROACH_ROTATE_ACCEL_DEG_S2,
        )

    def test_follow_result_is_used_and_moves_from_where_the_stream_stopped(self):
        motion, tracker = self.motion(), Mock()
        motion.card_follow = True
        stopped = [650., 0., 300., 0., 90., 0.]
        tracker.tcp.return_value = (stopped, 2)
        new = ([700.] * 6, [710.] * 6, [720.] * 6)
        motion.follow_card = Mock(return_value=new)
        self.store(motion, tracker)
        tracker.move_camera_view.assert_called_once_with(
            stopped, new[0],
            speed_deg_s=lab.CARD_APPROACH_ROTATE_SPEED_DEG_S,
            accel_deg_s2=lab.CARD_APPROACH_ROTATE_ACCEL_DEG_S2,
        )
        self.assertEqual(motion.enter_card.call_args.args[1:4], new)

    def test_follow_declined_falls_back_to_the_old_route(self):
        motion, tracker = self.motion(), Mock()
        motion.card_follow = True
        motion.follow_card = Mock(return_value=None)
        self.store(motion, tracker)
        tracker.move_camera_view.assert_called_once_with(
            self.view, self.approach,
            speed_deg_s=lab.CARD_APPROACH_ROTATE_SPEED_DEG_S,
            accel_deg_s2=lab.CARD_APPROACH_ROTATE_ACCEL_DEG_S2,
        )

    def follow_card(self, mode=1, outcome="ARRIVED", preflight=(True,), params=None):
        motion, tracker = self.motion(), Mock()
        motion.card_follow_params = params
        tracker.check_segments.side_effect = list(preflight)
        tracker.tcp.return_value = ([650.] * 6, 2)
        stream = Mock()
        result = cf.FollowResult(outcome, plan=Mock())
        target = CardPose(np.array([736., -6., 188.]), np.array([1., 0., 0.]), np.array([0., 0., 1.]))
        plan = Mock(pre_grasp=[676., -6., 188., 0., 90., 0.])
        with patch.object(cf, "robot_mode", return_value=mode), patch.object(cf, "ServolStream", return_value=stream), \
                patch.object(cf, "follow", return_value=result) as follow, patch.object(cf, "RunLog"):
            try:
                value = motion.follow_card(tracker, self.view, target, plan, self.approach)
            except RuntimeError as error:
                value = error
        return value, motion, tracker, stream, follow

    def test_not_autonomous_declines_without_streaming(self):
        value, motion, tracker, stream, follow = self.follow_card(mode=0)
        self.assertIsNone(value)
        follow.assert_not_called()

    def test_arrived_stops_the_stream_and_rechooses_the_route_from_there(self):
        value, motion, tracker, stream, follow = self.follow_card()
        self.assertEqual(value, (self.approach, self.grasp, self.retreat))
        stream.end.assert_called_once()
        motion.card_vision.follow_perception.return_value.stop.assert_called_once()
        self.assertEqual(follow.call_args.args[5].stage_mm, lab.CARD_FOLLOW_STAGE_MM)

    def test_singular_center_card_switches_to_the_wrist_fixed_approach(self):
        from track_card_v2 import PathRejected
        value, motion, tracker, stream, follow = self.follow_card(
            preflight=(PathRejected("J5 8.9° → 7.2°"), True),
            params=cf.Params(stage_mm=0.0),
        )
        self.assertEqual(follow.call_args.args[5].stage_mm, lab.CARD_FOLLOW_STAGE_MM)

    def test_both_paths_rejected_declines(self):
        from track_card_v2 import PathRejected
        value, *_ , follow = self.follow_card(
            preflight=(PathRejected("a"), PathRejected("b")),
            params=cf.Params(stage_mm=0.0),
        )
        self.assertIsNone(value)
        follow.assert_not_called()

    def test_aborted_follow_returns_to_the_view_and_raises(self):
        for outcome in ("LOST_CARD", "NEAR_SINGULAR", "JOINT_LIMIT", "OUT_OF_RANGE"):
            value, motion, tracker, stream, follow = self.follow_card(outcome=outcome)
            self.assertIsInstance(value, lab.CardRetry)
        value, motion, tracker, stream, follow = self.follow_card(outcome="LOST_CARD")
        self.assertIsInstance(value, RuntimeError)
        stream.end.assert_called_once()
        tracker.move_camera_view.assert_called_once_with([650.] * 6, self.view)

    def test_command_line_turns_follow_on_by_default(self):
        parser_source = Path(lab.__file__).read_text()
        self.assertIn('"--no-card-follow"', parser_source)
        self.assertIn("motion.card_follow = not args.no_card_follow", parser_source)


class ServolStreamTests(unittest.TestCase):
    def fake(self, topics, subscribers):
        message = types.ModuleType("dsr_msgs2.msg")
        message.ServolStream = type("ServolStream", (), {})
        package = types.ModuleType("dsr_msgs2")
        package.msg = message
        publisher = Mock()
        publisher.get_subscription_count.return_value = subscribers
        robot = Mock()
        robot.node.get_topic_names_and_types.return_value = topics
        robot.node.create_publisher.return_value = publisher
        robot.tcp.return_value = ([0., 0., 150., 0., 0., 0.], 2)
        robot.flange.return_value = [0., 0., 0., 0., 0., 0.]
        return {"dsr_msgs2": package, "dsr_msgs2.msg": message}, robot, publisher

    def test_publishes_vel_acc_from_params_and_refuses_without_a_subscriber(self):
        modules, robot, publisher = self.fake([("/dsr01/dsr_controller2/servol_stream", ["dsr_msgs2/msg/ServolStream"])], 1)
        with patch.dict(sys.modules, modules):
            stream = cf.ServolStream(robot)
            stream.publish_servol([1., 2., 3., 4., 5., 6.], cf.Params(), 0.5)
        message = publisher.publish.call_args.args[0]
        self.assertEqual(message.vel, [20.0, 7.5])
        self.assertEqual(message.time, 0.0)
        modules, robot, _ = self.fake([("/dsr01/dsr_controller2/servol_stream", ["dsr_msgs2/msg/ServolStream"])], 0)
        with patch.dict(sys.modules, modules), patch.object(cf.time, "sleep"), \
                patch.object(cf.time, "monotonic", side_effect=[0.0, 10.0, 10.0, 10.0]), self.assertRaises(RuntimeError):
            cf.ServolStream(robot)

    def test_end_waits_for_the_arm_to_settle_without_a_quick_stop(self):
        modules, robot, _ = self.fake([("/x/servol_stream", ["dsr_msgs2/msg/ServolStream"])], 1)
        with patch.dict(sys.modules, modules):
            stream = cf.ServolStream(robot)
        robot.flange.return_value = [1., 2., 3., 0., 0., 0.]
        with patch("track_card_v4.stop_if_needed") as stop_if_needed:
            stream.end(sleep=lambda s: None)
        self.assertNotIn("move_stop", [c.args[0] for c in robot.request.call_args_list])
        stop_if_needed.assert_called_once_with(robot)


class SingularityGuardTests(unittest.TestCase):
    """실측: 손목 특이점 근처에서 servol 을 계속 보내면 알람 1908(velocity ff=-nan)로 보호 정지했다."""

    def run_with_j5(self, j5_values):
        clock, arm, perception, card, calibration, first = cf.build_simulation("still", SP())
        values = iter(j5_values)
        last = [None]

        def read_joints():
            last[0] = next(values, last[0])
            return [0., 0., 90., 0., last[0], 0.]

        arm.read_joints = read_joints
        return cf.follow(arm, perception, cf.SIM_VIEW, first, calibration, SP(), clock, cf.RunLog(None),
                         say=lambda *_: None), arm

    def test_entering_the_wrist_singularity_stops_the_stream_and_hands_over(self):
        result, arm = self.run_with_j5([60., 50., 40., 30., 20., 12.])
        self.assertEqual(result.outcome, "NEAR_SINGULAR")
        self.assertIsNotNone(result.plan)
        _, target, tcp, _ = arm.published[-1]
        self.assertLess(math.dist(target[:3], tcp[:3]), 1e-6)       # 마지막 명령은 제자리

    def test_entering_joint_limit_stops_the_stream_and_hands_over(self):
        clock, arm, perception, card, calibration, first = cf.build_simulation("still", SP())
        values = iter([90., 110., 130., 142.])
        last = [None]

        def read_joints():
            last[0] = next(values, last[0])
            return [0., 0., last[0], 0., 80., 0.]  # J3 한계 ±150° (여유 10° → 140°에서 정지)

        arm.read_joints = read_joints
        result = cf.follow(arm, perception, cf.SIM_VIEW, first, calibration, SP(), clock, cf.RunLog(None),
                           say=lambda *_: None)
        self.assertEqual(result.outcome, "JOINT_LIMIT")
        _, target, tcp, _ = arm.published[-1]
        self.assertLess(math.dist(target[:3], tcp[:3]), 1e-6)

    def test_far_from_the_singularity_it_still_arrives(self):
        result, _ = self.run_with_j5([80.])
        self.assertEqual(result.outcome, "ARRIVED")

    def test_store_badge_goes_back_says_so_and_retries_with_a_new_observation(self):
        motion = object.__new__(lab.LabMotion)
        motion.teaching, motion.robot, motion.card_user = {}, Mock(), "jihwan"
        motion.card_holder = Mock()
        motion.card_holder.slot.return_value = types.SimpleNamespace(pre_place=types.SimpleNamespace(posx=[0.] * 6))
        motion.card_via_tray, motion.insert_card = Mock(), Mock()
        motion.grab_card = Mock(side_effect=[lab.CardRetry("NEAR_SINGULAR"), None])
        motion.say, new_target = Mock(), object()
        motion.reacquire_card = Mock(return_value=new_target)
        tracker = Mock()
        tracker.tcp.return_value = ([1.] * 6, 2)
        motion.store_badge(tracker, [0.] * 6, object(), 0.)
        self.assertIn("다시 보여", motion.say.call_args.args[0])
        self.assertIs(motion.grab_card.call_args.args[2], new_target)
        motion.insert_card.assert_called_once()

    def test_retry_shows_the_camera_while_announcing_and_searching(self):
        import lab_web

        panel = lab_web.Panel()
        panel.update(phase="working", step="badge")
        seen = []
        motion = object.__new__(lab.LabMotion)
        motion.teaching, motion.robot, motion.card_user = {}, Mock(), "jihwan"
        motion.web_panel = panel
        motion.card_holder = Mock()
        motion.card_holder.slot.return_value = types.SimpleNamespace(pre_place=types.SimpleNamespace(posx=[0.] * 6))
        motion.card_via_tray, motion.insert_card = Mock(), Mock()
        motion.grab_card = Mock(side_effect=[lab.CardRetry("LOST_CARD"), None])
        motion.say = lambda text: seen.append(("say", panel.snapshot()["phase"]))
        motion.reacquire_card = lambda: seen.append(("search", panel.snapshot()["phase"]))
        tracker = Mock()
        tracker.tcp.return_value = ([1.] * 6, 2)
        motion.store_badge(tracker, [0.] * 6, object(), 0.)
        # 안내 음성이 끝나길 기다리는 동안에도 사용자는 카메라 화면을 보고 있어야 한다
        self.assertEqual(seen, [("say", "card_retry"), ("search", "card_retry")])
        self.assertEqual(panel.snapshot()["phase"], "working")

    def test_store_badge_gives_up_after_the_retry_limit(self):
        motion = object.__new__(lab.LabMotion)
        motion.teaching, motion.robot, motion.card_user = {}, Mock(), "jihwan"
        motion.card_holder = Mock()
        motion.card_holder.slot.return_value = types.SimpleNamespace(pre_place=types.SimpleNamespace(posx=[0.] * 6))
        motion.grab_card = Mock(side_effect=lab.CardRetry("LOST_CARD"))
        motion.say, motion.reacquire_card = Mock(), Mock()
        tracker = Mock()
        tracker.tcp.return_value = ([1.] * 6, 2)
        with self.assertRaises(RuntimeError):
            motion.store_badge(tracker, [0.] * 6, object(), 0.)
        self.assertEqual(motion.grab_card.call_count, lab.CARD_RETRY_MAX)
