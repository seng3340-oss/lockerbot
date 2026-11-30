"""Offline recording/fit/slot tests. No hardware clients or business DB writes."""
import copy
from dataclasses import replace
from datetime import datetime, timedelta, timezone
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from lockerbot_return_selection.drawer_recording import (
    analyze_recording, compensated_program, flange_fk, recorded_program, tcp_fk,
    resolve_shifted_joint_targets,
)
from lockerbot_return_selection.drawer_storage import plan_drawer_placement, placement_slot, held_tcp_height_mm


class RecordingTests(unittest.TestCase):
    def setUp(self):
        self.record = json.loads((ROOT/'drawer_teaching/recorded_motion.json').read_text())
        self.model = json.loads((ROOT/'drawer_teaching/m0609_joint_chain.json').read_text())

    def test_source_hash_and_all_47_steps_remain_intact(self):
        self.assertEqual(self.record['source_sha256'], hashlib.sha256((ROOT/'drawer_teaching/recorded_motion.txt').read_bytes()).hexdigest())
        self.assertEqual(list(range(1, 48)), [s['number'] for s in self.record['steps']])
        self.assertEqual(155., self.record['steps'][6]['delta_mm_zyz_deg'][0])

    def test_relative_motion_is_base_x_not_tcp_axis(self):
        result = analyze_recording(self.record, self.model)['levels']['1']
        a, b = result['closed_handle_tcp_base_mm'], result['recorded_open_handle_tcp_base_mm']
        self.assertAlmostEqual(155, b[0]-a[0]); self.assertEqual(a[1:], b[1:])

    def test_confirmed_160mm_corrects_both_regrasp_and_up_before_push(self):
        original = copy.deepcopy(self.record)
        analysis = analyze_recording(self.record, self.model)
        for level in (1, 2):
            opened = compensated_program(self.record, self.model, level=level, opening=True)
            closed = compensated_program(self.record, self.model, level=level, opening=False)
            self.assertEqual([160.], [s['delta_mm_zyz_deg'][0] for s in opened if 'delta_mm_zyz_deg' in s])
            self.assertEqual([-160.], [s['delta_mm_zyz_deg'][0] for s in closed if 'delta_mm_zyz_deg' in s])
            shifted = [s for s in closed if s['kind'] == 'MOVE_JOINT_TO_SHIFTED_TCP']
            self.assertEqual(2, len(shifted))
            for s in shifted:
                old = analysis['resolved_moves'][s['number']]['tcp_position_base_mm']
                new = s['target_position_base_mm']
                self.assertAlmostEqual(5, new[0]-old[0]); self.assertEqual(old[1:], new[1:])
                self.assertTrue(s['controller_ik_required']); self.assertNotIn('joint_deg', s)
            self.assertAlmostEqual(analysis['levels'][str(level)]['close_end_tcp_base_mm'][0],
                                   shifted[-1]['target_position_base_mm'][0]-160)
        self.assertEqual(original, self.record)

    def test_closing_up_is_not_lost_in_reversing_opening(self):
        result = analyze_recording(self.record, self.model)
        self.assertAlmostEqual(1.359, result['levels']['1']['up_displacement_base_mm'][2], places=3)
        self.assertAlmostEqual(4.201, result['levels']['2']['up_displacement_base_mm'][2], places=3)
        self.assertIn(18, [s['number'] for s in recorded_program(self.record, 1, False)])
        self.assertIn(41, [s['number'] for s in recorded_program(self.record, 2, False)])

    def test_fk_does_not_add_rotated_tool0_or_450mm_base_branch(self):
        q = self.record['steps'][1]['joint_deg']
        flange = flange_fk(q, self.model); tcp = tcp_fk(q, self.model, [0, 0, 250, 0, 0, 0])
        for i in range(3):
            self.assertAlmostEqual(flange[i][3]+flange[i][2]*.25, tcp[i][3])
        bad = copy.deepcopy(self.model); bad['flange'] = 'tool0'
        with self.assertRaises(ValueError): flange_fk(q, bad)
        with self.assertRaises(ValueError): flange_fk([0, 0, 160, 0, 0, 0], self.model)

    def test_controller_resolution_uses_actual_fk_and_rejects_wrong_ik(self):
        program = compensated_program(self.record, self.model, level=1, opening=False)
        calls = []
        # A known affine fake controller, distinct from the nominal robot model.
        def fk(q, tcp):
            calls.append(('FK', tcp))
            return [[1, 0, 0, q[0]/1000], [0, 1, 0, q[1]/1000],
                    [0, 0, 1, q[2]/1000], [0, 0, 0, 1]]
        def ik(target, seed, tcp):
            return [target[0][3]*1000, *seed[1:]]
        resolved = resolve_shifted_joint_targets(program, active_tcp_name='grip',
            controller_fk_tcp=fk, controller_ik_tcp=ik)
        changed = [s for s in resolved if s.get('controller_fk_checked')]
        self.assertEqual(2, len(changed))
        for step in changed:
            self.assertAlmostEqual(step['joint_seed_deg'][0]+5, step['joint_deg'][0])
            self.assertTrue(step['runtime_path_validation_required'])
        with self.assertRaises(ValueError):
            resolve_shifted_joint_targets(program, active_tcp_name='grip', controller_fk_tcp=fk,
                controller_ik_tcp=lambda target, seed, tcp: seed)
        with self.assertRaises(ValueError):
            resolve_shifted_joint_targets(program, active_tcp_name='pen', controller_fk_tcp=fk, controller_ik_tcp=ik)


class DrawerStorageTests(unittest.TestCase):
    def setUp(self):
        self.config = json.loads((ROOT/'drawer_storage_config.json').read_text())

    def plan(self, **kwargs):
        return plan_drawer_placement(self.config, level=1, item='car_key', **kwargs)

    def ready(self):
        self.config.update(base_frame='fixture_base', model_fk_checked_against_controller=True)
        self.config['drawers']['1'].update(open_front_floor_center_base_mm=[200, -460, -40],
            floor_anchor_confirmed=True, top_access_confirmed=True,
            opening_profile_confirmed=True, floor_anchor_opening_command_mm=160)
        self.config['tool']['geometry_confirmed'] = True
        self.config['held_item'].update(tcp_above_item_bottom_mm=10, confirmed=True, centered_grasp_confirmed=True)
        return self.plan()

    def test_missing_floor_is_not_invented_from_handle_or_160mm_stroke(self):
        plan = self.plan()
        self.assertIsNone(plan.floor_anchor_m); self.assertIsNone(plan.place_tcp_base_m)
        self.assertFalse(plan.geometry_ready)
        self.assertAlmostEqual(-.0805, plan.local_item_bottom_m[0])

    def test_gripper_body_and_error_are_included_in_center_bounds(self):
        plan = self.plan()
        self.assertAlmostEqual(.0565, plan.allowed_depth_center_m[0])
        self.assertAlmostEqual(.1045, plan.allowed_depth_center_m[1])
        self.assertAlmostEqual(-.04, plan.allowed_lateral_center_m[0])
        for depth in (56.5, 80.5, 104.5):
            plan = self.plan(depth_mm=depth, lateral_mm=39.)
            self.assertLessEqual(depth/1000+.083/2+.015, .161+1e-10)
            self.assertLessEqual(.039+.149/2+.015, .259/2+1e-10)
        with self.assertRaises(ValueError): self.plan(lateral_mm=41)
        with self.assertRaises(ValueError): self.plan(depth_mm=56)

    def test_tcp_height_uses_actual_held_item_bottom_datum_not_250mm(self):
        plan = self.ready()
        self.assertTrue(plan.geometry_ready)
        self.assertAlmostEqual(.1195, plan.place_tcp_base_m[0])
        self.assertAlmostEqual(-.028, plan.place_tcp_base_m[2])  # floor -40 + hold 10 + gap 2
        self.assertAlmostEqual(.05, plan.approach_tcp_base_m[2])  # bottom clears 60mm rim +20
        self.assertAlmostEqual(.078, plan.required_transfer_clearance_m)

    def test_shape_height_and_floor_collisions_are_rejected(self):
        self.config['items']['car_key']['height_mm'] = 70
        with self.assertRaises(ValueError): self.plan()
        self.setUp(); self.config['tool']['width_along_drawer_width_mm'] = 250
        with self.assertRaises(ValueError): self.plan()
        self.setUp(); self.ready(); self.config['tool']['lowest_point_below_tcp_mm'] = 15
        with self.assertRaises(ValueError): self.plan()

    def test_factory_connects_existing_slot_but_requires_live_empty_open_frame_and_clearance(self):
        plan = self.ready(); now = datetime(2026, 11, 30, tzinfo=timezone.utc)
        fields = dict(slot_id='drawer-key-slot', frame_id='fixture_base', now=now,
            valid_until=now+timedelta(seconds=3), verified_empty=True,
            open_drawer_locations=('drawer:main:level:1',), transfer_clearance_m=.08, controller_tcp_name='grip')
        slot = placement_slot(plan, **fields)
        self.assertEqual(plan.place_tcp_base_m, slot.place_pose.position)
        self.assertEqual('drawer:main:level:1', slot.location_id)
        for change in (dict(verified_empty=False), dict(valid_until=now), dict(open_drawer_locations=()),
                       dict(transfer_clearance_m=.05), dict(frame_id='camera'), dict(controller_tcp_name='pen')):
            with self.subTest(change=change), self.assertRaises(ValueError):
                placement_slot(plan, **(fields|change))
        with self.assertRaises(ValueError): placement_slot(replace(plan, blockers=('unconfirmed',)), **fields)

    def test_old_155mm_floor_anchor_is_not_used_for_new_160mm_opening(self):
        self.ready(); self.config['drawers']['1']['floor_anchor_opening_command_mm'] = 155
        self.assertFalse(self.plan().geometry_ready)

    def test_hold_datum_uses_pick_contact_not_unconfirmed_or_busy_grip(self):
        fields = dict(grip_detected=True, busy=False, at_pick_contact=True)
        self.assertEqual(10, held_tcp_height_mm([400, 0, 20, 0, 180, 0], 10, **fields))
        for change in (dict(grip_detected=False), dict(busy=True), dict(at_pick_contact=False)):
            with self.assertRaises(ValueError):
                held_tcp_height_mm([400, 0, 20, 0, 180, 0], 10, **(fields|change))

    def test_slot_runs_through_existing_store_executor_with_fake_driver_and_test_db(self):
        import test_item_transfer as fixtures
        from lockerbot_return_selection.selection import ItemSnapshot
        world = fixtures.ItemTransferTests()
        world.setUp(); self.addCleanup(world.doCleanups)
        self.ready()
        self.config['drawers']['1']['open_front_floor_center_base_mm'] = [680.5, 300, 188]
        plan = self.plan()
        slot = placement_slot(plan, slot_id='drawer-key-slot', frame_id='fixture_base', now=world.now,
            valid_until=world.now+timedelta(seconds=4), verified_empty=True,
            open_drawer_locations=('drawer:main:level:1',), transfer_clearance_m=.08, controller_tcp_name='grip')
        world.db.register_item('new-key', 'u1', '시험 차키', 'BELONGING', status='ON_TRAY',
            location='tray:1', observed_at=world.now-timedelta(minutes=1))
        row = next(r for r in world.db.list_items('u1') if r['item_id'] == 'new-key')
        item = ItemSnapshot.from_record(row)
        world.step = replace(world.step, operation='STORE_ITEM', item_id=item.item_id,
            source_location='tray:1', target_location=slot.location_id,
            place_pose=slot.place_pose, expected_updated_at=item.updated_at)
        world.context = replace(world.context, item=item, source_location='tray:1', slot=slot,
            observation=replace(world.observation, item_id=item.item_id))
        world.policy = replace(world.policy, clearance_m=.08)
        report = world.make().execute(world.step)
        self.assertTrue(report.status.success, report.status.message)
        row = next(r for r in world.db.list_items('u1') if r['item_id'] == 'new-key')
        self.assertEqual(('STORED', slot.location_id), (row['status'], row['location']))
        self.assertEqual(6, world.transport.moves)
        self.assertEqual(slot.location_id, world.confirmations[0][0])

    def test_import_does_not_load_ros_or_modbus(self):
        code = 'import sys; import lockerbot_return_selection.drawer_storage; assert "rclpy" not in sys.modules; assert "pymodbus" not in sys.modules'
        result = subprocess.run([sys.executable, '-c', code], cwd=ROOT, capture_output=True, text=True)
        self.assertEqual(0, result.returncode, result.stderr)


if __name__ == '__main__':
    unittest.main()
