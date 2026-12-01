"""Analyze the user's drawer recording and preview STORE geometry. No hardware."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path

from lockerbot_return_selection.drawer_recording import analyze_recording, compensated_program
from lockerbot_return_selection.drawer_storage import plan_drawer_placement


def main():
    root = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--level', type=int, choices=(1, 2), default=1)
    parser.add_argument('--item', default='car_key')
    parser.add_argument('--config', type=Path, default=root/'drawer_storage_config.json')
    parser.add_argument('--floor-candidate', type=Path, help='Preview only; never confirms the floor')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--summary', action='store_true', help='Print a compact result; --output still saves the full plan')
    args = parser.parse_args()
    config = json.loads(args.config.read_text())
    if args.floor_candidate:
        candidate = json.loads(args.floor_candidate.read_text())
        if candidate['level'] != args.level or candidate['opening_command_mm'] != config['command_extension_mm']:
            parser.error('바닥 관측의 서랍 층/개방량이 요청과 다릅니다.')
        drawer = config['drawers'][str(args.level)]
        drawer['open_front_floor_center_base_mm'] = candidate['open_front_floor_center_base_mm']
        drawer['floor_anchor_opening_command_mm'] = candidate['opening_command_mm']
        drawer['floor_anchor_confirmed'] = False
    recording = json.loads((root/'drawer_teaching/recorded_motion.json').read_text())
    model = json.loads((root/'drawer_teaching/m0609_joint_chain.json').read_text())
    analysis = analyze_recording(recording, model)
    placement = plan_drawer_placement(config, level=args.level, item=args.item)
    result = dict(recording_analysis=analysis, active_extension_mm=config['command_extension_mm'],
        opening_program=compensated_program(recording, model, level=args.level, opening=True,
                                           extension_mm=config['command_extension_mm']),
        placement=asdict(placement),
        closing_program=compensated_program(recording, model, level=args.level, opening=False,
                                           extension_mm=config['command_extension_mm']),
        workflow=['OPEN_DRAWER_ORIGINAL_155MM', 'CURRENT_TRAY_CV_PICK', 'VERIFY_GRIP',
                  'LIFT_ABOVE_RIM', 'DESCEND_INSIDE_DRAWER', 'RELEASE', 'VERIFY_DESTINATION',
                  'RETRACT_ABOVE_RIM', 'CLOSE_DRAWER_ORIGINAL_REGRASP_UP_MINUS_155MM'],
        robot_motion_enabled=False, item_actually_stored=False,
        original_source_preserved=True)
    text = json.dumps(result, ensure_ascii=False, indent=2)+'\n'
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True); args.output.write_text(text)
    if args.summary:
        print(json.dumps(dict(level=args.level, extension_mm=config['command_extension_mm'],
            handle_model_estimate_base_mm=analysis['levels'][str(args.level)]['recorded_open_handle_tcp_base_mm'],
            item_bottom_from_front_floor_mm=[v*1000 for v in placement.local_item_bottom_m],
            place_tcp_base_mm=None if placement.place_tcp_base_m is None else [v*1000 for v in placement.place_tcp_base_m],
            close_regrasp_and_up_shift_base_mm=[0, 0, 0], shifted_regrasp_ik_required=False,
            controller_fk_and_path_validation_required=True,
            geometry_ready=placement.geometry_ready, missing_fields=placement.blockers,
            robot_motion_enabled=False), ensure_ascii=False, indent=2))
    else:
        print(text, end='')


if __name__ == '__main__':
    main()
