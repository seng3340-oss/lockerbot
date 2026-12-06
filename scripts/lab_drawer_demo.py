"""Standalone drawer demo commands for video recording (no face/voice/card cycle required).

1. Space-clearing wall-push store (e.g. push candy_can + ear_phone_case in drawer 2, store car_key from tray):
       bash scripts/run_lockerbot_lab.sh --demo-push-store
       bash scripts/run_lockerbot_lab.sh --demo-push-store --level 2 --item car_key

2. Wall-adjacent press-and-pull retrieval (e.g. pull candy_can away from wall in drawer 2 and place on tray):
       bash scripts/run_lockerbot_lab.sh --demo-pull-retrieve
       bash scripts/run_lockerbot_lab.sh --demo-pull-retrieve --level 2 --item candy_can
3. Standalone real-time card follow & grasp (moves to card_view, tracks moving card, grasps it):
       bash scripts/run_lockerbot_lab.sh --demo-card-follow
       bash scripts/run_lockerbot_lab.sh --demo-card-follow --user jihwan --store
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
for _p in (str(ROOT), str(ROOT / "scripts")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import lab_entry as lab  # noqa: E402
lab.configure_imports()


def _setup_environment(args):
    lab.configure_imports()
    import numpy as np
    import lab_drawer_space as space
    from lab_entry_vision import LabVision
    from lab_model_layout import cabinet_positions
    from scripts.lab_unknown_scan import LAB_TRAY_SCAN_JOINTS
    from track_card import load_calibration
    from track_card_v5 import load_views

    poses = load_views(args.poses)
    calibration = load_calibration(args.calibration)
    floors = space.load_space(args.space_file)
    if args.level not in floors:
        raise RuntimeError(f"{args.level}층 서랍 바닥 교시가 {args.space_file}에 없습니다.")

    vision = LabVision(
        None,
        args.card_weights,
        args.item_weights,
        preview=not args.no_preview,
        load_face=False,
    )
    robot = lab.open_robot(args)
    try:
        # Never sweep to waiting pose; compute cabinet model directly from fixed 2F handle FK
        # and move straight to the verified tray_scan pose.
        robot.gripper(str(lab.RG2_IDLE_OPENING))
        closed_handle = robot.request("view_fk", pos=lab.DRAWERS[lab.MODEL_ANCHOR_LEVEL][0], ref=0).conv_posx
        teaching = cabinet_positions(closed_handle)
        tray_joints = [float(v) for v in LAB_TRAY_SCAN_JOINTS]
        tray_tcp = [float(v) for v in robot.request("view_fk", pos=tray_joints, ref=0).conv_posx]
        teaching["tray_scan"] = {"tcp": tray_tcp, "joints": tray_joints}
        motion = lab.LabMotion(robot, teaching, args.drawer_io)
        motion.soft_grip = not args.no_soft_grip
        motion.wall_push = args.mode == "push-store"

        current_q = np.asarray(robot.request("joints").pos, float)
        if float(np.max(np.abs(current_q - np.asarray(tray_joints, float)))) > 2.0:
            motion.taught("tray_scan")
        return robot, vision, poses, teaching, calibration, floors, motion
    except BaseException:
        vision.close()
        robot.close()
        raise


def run_push_store(args):
    robot, vision, poses, teaching, calibration, floors, motion = _setup_environment(args)
    try:
        motion.wall_push = True
        detections = lab.scan_with_retries(
            vision, robot, calibration, max_z_mm=lab.tray_ceiling(teaching),
        )
        print(f"[트레이 스캔] 감지 물품: {[d.label for d in detections]}", flush=True)
        if args.item:
            detections = [d for d in detections if d.label == args.item]
        if not detections:
            target_desc = f"'{args.item}'" if args.item else "등록 물품"
            raise RuntimeError(f"트레이에서 {target_desc}을(를) 찾지 못했습니다.")

        storage = None
        if args.save_db:
            import lab_dialog
            storage = lab.open_storage(args.db, args.user, lab_dialog.display_name(args.user))

        def save(label, kind, location):
            print(f"[수납 완료] {label} → {location}", flush=True)
            if storage is not None:
                lab.record_store(storage, args.user, label, kind, location)

        failures = motion.store_items_planned(
            detections,
            (args.level,),
            floors,
            vision,
            calibration,
            args.contact_z,
            save,
        ) or []
        if failures:
            print(f"[수납 미완료] {failures}", flush=True)
        else:
            print(f"[시연 완료] {args.level}층 공간 확보 수납을 마쳤습니다.", flush=True)
    except Exception:
        motion.recover_open_drawer(floors)
        raise
    finally:
        try:
            motion.taught("tray_scan")
        except Exception as err:  # noqa: BLE001
            print(f"[복귀 경고] 스캔 자세 이동 실패: {err}", flush=True)
        vision.close()
        robot.close()


def run_pull_retrieve(args):
    from lab_departure import Departure

    robot, vision, poses, teaching, calibration, floors, motion = _setup_environment(args)
    drawer_opened = False
    try:
        dep = Departure(motion, vision, calibration, floors, correction=args.contact_z)
        dep.prepare_tray()
        motion.drawer(args.level, True)
        drawer_opened = True
        dep.return_item(args.level, args.item)
        print(f"[시연 완료] {args.level}층 '{args.item}' 벽면 당겨 꺼내기를 마쳤습니다.", flush=True)
    finally:
        if drawer_opened:
            try:
                motion.drawer(args.level, False)
            except Exception as err:  # noqa: BLE001
                print(f"[서랍 닫기 복구] {err}", flush=True)
                motion.recover_open_drawer(floors)
        try:
            motion.taught("tray_scan")
        except Exception as err:  # noqa: BLE001
            print(f"[복귀 경고] 스캔 자세 이동 실패: {err}", flush=True)
        vision.close()
        robot.close()


def run_card_follow(args):
    import numpy as np
    import lab_card_holder
    from lab_entry_vision import LabVision
    from lab_model_layout import cabinet_positions, shifted_card_view
    from scripts.lab_unknown_scan import LAB_TRAY_SCAN_JOINTS
    from track_card import load_calibration
    from track_card_v5 import load_views

    poses = load_views(args.poses)
    calibration = load_calibration(args.calibration)
    holder = lab_card_holder.load_card_holder(lab_card_holder.DEFAULT_PATH) if args.store else None
    label = f"{args.user}_card"
    vision = LabVision(
        None,
        args.card_weights,
        args.item_weights,
        any_card_as=label if args.accept_any_card else None,
        preview=not args.no_preview,
        load_face=False,
    )
    robot = lab.open_robot(args)
    try:
        robot.gripper(str(lab.RG2_IDLE_OPENING))
        current, _ = robot.tcp()
        card_view = poses["card_view"]
        if args.card_view_dx or args.card_view_tilt:
            card_view = shifted_card_view(
                card_view, current, robot.flange(), calibration,
                dx_mm=args.card_view_dx, tilt_deg=args.card_view_tilt,
            )
        closed_handle = robot.request("view_fk", pos=lab.DRAWERS[lab.MODEL_ANCHOR_LEVEL][0], ref=0).conv_posx
        teaching = cabinet_positions(closed_handle)
        tray_joints = [float(v) for v in LAB_TRAY_SCAN_JOINTS]
        tray_tcp = [float(v) for v in robot.request("view_fk", pos=tray_joints, ref=0).conv_posx]
        teaching["tray_scan"] = {"tcp": tray_tcp, "joints": tray_joints}
        table_z = min(teaching[name]["tcp"][2] for name in ("tray_corner_a", "tray_corner_b"))

        motion = lab.LabMotion(robot, teaching, args.drawer_io)
        motion.soft_grip = not args.no_soft_grip
        motion.card_reach_mm = args.card_reach_mm
        motion.card_entry = "movej"
        motion.card_follow = True
        motion.card_vision = vision
        motion.card_calibration = calibration
        motion.card_holder = holder
        motion.card_user = args.user
        motion.card_label = label

        print(f"[카드 시연] 카드 관측 상공 자세로 이동합니다: {[round(v, 1) for v in card_view]}", flush=True)
        robot.move_camera_view(current, card_view)

        def reacquire_card():
            return vision.card_target(
                robot, calibration, label,
                min_edge_z_mm=table_z + lab.CARD_MIN_HEIGHT_ABOVE_TABLE_MM,
            )

        motion.reacquire_card = reacquire_card
        print(f"[카드 시연] '{label}' 카드를 카메라 앞에 들어 주세요. 카드를 움직이면 로봇이 따라가며 집습니다.", flush=True)
        target = reacquire_card()
        view, _ = robot.tcp()

        for attempt in range(1, lab.CARD_RETRY_MAX + 1):
            try:
                motion.grab_card(robot, view, target)
                break
            except lab.CardRetry as retry:
                if attempt == lab.CARD_RETRY_MAX:
                    raise RuntimeError(f"카드를 {attempt}번 시도했지만 집지 못했습니다({retry}).") from retry
                print(f"[카드 재시도 {attempt + 1}/{lab.CARD_RETRY_MAX}] {retry}", flush=True)
                target = reacquire_card()
                view, _ = robot.tcp()

        if args.store and holder is not None:
            slot = holder.slot(args.user)
            motion.card_via_tray(list(slot.pre_place.posx))
            motion.insert_card(slot)
            print(f"[카드 시연 완료] {args.user} 카드 꽂이에 보관했습니다.", flush=True)
        else:
            print("[카드 시연 완료] 카드 파지 완료! 카드를 손으로 잡은 뒤 Enter를 누르면 그리퍼를 엽니다.", flush=True)
            try:
                input()
            except EOFError:
                pass
            robot.gripper(str(lab.RG2_IDLE_OPENING))
    finally:
        vision.close()
        robot.close()


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("mode", choices=("push-store", "pull-retrieve", "card-follow"),
                        help="push-store: 2층 공간 확보 밀기 수납 | pull-retrieve: 2층 벽면 당겨 꺼내기 | card-follow: 카드 따라가기·집기")
    parser.add_argument("--level", type=int, choices=(1, 2), default=2, help="대상 서랍 층 (기본 2)")
    parser.add_argument("--item", default=None,
                        help="push-store: 특정 품목만 수납(생략 시 트레이 전체) | pull-retrieve: 꺼낼 품목(기본 candy_can)")
    parser.add_argument("--user", default="jihwan", help="사용자 ID (기본 jihwan)")
    parser.add_argument("--save-db", action="store_true", help="수납 결과를 SQLite DB에도 기록")
    parser.add_argument("--store", action="store_true", help="card-follow 시 파지 후 카드 꽂이까지 보관")
    parser.add_argument("--accept-any-card", action="store_true", help="card-follow 시 종류 무관 아무 출입증이나 추적")
    parser.add_argument("--card-view-dx", type=float, default=60.0)
    parser.add_argument("--card-view-tilt", type=float, default=15.0)
    parser.add_argument("--card-reach-mm", type=float, default=lab.CARD_REACH_MM)
    parser.add_argument("--db", type=Path, default=Path.home() / ".local/state/lockerbot/lab.sqlite3")
    parser.add_argument("--prefix", default="/dsr01/dsr_controller2")
    parser.add_argument("--drawer-io", choices=("controller", "tool"), default="controller")
    parser.add_argument("--contact-z", type=float, default=-10.0)
    parser.add_argument("--no-soft-grip", action="store_true")
    parser.add_argument("--no-preview", action="store_true", default=False)
    parser.add_argument("--space-file", type=Path, default=lab.SPACE_FILE)
    parser.add_argument("--poses", type=Path, default=lab.PERCEPTION_CONFIG / "handover_poses_v5.json")
    parser.add_argument("--calibration", type=Path, default=lab.PERCEPTION_CONFIG / "handover_hand_eye.json")
    parser.add_argument("--face-models", type=Path, default=lab.FACE_MODELS)
    parser.add_argument("--face-camera", default=None)
    parser.add_argument("--card-weights", type=Path, default=lab.CARD_WEIGHTS)
    parser.add_argument("--item-weights", type=Path, default=lab.ITEM_WEIGHTS)
    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.mode == "pull-retrieve" and not args.item:
        args.item = "candy_can"
    if args.mode == "push-store":
        args.no_preview = True
        run_push_store(args)
    elif args.mode == "pull-retrieve":
        args.no_preview = True
        run_pull_retrieve(args)
    else:
        run_card_follow(args)


if __name__ == "__main__":
    main()
