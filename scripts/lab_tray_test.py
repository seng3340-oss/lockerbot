"""실제 RealSense·로봇·RG2로 공통 트레이 수납 모듈만 실행한다.

얼굴·카드·근태/운영 DB를 사용하지 않는다. --execute를 지정하면 실제 장비가 움직인다.
실행 전 기존 드라이버를 준비하고, 그리퍼가 비어 있고 두 서랍이 닫힌 상태를 확인한다.
"""
import argparse
from dataclasses import asdict
from datetime import datetime, timezone
import json
import inspect
import math
from pathlib import Path
import sys
from uuid import uuid4

import lab_entry as lab


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--execute", action="store_true", help="실제 로봇·그리퍼·서랍 동작 실행")
    p.add_argument("--prefix", default="/dsr01/dsr_controller2")
    p.add_argument("--drawer-io", choices=("controller", "tool"), required=True)
    p.add_argument("--level", type=int, choices=(1, 2), default=2, help="우선 사용할 서랍 층")
    p.add_argument("--model-layout", action="store_true", help="기존 출근 코드의 모델 기반 트레이 교시 사용")
    p.add_argument("--teaching", type=Path, default=lab.LAB_CONFIG / "lab-teaching.json")
    p.add_argument("--space-file", type=Path, default=lab.SPACE_FILE)
    p.add_argument("--poses", type=Path, default=lab.PERCEPTION_CONFIG / "handover_poses_v5.json")
    p.add_argument("--calibration", type=Path, default=lab.PERCEPTION_CONFIG / "handover_hand_eye.json")
    p.add_argument("--item-weights", type=Path, default=lab.ITEM_WEIGHTS)
    p.add_argument("--contact-z", type=float, default=-10.)
    p.add_argument("--card-view-dx", type=float, default=60., help="기존 모델 관측 자세 계산의 BASE X 보정(mm)")
    p.add_argument("--card-view-tilt", type=float, default=15., help="기존 모델 관측 자세 계산의 각도 보정(도)")
    p.add_argument("--no-preview", action="store_true")
    p.add_argument("--typed-input", action="store_true", help="재배치 완료를 터미널의 네+Enter로 응답")
    p.add_argument("--no-voice", action="store_true")
    p.add_argument("--no-wall-push", action="store_true", help="기존 서랍 내 물품 밀기 사용 안 함")
    p.add_argument("--tray-method", choices=("center_normal", "reflection"), default="center_normal",
                   help="A=center_normal(중심·법선·실측모델), B=reflection(같은 모델+크기 근거 검증). 자동 전환 없음")
    p.add_argument("--log-dir", type=Path, default=lab.ROOT / "runs/tray-test")
    return p


def validate_teaching(teaching):
    """누락/비정상 트레이 교시는 첫 관측 이동 전에 거부한다. 좌표는 BASE mm/ZYZ 도."""
    for name in lab.TRAY_POINTS:
        pose = teaching.get(name, {}).get("tcp", [])
        if len(pose) != 6 or any(not math.isfinite(v) for v in pose):
            raise ValueError(f"{name}: 유효한 TCP 교시 6개 값이 필요합니다.")
    joints = teaching["tray_scan"].get("joints", [])
    if len(joints) != 6 or any(not math.isfinite(v) for v in joints):
        raise ValueError("tray_scan: 유효한 관절 교시 6개 값이 필요합니다.")
    a, b = (teaching[name]["tcp"] for name in ("tray_corner_a", "tray_corner_b"))
    if any(abs(a[i] - b[i]) < 1. for i in (0, 1)):
        raise ValueError("트레이 두 모서리의 XY 범위가 유효하지 않습니다.")


def normal_store(motion, vision, robot, calibration, teaching, floors, levels, correction,
                 observation, record):
    """공통 scan_items() 결과를 기존 수납 함수에 그대로 전달한다. 추가 스캔 없음."""
    import numpy as np
    from lab_tray_types import TrayUncertain

    if observation.scan_error:
        raise TrayUncertain(observation.scan_error)
    if observation.scan_detections is None:
        raise TrayUncertain("공통 물품 스캔 결과가 없습니다.")
    detections = observation.scan_detections
    # 이전 별도 재스캔/5 mm 비교(기존 공통 스캔 결과를 그대로 쓰므로 사용 보류).
    # detections = lab.scan_with_retries(vision, robot, calibration)
    # corners = np.array([teaching[n]["tcp"][:2] for n in ("tray_corner_a", "tray_corner_b")])
    # low, high = corners.min(axis=0), corners.max(axis=0)
    # inside = [d for d in detections if (np.array(d.xyz[:2]) >= low).all()
    #           and (np.array(d.xyz[:2]) <= high).all()]
    # observed = {sample.label: sample.center for sample in observation.items}
    # if (sorted(d.label for d in inside) != sorted(observed)
    #         or any(np.linalg.norm(np.asarray(d.xyz) - observed[d.label]) > 5. for d in inside)):
    #     raise TrayUncertain("정상 수납 전 트레이 관측 결과가 바뀌었습니다.")
    return motion.store_items_planned(detections, levels, floors, vision, calibration, correction, record)


def preparation_options(prepare, *, source=lab):
    """최신 출근 본체의 대기 개방 폭을 재사용한다. 조회/생성/구동 없는 사전 검사."""
    if not hasattr(source, "RG2_IDLE_OPENING"):
        return {}  # 구형 본체와 구형 준비 함수의 기존 호출을 유지한다.
    opening=source.RG2_IDLE_OPENING
    if (isinstance(opening,bool) or not isinstance(opening,(int,float))
            or not math.isfinite(opening) or opening<0 or int(opening)!=opening):
        raise ValueError("완성본 RG2_IDLE_OPENING은 0.1 mm 단위의 음수가 아닌 정수여야 합니다.")
    options={"opening":str(int(opening))}
    try:
        inspect.signature(prepare).bind(object(),object(),**options)
    except (TypeError,ValueError) as error:
        raise RuntimeError("최신 수납의 대기 개방 폭과 prepare_handover API가 호환되지 않습니다. 장비를 열지 않았습니다.") from error
    return options


def run(args):
    """실물 세션. 모의 카메라/로봇으로 자동 대체하지 않는다."""
    lab.configure_imports()
    import lab_drawer_space as space
    from lab_tray_vision import TrayVision as LabVision
    from lab_tray_flow import store_tray
    from lab_tray_grasp import RG2Geometry
    from lab_tray_motion import TrayMotion
    from track_card import load_calibration
    from track_card_v4 import stop_if_needed
    from track_card_v5 import load_views, prepare_handover

    prepare_kwargs=preparation_options(prepare_handover)
    # 파일/형상 오류는 첫 장비 동작보다 먼저 검사한다.
    teaching = lab.load_teaching(args.teaching)
    if not args.model_layout:
        validate_teaching(teaching)
    floors = space.load_space(args.space_file)
    levels = (args.level, *(level for level in space.LEVELS if level != args.level))
    if any(level not in floors for level in levels):
        raise ValueError("기존 두 층 수납 경로에 필요한 1·2층 서랍 바닥 교시가 필요합니다.")
    calibration = load_calibration(args.calibration)
    poses = load_views(args.poses)
    # 기존 출근 트레이 수납에 없는 RG2 형상 검사의 필수 로딩은 사용하지 않는다.
    # geometry = RG2Geometry()
    geometry = None
    session = args.log_dir / (datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + "-" + uuid4().hex[:8])
    session.mkdir(parents=True, exist_ok=False)
    robot = vision = dialog = None
    with (session / "events.jsonl").open("a", encoding="utf-8") as log:
        def event(event_type, **values):
            log.write(json.dumps({"time": datetime.now(timezone.utc).isoformat(), "event": event_type,
                                  **values}, ensure_ascii=False) + "\n")
            log.flush()

        def record(label, kind, location):
            # 실제 파지 센서의 성공 판정과 별개로, 기존 경로와 같은 동작 완료 기록이다.
            event("stored", method=method, label=label, kind=kind, location=location)
            print(f"[시험 수납 기록] {label} → {location}", flush=True)

        from lab_tray_original import OVERLAP_PICK_POSITION_OFFSET_MM
        method = getattr(args, "tray_method", "center_normal")
        event("started", hardware=True, method=method, offset_mm=OVERLAP_PICK_POSITION_OFFSET_MM,
              samples=8, scan_timeout_s=15., options={k: str(v) if isinstance(v, Path) else v
                                                 for k, v in vars(args).items()})
        print(f"[실물 트레이 시험] 로그: {session}\n"
              "실제 RG2 열기·대기 자세 이동·서랍 개폐·파지·수납을 실행합니다.\n"
              "얼굴/카드/근태 절차 없이 진행합니다. Ctrl+C 시 기존 정지 처리를 사용합니다.", flush=True)
        print(f"[트레이 시험 방식] {method} · 위치 보정 +{OVERLAP_PICK_POSITION_OFFSET_MM:g} mm · 8프레임/15초 · 자동 전환 없음", flush=True)
        try:
            robot = lab.open_robot(args)
            # 카메라·모델 준비 실패 시 준비 이동도 시작하지 않는다. 카드 모델은 로드하지 않는다.
            vision = LabVision(None, None, args.item_weights, load_face=False, load_card=False,
                               preview=not args.no_preview)
            vision.tray_trace = event
            dialog = lab.new_dialog(args)
            if args.model_layout and (args.card_view_dx or args.card_view_tilt):
                from lab_model_layout import shifted_card_view
                current, _ = robot.tcp()
                poses["card_view"] = shifted_card_view(
                    poses["card_view"], current, robot.flange(), calibration,
                    dx_mm=args.card_view_dx, tilt_deg=args.card_view_tilt)
            prepare_handover(robot, poses, **prepare_kwargs)
            robot.require_path_start(poses["waiting"])
            if args.model_layout:
                teaching = lab.model_teaching(robot, poses["card_view"], calibration,
                                               include_drawer_center=False, include_card_drop=False)
            validate_teaching(teaching)
            motion = lab.LabMotion(robot, teaching, args.drawer_io)
            motion.wall_push = not args.no_wall_push
            executor = TrayMotion(motion, vision, calibration, floors, levels, record,
                                  space_file=args.space_file)
            executor.method, executor.trace = method, event
            result = store_tray(
                vision, robot, calibration, teaching, dialog, executor,
                lambda observation, save: normal_store(
                    motion, vision, robot, calibration, teaching, floors, levels,
                    args.contact_z, observation, save),
                lab.item_grasp_depth, args.contact_z, geometry=geometry, method=method)
            event("finished", method=method, **asdict(result))
            print(f"[실물 시험 결과] 수납={result.stored}, 보류={result.deferred}, "
                  f"완료={result.complete}, 사유={result.reason}", flush=True)
            return result
        except BaseException as error:
            if robot is not None:
                try:
                    stop_if_needed(robot)
                except Exception as stop_error:
                    print(f"[로봇 정지 처리] {stop_error}", file=sys.stderr)
            # 디스크/로그 오류 때문에 필수 정지 처리가 생략되지 않게 정지 후 기록한다.
            try:
                event("aborted", method=method, error_type=type(error).__name__, reason=str(error))
            except Exception as log_error:
                print(f"[시험 오류 로그 저장 실패] {log_error}", file=sys.stderr)
            # 잡은 물품 자동 개방·서랍 자동 닫기·오류 후 복귀를 추가하지 않는다.
            raise
        finally:
            try:
                if dialog is not None:
                    dialog.close()
            finally:
                try:
                    if vision is not None:
                        vision.close()
                finally:
                    if robot is not None:
                        robot.close()


def main(argv=None):
    p = parser()
    args = p.parse_args(argv)
    if not args.execute:
        p.error("실물 시험입니다. 작업 구역·빈 그리퍼·닫힌 두 서랍을 확인한 뒤 --execute를 지정하세요.")
    if not math.isfinite(args.contact_z) or not -20. <= args.contact_z <= 0.:
        p.error("--contact-z는 기존 grip 기준 -20~0 mm 범위입니다.")
    if (not math.isfinite(args.card_view_dx) or abs(args.card_view_dx) > 150.
            or not math.isfinite(args.card_view_tilt) or not 0. <= args.card_view_tilt <= 30.):
        p.error("--card-view-dx는 ±150 mm, --card-view-tilt는 0~30° 범위입니다.")
    for path in (args.poses, args.calibration, args.item_weights):
        if not path.is_file():
            p.error(f"파일을 찾을 수 없습니다: {path}")
    args.prefix = args.prefix.rstrip("/")
    return 0 if run(args).complete else 2


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
    except (EOFError, RuntimeError, ValueError, OSError) as error:
        sys.exit(str(error))
