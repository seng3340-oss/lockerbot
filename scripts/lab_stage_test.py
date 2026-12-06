"""능동 관측→파지→서랍 수납 단독 시험. 얼굴·카드·근태·운영 DB는 사용하지 않는다.

기본/import/--help는 장비를 열지 않는다. --execute만 실제 준비·관측·수납을 실행한다.
"""
import argparse
import json
from pathlib import Path
import sys
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]


def parser():
    import lab_entry as lab
    from lab_stage_preflight import default_test_config
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--execute", action="store_true")
    scope = p.add_mutually_exclusive_group()
    scope.add_argument("--store", dest="store", action="store_true", help="관측·파지·서랍 수납 전체 단독 시험(기본)")
    scope.add_argument("--observe-only", dest="store", action="store_false", help="관측만 실행. 초기 RG2 개방·대기 이동은 포함")
    p.set_defaults(store=True)
    p.add_argument("--config", type=Path, default=default_test_config())
    p.add_argument("--runtime", default="lab_stage_observation.runtime:build")
    p.add_argument("--teaching", type=Path)
    model = p.add_mutually_exclusive_group()
    model.add_argument("--model-layout", dest="model_layout", action="store_true")
    model.add_argument("--no-model-layout", dest="model_layout", action="store_false")
    p.set_defaults(model_layout=None)
    p.add_argument("--poses", type=Path, default=lab.PERCEPTION_CONFIG / "handover_poses_v5.json")
    p.add_argument("--calibration", type=Path, default=lab.PERCEPTION_CONFIG / "handover_hand_eye.json")
    p.add_argument("--space-file", type=Path, default=lab.SPACE_FILE)
    p.add_argument("--item-weights", type=Path, default=lab.ITEM_WEIGHTS)
    p.add_argument("--prefix", default="/dsr01/dsr_controller2")
    p.add_argument("--drawer-io", choices=("controller", "tool"), default="controller")
    p.add_argument("--level", type=int, choices=(1, 2), default=2)
    p.add_argument("--contact-z", type=float, default=-10.)
    p.add_argument("--card-view-dx", type=float, default=60., help="기존 tray_scan 계산의 관측 기준 보정(mm); 카드 인식은 실행하지 않음")
    p.add_argument("--card-view-tilt", type=float, default=15., help="기존 tray_scan 계산의 관측 기준 보정(도)")
    p.add_argument("--tray-grasp-method", choices=("center_normal", "reflection"), default="center_normal")
    p.add_argument("--no-preview", action="store_true")
    p.add_argument("--typed-input", action="store_true", default=True)
    p.add_argument("--no-voice", action="store_true", default=True)
    p.add_argument("--no-wall-push", action="store_true", default=True)
    p.add_argument("--log-dir", type=Path, default=ROOT / "runs/stage-module-test")
    return p


def settings(args):
    """사용자 명시 입력 > 선택 프로파일 > 기존 로딩 경로. 장비 초기화 없음."""
    import math
    import lab_entry as lab
    from lab_stage_observation.entry import prepare_entry
    config = json.loads(args.config.read_text(encoding="utf-8"))
    profile = config.get("module_test", {})
    if not isinstance(profile, dict):
        raise ValueError("module_test는 설정 object여야 합니다.")
    explicit_teaching = args.teaching is not None
    if args.teaching is None:
        candidate = profile.get("teaching_file")
        args.teaching = lab.LAB_CONFIG / "lab-teaching.json" if candidate is None else Path(candidate).expanduser()
        if candidate is not None and not args.teaching.is_absolute():
            args.teaching = args.config.resolve().parent / args.teaching
    if args.model_layout is None:
        args.model_layout = False if explicit_teaching else profile.get("model_layout", not bool(profile.get("teaching_file")))
    if type(args.model_layout) is not bool:
        raise ValueError("model_layout는 true/false여야 합니다.")
    if not math.isfinite(args.contact_z) or not -20. <= args.contact_z <= 0.:
        raise ValueError("--contact-z는 기존 grip 기준 -20~0 mm입니다.")
    if (not math.isfinite(args.card_view_dx) or abs(args.card_view_dx)>150.
            or not math.isfinite(args.card_view_tilt) or not 0.<=args.card_view_tilt<=30.):
        raise ValueError("기존 관측 기준 보정은 X ±150 mm, 기울기 0~30도 범위입니다.")
    for path in (args.poses, args.calibration, args.item_weights):
        if not path.is_file():
            raise ValueError(f"필수 파일 없음: {path}")
    if not args.model_layout and not args.teaching.is_file():
        raise ValueError(f"실제 caller teaching 파일 없음: {args.teaching}")
    if args.store and not args.space_file.is_file():
        raise ValueError(f"기존 서랍 바닥 설정 없음: {args.space_file}")
    args.prefix = args.prefix.rstrip("/")
    args.active_stage_observation = True
    args.drawer_plan = True
    args.stage_observation_config = args.config
    args.stage_observation_runtime = args.runtime
    return prepare_entry(args)


class TerminalDialog:
    """재배치 응답만 기존 runtime의 제한시간 입력에 연결한다. 음성/의도/근태 모델 없음."""
    typed = True
    def __init__(self):
        import builtins
        self.input_fn = builtins.input
    def say(self, text):
        print(text, flush=True)


def result_summary(result):
    """원자료/NumPy/Scene의 deepcopy 없이 작은 시험 결과만 저장한다."""
    if hasattr(result, "stored"):
        return {name: getattr(result, name) for name in
                ("stored", "deferred", "failed", "complete", "reason", "stop_status")}
    return dict(status=result.status.value, reason=result.reason,
                visits=result.visits, valid_views=result.valid_views)


def run(args):
    """--execute의 단독 실물 경계. 소유 객체는 한 번만 생성·종료한다."""
    if not args.execute:
        raise ValueError("실물 단독 시험은 명시 --execute가 필요합니다.")
    import os
    os.environ.setdefault("YOLO_OFFLINE","true")
    os.environ.setdefault("NO_ALBUMENTATIONS_UPDATE","1")
    runtime = settings(args)
    import lab_entry as lab
    lab.configure_imports()
    from lab_tray_vision import TrayVision
    from lab_stage_observation.eventlog import EventWriter
    from lab_stage_observation.types import Stop
    from lab_stage_observation.entry import run_storage
    from track_card import load_calibration
    from track_card_v4 import stop_if_needed
    from track_card_v5 import load_views, prepare_handover
    from lab_tray_test import preparation_options, validate_teaching
    import tempfile
    teaching = lab.load_teaching(args.teaching)
    if not args.model_layout:
        validate_teaching(teaching)
    calibration = load_calibration(args.calibration)
    poses = load_views(args.poses)
    floors = None
    if args.store:
        import lab_drawer_space as space
        floors = space.load_space(args.space_file)
        if any(level not in floors for level in (1, 2)):
            raise ValueError("단독 수납은 기존 1·2층 서랍 바닥 설정이 필요합니다.")
    prepare_kwargs = preparation_options(prepare_handover)
    args.log_dir.mkdir(parents=True, exist_ok=True)
    directory = Path(tempfile.mkdtemp(prefix="session-", dir=args.log_dir))
    log = EventWriter(directory)
    stored_events = []
    def event(event_type, **values):
        import time
        try:
            log.event(dict(event=event_type, at=time.monotonic(), **values))
        except OSError as error:
            print(f"[부가 로그 중단] {error}", file=sys.stderr)
    def record(label, kind, location):
        stored_events.append(dict(label=label, kind=kind, location=location))
        event("test_storage_completed", label=label, kind=kind, location=location,
              operational_database_written=False, physical_pick_sensor_verified=False)
        print(f"[시험 수납 완료 기록] {label} → {location} (운영 DB 미사용)", flush=True)
    robot = vision = motion = None
    pending = None
    phase = "starting"
    previous_dialog = lab.DIALOG
    dialog = TerminalDialog()
    try:
        lab.DIALOG = dialog  # 원본 announce도 TTS/음성 모델 없이 터미널만 사용한다.
        print(f"[모듈 단독 시험] {'관측→파지→서랍 수납' if args.store else '관측 전용'} / 로그: {directory}", flush=True)
        print("얼굴·카드·근태·운영 DB 없음. 초기 RG2 개방과 기존 대기 자세 이동이 포함됩니다.", flush=True)
        # 모델/카메라 생성 오류는 준비 이동 전에 발견한다. 같은 pipeline/모델을 끝까지 빌려 쓴다.
        import os
        preview = not args.no_preview and bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
        phase = "item_model_and_camera"
        event("phase_started",phase=phase,item_weights=str(args.item_weights),preview=preview)
        vision = TrayVision(None, None, args.item_weights, load_face=False, load_card=False,
                            preview=preview)
        phase = "controller_and_grip_tcp"
        event("phase_started",phase=phase,prefix=args.prefix)
        robot = lab.open_robot(args)
        owner = SimpleNamespace(robot=robot, tray_in_hand=False, tray_execution_error=None)
        context = dict(robot=robot, vision=vision, calibration=calibration, teaching=teaching,
                       motion=owner, args=args)
        phase = "initial_runtime_check"
        event("phase_started",phase=phase)
        if runtime.live_preflight is not None:
            runtime.live_preflight(context)
        if args.model_layout and (args.card_view_dx or args.card_view_tilt):
            from lab_model_layout import shifted_card_view
            current, _ = robot.tcp()
            poses["card_view"] = shifted_card_view(poses["card_view"],current,robot.flange(),calibration,
                            dx_mm=args.card_view_dx,tilt_deg=args.card_view_tilt)
        phase = "native_rg2_waiting_preparation"
        event("phase_started",phase=phase)
        prepare_handover(robot, poses, **prepare_kwargs)
        robot.require_path_start(poses["waiting"])
        if args.model_layout:
            phase = "native_model_teaching"
            event("phase_started",phase=phase)
            generated = lab.model_teaching(robot,poses["card_view"],calibration,
                                include_drawer_center=False,include_card_drop=False)
            teaching = {**generated,**teaching}  # 실제 저장 교시와 서랍 관측 자세가 우선한다.
        validate_teaching(teaching)
        phase = "active_observation_grasp_store" if args.store else "active_observation_only"
        event("phase_started",phase=phase)
        if args.store:
            motion = lab.LabMotion(robot,teaching,args.drawer_io)
            motion.wall_push = False
            result = run_storage(args,motion=motion,vision=vision,calibration=calibration,
                                 teaching=teaching,floors=floors,record=record,dialog=dialog)
            code = 0 if result.complete else 130 if result.stop_status=="user_interrupted" else 2
        else:
            context.update(teaching=teaching)
            session = runtime.session(context)
            result = session.run(allow_observation_motion=True)
            code = 0 if result.status==Stop.FULFILLED else 130 if result.status==Stop.USER else 2
        summary = dict(scope="module_only", operating_database_written=False,
                       storage_events=stored_events, result=result_summary(result))
        event("finished", **summary)
        try:
            (directory / "summary.json").write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding="utf-8")
        except OSError as error:
            print(f"[부가 요약 저장 실패] {error}",file=sys.stderr)
        print(json.dumps(summary,ensure_ascii=False),flush=True)
        return code
    except BaseException as error:
        pending = error
        if robot is not None:
            try:
                stop_if_needed(robot)
            except Exception as stop_error:
                print(f"[기존 정지 처리] {stop_error}",file=sys.stderr)
        event("aborted",phase=phase,error_type=type(error).__name__,reason=str(error))
        try:
            (directory / "summary.json").write_text(json.dumps(dict(scope="module_only",
                failed_phase=phase,error_type=type(error).__name__,reason=str(error),
                operational_database_written=False,storage_events=stored_events),ensure_ascii=False,indent=2),encoding="utf-8")
        except OSError:
            pass
        raise
    finally:
        close_errors = []
        for obj in (vision,robot):
            if obj is not None:
                try:
                    obj.close()
                except Exception as error:
                    close_errors.append(error)
                    print(f"[자원 종료 오류] {error}",file=sys.stderr)
        lab.DIALOG = previous_dialog
        if pending is None and close_errors:
            raise RuntimeError("시험 자원 종료 실패") from close_errors[0]


def main(argv=None):
    p = parser()
    args = p.parse_args(argv)
    if not args.execute:
        p.print_help()
        return 0
    return run(args)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
    except (EOFError,RuntimeError,ValueError,OSError,TypeError,ImportError) as error:
        print(f"모듈 시험 오류: {error}",file=sys.stderr)
        sys.exit(2)
