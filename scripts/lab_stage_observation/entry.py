"""완성본 main의 명시적 능동 관측 연결. 장비 생성/종료와 근태 기록은 호출부 소유.

CLI runtime factory(config)는 ActiveEntryRuntime을 반환한다. 현장에서 검증한 경로,
노출 시각 대응, 실제 카메라/TCP 자료를 주입해야 하며 미설정 값은 승인하지 않는다.
이 모듈의 import/사전 검증은 로봇·카메라·그리퍼·DB를 열지 않는다.
"""
from dataclasses import dataclass, replace
import importlib
import inspect
import json
import math
from pathlib import Path


def _vector(value, name):
    if (not isinstance(value, (list, tuple)) or len(value) != 3
            or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in value)):
        raise ValueError(f"{name}: 현장 설정한 유한한 3개 값이 필요합니다.")


def resolve_existing_settings(config):
    """물리 후보를 만들지 않고 기존 완성본의 관측 개방 설정만 재사용한다."""
    result = dict(config)
    gripper = dict(config.get("gripper_occlusion", {}))
    if (gripper.get("opening_mm") is None
            and gripper.get("opening_source") == "lab_entry.RG2_IDLE_OPENING / 10"):
        import lab_entry as lab
        gripper["opening_mm"] = lab.RG2_IDLE_OPENING / 10.
    result["gripper_occlusion"] = gripper
    return result


def validate_motion_config(config):
    """물리 경계를 생성하지 않고 이동 설정의 누락/형식만 장비 준비 전에 검사한다."""
    from .types import Policy
    policy = Policy(**config.get("policy", {}))
    if config.get("surface_reference") is not None:
        from .geometry import validate_surface_reference
        validate_surface_reference(config["surface_reference"])
    automatic = config.get("candidate_generation",{}).get("mode") == "from_baseline_rgbd"
    if automatic:
        if config.get("runtime",{}).get("validation_mode") != "native":
            raise ValueError("초기 RGB-D 자동 후보는 기존 native 이동 경로를 사용해야 합니다.")
        # 실제 후보/범위는 첫 정지 관측 이후에만 구한다. 여기서 실물 자세를 만들지 않는다.
        gripper = config.get("gripper_occlusion",{})
        opening = gripper.get("opening_mm")
        if isinstance(opening,bool) or not isinstance(opening,(int,float)) or not math.isfinite(opening) or opening<0:
            raise ValueError("원본 관측 개방 폭 설정이 필요합니다.")
        return policy
    specs = config.get("candidates", ())
    if len(specs) != policy.candidate_count:
        raise ValueError("능동 관측 후보 수와 policy.candidate_count가 다릅니다.")
    ids = []
    for spec in specs:
        ids.append(spec.get("id"))
        _vector(spec.get("rotation_base_xyz_deg"), "후보 회전(deg)")
        _vector(spec.get("translation_base_mm"), "후보 이동(mm)")
        if spec.get("aim_offset_mm") is not None:
            _vector(spec["aim_offset_mm"], "조준점 offset(mm)")
    if any(not isinstance(v, str) or not v or v == "baseline" for v in ids) or len(set(ids)) != len(ids):
        raise ValueError("기준 관측과 구별되는 고유 후보 ID가 필요합니다.")
    adaptive = config.get("adaptive", {})
    for name in ("max_aim_shift_mm", "max_rotation_deg"):
        value = adaptive.get(name)
        if (isinstance(value, bool) or not isinstance(value, (int, float))
                or not math.isfinite(value) or value < 0):
            raise ValueError(f"adaptive.{name}: 명시적 현장 설정이 필요합니다.")
    gripper = config.get("gripper_occlusion", {})
    opening = gripper.get("opening_mm")
    if (isinstance(opening, bool) or not isinstance(opening, (int, float))
            or not math.isfinite(opening) or opening < 0 or (config.get("runtime",{}).get("validation_mode") != "native"
                                 and gripper.get("mounting_verified") is not True)):
        raise ValueError("실제 관측 개방 폭과 검증된 그리퍼 장착 설정이 필요합니다.")
    return policy


@dataclass(frozen=True)
class ActiveEntryRuntime:
    """현재 소유자의 상태·경로 검사·촬영 시각 대응을 명시적으로 받는 주입 API.

    phase(context), scene_change(context), intrinsics(context), flange_tcp(context)는
    이미 열린 객체/소유자 상태를 사용한다. 경로·이동·frame 콜백은 context=를 받는다.
    evaluate_route와 frame_metadata의 결과 검증은 기존 Session/BorrowedBackend도 수행한다.
    wait_rearrangement(reason, *, timeout, dialog)는 기존 대화 객체를 사용해야 한다.
    콜백이 있다는 사실은 현장 안전/센서 검증이 완료됐다는 의미가 아니다.
    """
    config: dict
    phase: object
    scene_change: object
    evaluate_route: object
    move_checked: object
    frame_metadata: object
    intrinsics: object
    flange_tcp: object
    wait_rearrangement: object
    calibration_source: str
    teaching_source: str = "main caller teaching"
    writer_factory: object = None
    prepare_candidate: object = None
    sensor_observer_factory: object = None
    live_preflight: object = None

    def validate(self):
        validate_motion_config(self.config)
        import lab_entry as lab
        if not math.isclose(self.config["gripper_occlusion"]["opening_mm"], lab.RG2_IDLE_OPENING / 10., abs_tol=1e-9):
            raise ValueError("관측 그리퍼 가림 설정과 완성본 대기 개방 폭이 다릅니다.")
        for name in ("phase", "scene_change", "evaluate_route", "move_checked", "frame_metadata",
                     "intrinsics", "flange_tcp", "wait_rearrangement"):
            if not callable(getattr(self, name)):
                raise ValueError(f"능동 관측 {name} 콜백 미설정: 장비를 열지 않았습니다.")
        context = object()
        signatures = {
            "phase": ((context,), {}), "scene_change": ((context,), {}),
            "intrinsics": ((context,), {}), "flange_tcp": ((context,), {}),
            "evaluate_route": ((object(), object(), 0.), {"context": context}),
            "move_checked": ((object(), object(), 0.), {"context": context}),
            "frame_metadata": ((object(),), {"context": context}),
            "wait_rearrangement": (("reason",), {"timeout": 1., "dialog": object()}),
        }
        for name, (args, kwargs) in signatures.items():
            try:
                inspect.signature(getattr(self, name)).bind(*args, **kwargs)
            except (TypeError, ValueError) as error:
                raise ValueError(f"{name}: 실제 context를 받는 콜백 서명이 필요합니다.") from error
        for name in ("sensor_observer_factory", "live_preflight"):
            callback = getattr(self, name)
            if callback is not None:
                try:
                    if not callable(callback):
                        raise TypeError("callable required")
                    inspect.signature(callback).bind(context)
                except (TypeError, ValueError) as error:
                    raise ValueError(f"{name}: 실제 context를 받는 콜백 서명이 필요합니다.") from error
        if not self.calibration_source or not self.teaching_source:
            raise ValueError("보정 및 teaching 출처가 필요합니다.")
        return self

    def session(self, context):
        from .borrowed import BorrowedBackend
        from .factory import active_session_factory
        # 전역 모델 상수를 복사하지 않고 실제 완성본의 관측 개방 폭을 사용한다.
        import lab_entry as lab
        opening = lab.RG2_IDLE_OPENING / 10.
        if not math.isclose(self.config["gripper_occlusion"]["opening_mm"], opening, abs_tol=1e-9):
            raise ValueError("관측 그리퍼 가림 설정과 완성본 대기 개방 폭이 다릅니다.")
        def backend_factory(ctx, policy):
            def phase():
                owner = ctx["motion"]
                if getattr(owner, "tray_in_hand", False) is True:
                    return "grasping"
                if getattr(owner, "tray_execution_error", None) is not None:
                    return "stopped"
                return self.phase(ctx)
            observer = None if self.sensor_observer_factory is None else self.sensor_observer_factory(ctx)
            return BorrowedBackend(ctx["vision"], ctx["robot"], ctx["calibration"], policy,
                phase=phase, scene_change=lambda: self.scene_change(ctx),
                evaluate_route=lambda candidate, current, now: self.evaluate_route(candidate, current, now, context=ctx),
                move_checked=lambda candidate, evidence, deadline: self.move_checked(candidate, evidence, deadline, context=ctx),
                frame_metadata=lambda frame: self.frame_metadata(frame, context=ctx),
                teaching=ctx["teaching"], opening_mm=opening, sensor_observer=observer)
        factory = active_session_factory(self.config, backend_factory=backend_factory,
            intrinsics=self.intrinsics(context), flange_tcp=self.flange_tcp(context),
            calibration_source=self.calibration_source, teaching_source=self.teaching_source,
            writer_factory=self.writer_factory, prepare_candidate=self.prepare_candidate)
        return factory(context)


def prepare_entry(args):
    """명시 선택만 허용. run/main에서 장비 준비 전에 호출하는 순수 사전 검사."""
    if not getattr(args, "active_stage_observation", False):
        return None
    if not getattr(args, "drawer_plan", False):
        raise ValueError("능동 관측 수납은 완성본의 --drawer-plan 경로를 명시해야 합니다.")
    runtime = getattr(args, "_active_stage_runtime", None) or getattr(args, "stage_observation_runtime", None)
    if isinstance(runtime, str):
        config_path = getattr(args, "stage_observation_config", None)
        if config_path is None:
            raise ValueError("--stage-observation-config 설정 파일이 필요합니다.")
        config = resolve_existing_settings(json.loads(Path(config_path).read_text()))
        validate_motion_config(config)
        module, separator, name = runtime.partition(":")
        if not separator or not module or not name:
            raise ValueError("--stage-observation-runtime은 MODULE:FACTORY 형식입니다.")
        builder = getattr(importlib.import_module(module), name)
        runtime = builder(config)
        if isinstance(runtime, ActiveEntryRuntime):
            runtime = replace(runtime, config=config)
    if not isinstance(runtime, ActiveEntryRuntime):
        raise ValueError("검증된 경로/노출 시각 콜백을 제공하는 ActiveEntryRuntime 주입이 필요합니다.")
    runtime.validate()
    # 전체 설정을 장비 동작 전에 확인하며 호출부의 실제 교시 좌표는 Session에서 재확인한다.
    args._active_stage_runtime = runtime
    return runtime


def recovery_blocked(motion):
    """새 능동 경로에만 적용한다. 원본 main 복구 정책을 전체 비활성화하지 않는다."""
    return (getattr(motion, "tray_active_cycle", False) is True and
            (getattr(motion, "tray_auto_recovery_allowed", True) is False
             or getattr(motion, "tray_in_hand", False) is True
             or getattr(motion, "tray_execution_error", None) is not None))


def live_preflight(args, *, vision, robot, calibration, teaching):
    """명시 실행에서 이미 열린 자원을 점검한다. arm/gripper/서랍/DB 동작은 하지 않는다.

    이 함수 자체를 오프라인 점검에서 호출하지 않는다. main은 기존 준비 이동 전에만 호출한다.
    """
    runtime = getattr(args, "_active_stage_runtime", None)
    if runtime is None or runtime.live_preflight is None:
        return None
    return runtime.live_preflight({"vision": vision, "robot": robot, "calibration": calibration,
                                   "teaching": teaching, "args": args, "motion": None})


def run_storage(args, *, motion, vision, calibration, teaching, floors, record, dialog):
    """원래 tray_scan 이동/scan/store 블록을 한 번만 대체한다. 외부 자원은 닫지 않는다."""
    motion.tray_active_cycle = True
    motion.tray_auto_recovery_allowed = False
    try:
        runtime = getattr(args, "_active_stage_runtime", None) or prepare_entry(args)
    except BaseException as error:
        motion.tray_execution_error = error
        motion.tray_stop_status = "user_interrupted" if isinstance(error, KeyboardInterrupt) else "execution_error"
        raise
    if runtime is None:
        raise ValueError("능동 관측을 선택하지 않은 호출입니다.")
    from lab_tray_integration import run_entry_tray_active
    import lab_drawer_space as space
    levels = (args.level, *(lv for lv in space.LEVELS if lv != args.level))
    def wait(reason, *, timeout):
        return runtime.wait_rearrangement(reason, timeout=timeout, dialog=dialog)
    return run_entry_tray_active(session_factory=lambda context: runtime.session({**context, "motion": motion, "dialog": dialog}),
        allow_observation_motion=True,
        motion=motion, vision=vision, calibration=calibration, teaching=teaching,
        floors=floors, level_order=levels, correction=args.contact_z,
        record=record, wait_rearrangement=wait, space_file=args.space_file,
        method=getattr(args, "tray_grasp_method", "center_normal"))


def report_stopped(motion, panel=None):
    """관측 중단을 성공으로 표시하지 않고 원 결과와 상태를 소유자에게 돌려준다."""
    result = getattr(motion, "tray_result", None)
    status = getattr(result, "stop_status", None) or getattr(motion, "tray_stop_status", None)
    reason = getattr(result, "reason", None) or str(getattr(motion, "tray_execution_error", "관측/수납이 중단되었습니다."))
    text = f"[능동 관측 중단] {status}: {reason}"
    try:
        print(text, flush=True)
    except OSError:
        pass
    if panel is not None:
        try:
            panel.update(phase="error", message=text, step=None, active_level=None, listening=None)
        except Exception:  # 표시 오류로 중단 결과를 잃지 않는다.
            pass
    return result


def result_exit_code(result):
    """원본 main의 None은 0, 명시 관측 불완전 결과는 2, 사용자 중단은 130."""
    from lab_tray_types import TrayResult
    if isinstance(result, TrayResult) and not result.complete:
        return 130 if result.stop_status == "user_interrupted" else 2
    return 0
