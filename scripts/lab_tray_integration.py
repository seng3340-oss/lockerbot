"""팀의 출근/복귀에 주입하는 A 방식 연결부. 원본 업무 파일을 수정하지 않는다.

연결 위치는 원래 motion.taught("tray_scan")부터 트레이 스캔/수납을 호출하던 블록이다.
그 블록을 아래 한 호출로 대체한다. 이 호출 전에 별도 tray_scan 이동이나 scan_items를
실행하지 않는다. 기존 motion/vision의 생성·종료, 얼굴/카드/근태 처리는 호출부가 소유한다.

사용 예(기존 계획 수납 경로)::

    from lab_tray_integration import run_entry_tray

    result = run_entry_tray(
        motion=motion, vision=vision, calibration=calibration, teaching=teaching,
        floors=floors, level_order=level_order, correction=contact_z,
        record=save, wait_rearrangement=wait_for_rearrangement,
        depth_fn=item_grasp_depth,
    )
    # 정상 반환 후 기존 근태 기록을 수행한다. result.complete가 False이면
    # result.deferred/result.reason을 별도로 안내한다. 장비 예외는 정상 반환이 아니다.

원래 일반 수납이 고정 슬롯이면 normal_store=lambda items, save:
    motion.store_items(items, level, contact_z, save)
를 추가한다. 콜백은 원본 ItemDetection 리스트를 그대로 받는다.

wait_rearrangement(reason, *, timeout)는 안내 후 제한 시간 동안 '네'를 확인하고
confirmed/timeout/cancelled/input_error 중 하나를 반환해야 한다. 마이크/키보드/태블릿
선택과 시간 제한은 호출부의 대화 정책이다. 이 모듈은 음성 인식이나 앱 Dialog를 만들지 않는다.
물품은 넓은 면으로 눕히거나 그 상태로 기울인 경우를 지원한다. B 비교 코드는 별도로 유지한다.
"""
from lab_tray_types import TrayPolicy, TrayUncertain, TrayPlanExpired


def _observation_context(motion, provider, result=None, *, observation_result=None):
    """빌린 관측 자원과 원시각을 변경하지 않고 현재/과거 결과의 접근 경로만 보존한다."""
    from dataclasses import replace
    sessions = getattr(provider, "sessions", ())
    sessions = tuple(sessions) if isinstance(sessions, (list, tuple)) else ()
    history = list(result.observation_history) if result is not None else []
    for session in sessions:
        value = getattr(session, "last_result", None)
        if value is not None and not any(value is previous for previous in history):
            history.append(value)
    current = getattr(provider, "last_result", None)
    if current is None and sessions:
        # run()이 원예외를 전달하면 provider의 정상 반환 뒤 할당은 실행되지 않는다.
        # 가장 최근 Session이 실제로 남긴 결과만 사용한다. 과거 Session을 역검색하지 않는다.
        current = getattr(sessions[-1], "last_result", None)
    if observation_result is not None:
        current = observation_result
    if result is not None and result.observation_result is not None:
        current = result.observation_result
    if current is not None and not any(current is previous for previous in history):
        history.append(current)
    motion.tray_observation_result = current
    motion.tray_observation_history = tuple(history)
    motion.tray_observation_sessions = sessions
    if result is not None and (current is not result.observation_result or
                               tuple(map(id, history)) != tuple(map(id, result.observation_history))):
        return replace(result, observation_result=current, observation_history=tuple(history))
    return result


class _BorrowedVision:
    """기존 영상 객체의 읽기 전용 관측 연결. 카메라·모델을 만들거나 닫지 않는다."""
    def __init__(self, vision, trace):
        self._original_vision = vision
        self.tray_trace = trace

    def __getattr__(self, name):
        return getattr(self._original_vision, name)

    def close(self):
        """수명은 원래 소유자가 관리한다. 이 임시 어댑터의 종료는 자원에 영향이 없다."""

    def _trace(self, event, **values):
        from lab_tray_vision import TrayVision
        return TrayVision._trace(self, event, **values)

    def scan_items(self, robot, calibration, *args, frame_observer=None, diagnostics=None, **kwargs):
        if frame_observer is None:
            return self._original_vision.scan_items(robot, calibration, *args, **kwargs)
        from lab_tray_vision import _RobotCapture, _ScanCapture, LabVision
        captured_robot = _RobotCapture(robot, diagnostics)
        capture = _ScanCapture(self._original_vision, captured_robot, frame_observer, diagnostics)
        from lab_tray_scan_contract import observed_scan
        return observed_scan(capture, captured_robot, calibration, *args, **kwargs)

    def observe_tray(self, robot, calibration, teaching, **kwargs):
        from lab_tray_vision import TrayVision
        return TrayVision.observe_tray(self, robot, calibration, teaching, **kwargs)


def borrow_vision(vision, *, trace=None):
    """이미 준비된 원본 LabVision을 관측용으로 빌린다. 원본 init/close 호출은 0회다."""
    return _BorrowedVision(vision, trace)


class _RearrangementCallback:
    def __init__(self, callback):
        if not callable(callback):
            raise TypeError("wait_rearrangement(reason, *, timeout) 콜백이 필요합니다.")
        self.callback = callback

    def wait_for_rearrangement(self, reason, *, timeout=120.):
        response = self.callback(reason, timeout=timeout)
        if response not in ("confirmed", "timeout", "cancelled", "input_error"):
            raise ValueError("재배치 콜백은 confirmed/timeout/cancelled/input_error를 반환해야 합니다.")
        return response


def run_entry_tray(*, motion, vision, calibration, teaching, floors, level_order,
                   correction, record, wait_rearrangement, normal_store=None,
                   depth_fn=None, policy=None, trace=None, space_file=None,
                   observation_provider=None, method="center_normal"):
    """기존 객체/선택 방식으로 실행하고 TrayResult를 반환한다. 공급자 생략 시 기존 관측이다.

    normal_store(detections, record)는 일반 수납 원본 콜백이다. 생략하면 원본 계획 수납을
    직접 호출한다. 겹침 경로에는 floors 또는 기존 space_file 교시가 필요하다.
    근태/DB 스키마를 바꾸지 않으며, record(label, kind, location)는 호출부 그대로 사용한다.
    장비 오류·Ctrl+C는 그대로 전파하고 소유자의 정지/종료 처리를 대신하지 않는다.
    """
    from lab_entry import item_grasp_depth
    from lab_tray_flow import store_tray
    from lab_tray_motion import TrayMotion

    active = observation_provider is not None
    if active:
        # 호출부의 기존 복구 정책은 새 선택 경로에서만 제한한다. 사전검사 실패도 포함한다.
        motion.tray_active_cycle = True
        motion.tray_auto_recovery_allowed = False
        motion.tray_stop_status = None
        motion.tray_result = None
        motion.tray_observation_result = None
        motion.tray_observation_history = ()
        motion.tray_observation_sessions = ()

    if not callable(record):
        raise TypeError("record(label, kind, location) 콜백이 필요합니다.")
    if normal_store is not None and not callable(normal_store):
        raise TypeError("normal_store(detections, record)는 호출 가능한 원본 수납 함수여야 합니다.")
    if observation_provider is not None:
        required=("validate_for_execution","validate_pick","metadata_for")
        if any(not callable(getattr(observation_provider,name,None)) for name in required):
            raise TypeError("능동 관측 공급자는 validate_for_execution/validate_pick/metadata_for 인계 계약을 제공해야 합니다.")
        if normal_store is not None:
            import inspect
            if "guarded_motion" not in inspect.signature(normal_store).parameters:
                raise TypeError("능동 관측의 사용자 정상 콜백은 guarded_motion 키워드를 받아 원본 수납에 전달해야 합니다.")
    dialog = _RearrangementCallback(wait_rearrangement)
    observed_vision = borrow_vision(vision, trace=trace)
    order = tuple(level_order)
    executor = TrayMotion(motion, vision, calibration, floors, order, record, space_file=space_file)
    executor.method, executor.trace = method, trace
    executor.before_pick=getattr(observation_provider,"validate_pick",None) if observation_provider is not None else None

    def original_store(observation, save):
        if observation.scan_error:
            raise TrayUncertain(observation.scan_error)
        if observation.scan_detections is None:
            raise TrayUncertain("공통 물품 스캔 결과가 없습니다.")
        detections = observation.scan_detections
        if observation_provider is not None:
            from lab_tray_original import SessionStoreAdapter
            adapter=SessionStoreAdapter(executor,observation=observation)
            if normal_store is None:
                return adapter.run(detections,correction,save)
            return adapter.run_callback(lambda:normal_store(detections,save,guarded_motion=adapter))
        if normal_store is None:
            return motion.store_items_planned(detections, order, floors, vision, calibration, correction, save)
        return normal_store(detections, save)

    try:
        result=store_tray(observed_vision, motion.robot, calibration, teaching, dialog, executor,
                         original_store, item_grasp_depth if depth_fn is None else depth_fn,
                         correction, policy=TrayPolicy() if policy is None else policy,
                         method=method, observation_provider=observation_provider)
    except BaseException as error:
        failures=getattr(executor,"last_failures",())
        motion.last_failures=tuple(failures) if isinstance(failures,(list,tuple)) and failures else ("물품",)
        if active:
            _observation_context(motion, observation_provider,
                                 observation_result=getattr(error, "observation_result", None))
            # 원예외를 교체하지 않는다. 실제 파지 상태는 실행 어댑터가 보고한 값을 보존한다.
            motion.tray_auto_recovery_allowed = False
            motion.tray_execution_error = error
            motion.tray_stop_status = (str(getattr(error.status, "value", error.status))
                                       if hasattr(error, "status") else
                                       "user_interrupted" if isinstance(error, KeyboardInterrupt) else "execution_error")
        raise
    motion.last_failures=result.item_failures()
    if active:
        result = _observation_context(motion, observation_provider, result)
        if getattr(motion, "tray_in_hand", False) is True:
            # 정상 반환이라고 보고돼도 파지 상태가 남으면 외부 복구를 허용하지 않는다.
            error = RuntimeError("능동 수납이 파지 상태로 반환했습니다. 자동 복구를 중단합니다.")
            motion.tray_execution_error = error
            motion.tray_stop_status = "execution_error"
            raise error
        previous_error = getattr(motion, "tray_execution_error", None)
        if result.auto_recovery_allowed and isinstance(previous_error, BaseException):
            if isinstance(previous_error, TrayPlanExpired):
                # 파지 전 만료→새 관측으로 정상 완료한 경우의 이전 만료 오류만 정리한다.
                motion.tray_execution_error = None
            else:
                motion.tray_stop_status = "execution_error"
                raise previous_error
        motion.tray_result = result
        motion.tray_stop_status = result.stop_status
        motion.tray_auto_recovery_allowed = result.auto_recovery_allowed
    return result


def run_entry_tray_active(*, session_factory, allow_observation_motion=False, trace=None, **kwargs):
    """기존 run_entry_tray의 관측만 능동 다시점 관측으로 교체하는 명시적 진입점.

    session_factory(context)는 기존 vision/robot/calibration/teaching으로 새 Session을
    만든다. 수납 한 사이클 뒤에는 새 Session을 사용하여 이동한 물품 이력을 재사용하지 않는다.
    기본값으로 실물 이동은 허용하지 않으며 불완전 관측이면 파지/닫기/DB 호출 없이 보류한다.
    """
    from lab_stage_observation.handoff import ActiveObservationProvider
    provider = ActiveObservationProvider(session_factory, allow_observation_motion=allow_observation_motion,
                                         trace=trace)
    return run_entry_tray(observation_provider=provider, trace=trace, **kwargs)
