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
from lab_tray_types import TrayPolicy, TrayUncertain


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
        return LabVision.scan_items(capture, captured_robot, calibration, *args, **kwargs)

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
                   depth_fn=None, policy=None, trace=None, space_file=None):
    """기존 객체로 A 방식만 실행하고 TrayResult를 반환한다. 원본 스캔은 1회/관측이다.

    normal_store(detections, record)는 일반 수납 원본 콜백이다. 생략하면 원본 계획 수납을
    직접 호출한다. 겹침 경로에는 floors 또는 기존 space_file 교시가 필요하다.
    근태/DB 스키마를 바꾸지 않으며, record(label, kind, location)는 호출부 그대로 사용한다.
    장비 오류·Ctrl+C는 그대로 전파하고 소유자의 정지/종료 처리를 대신하지 않는다.
    """
    from lab_entry import item_grasp_depth
    from lab_tray_flow import store_tray
    from lab_tray_motion import TrayMotion

    if not callable(record):
        raise TypeError("record(label, kind, location) 콜백이 필요합니다.")
    if normal_store is not None and not callable(normal_store):
        raise TypeError("normal_store(detections, record)는 호출 가능한 원본 수납 함수여야 합니다.")
    dialog = _RearrangementCallback(wait_rearrangement)
    observed_vision = borrow_vision(vision, trace=trace)
    order = tuple(level_order)
    executor = TrayMotion(motion, vision, calibration, floors, order, record, space_file=space_file)
    executor.method, executor.trace = "center_normal", trace

    def original_store(observation, save):
        if observation.scan_error:
            raise TrayUncertain(observation.scan_error)
        if observation.scan_detections is None:
            raise TrayUncertain("공통 물품 스캔 결과가 없습니다.")
        detections = observation.scan_detections
        if normal_store is None:
            return motion.store_items_planned(detections, order, floors, vision, calibration, correction, save)
        return normal_store(detections, save)

    return store_tray(observed_vision, motion.robot, calibration, teaching, dialog, executor,
                      original_store, item_grasp_depth if depth_fn is None else depth_fn,
                      correction, policy=TrayPolicy() if policy is None else policy,
                      method="center_normal")
