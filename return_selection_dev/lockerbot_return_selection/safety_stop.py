"""STEP 6-4: 공통 명령 차단 및 제어기 정지 상태 확인.

설계 의도: 기존 이동 잠금을 기다리지 않고 정지를 요청하고, 서비스 성공
응답과 제어기의 정지 상태 보고를 분리한다. 이 모듈은 제어기 자체의
안전 기능을 대체하지 않는다. 실제 장비 연결은 STEP 6-6에서 수행한다.
"""
from dataclasses import dataclass, replace
from enum import Enum
import math
import threading
import time


class MotionBlocked(RuntimeError):
    """안전 잠금 상태에서 신규 장비 명령이 요청됨."""


class StopState(str, Enum):
    LOCKED = 'LOCKED'  # 후속 명령 차단, 정지 여부 미확인
    CHECKING = 'CHECKING'
    CONTROLLER_IDLE = 'CONTROLLER_IDLE'  # 제어기 보고 기준, 물리 안전 인증 아님
    UNCONFIRMED = 'UNCONFIRMED'


@dataclass(frozen=True)
class StopResult:
    exception_id: str
    state: StopState
    stop_requested: bool = False
    stop_ack: bool | None = None
    idle_samples: int = 0
    robot_state: int | None = None
    motion_status: int | None = None
    admin_required: bool = False
    admin_delivered: bool = False
    errors: tuple = ()

    @property
    def stop_confirmed(self):
        """연속된 제어기 IDLE 보고를 의미하며 실제 무동력 상태를 보증하지 않는다."""
        return self.state == StopState.CONTROLLER_IDLE


@dataclass(frozen=True)
class StopSettings:
    # 정지 모드는 제어기 매뉴얼과 팀 정책에 따라 명시적으로 주입한다.
    stop_mode: int
    request_timeout_sec: float = 1.0
    confirmation_timeout_sec: float = 3.0
    poll_interval_sec: float = 0.1
    consecutive_idle_samples: int = 2

    def __post_init__(self):
        if type(self.stop_mode) is not int or self.stop_mode not in (0, 1, 2, 3):
            raise ValueError('정지 모드를 명시해야 합니다.')
        for v in (self.request_timeout_sec, self.confirmation_timeout_sec, self.poll_interval_sec):
            if type(v) not in (int, float) or not math.isfinite(v) or v <= 0:
                raise ValueError('시간 설정은 유한한 양수여야 합니다.')
        if type(self.consecutive_idle_samples) is not int or self.consecutive_idle_samples < 2:
            raise ValueError('정지 확인에는 연속 2회 이상의 상태 보고가 필요합니다.')


class SafetyStop:
    """실행기 전체에서 인스턴스 하나를 공유한다.

    transport.call(key, fields, timeout): 기존 ROS 서비스 통신 규격과 동일.
    호출은 제한 시간 내 반환해야 한다. 정지 통신부는 이동 통신의 완료를
    기다리는 잠금과 분리해야 한다. 실제 연결은 이 계약을 검증한 후 적용한다.
    submit_command에는 즉시 반환하는 비동기 전송 함수만 전달한다.
    잠금 해제/자동 복구/자동 그리퍼 개방 API는 의도적으로 제공하지 않는다.
    """
    def __init__(self, transport, settings, *, notify_admin=None, record=None,
                 clock=time.monotonic, sleep=time.sleep):
        self.transport = transport
        self.settings = settings
        self.notify_admin = notify_admin
        self.record = record
        self.clock = clock
        self.sleep = sleep
        self._guard = threading.Lock()
        self._result = None
        self._checking = False
        self._stop_attempted = False
        self._diagnosed = False

    @property
    def blocked(self):
        with self._guard:
            return self._result is not None

    def snapshot(self):
        with self._guard:
            return self._result

    def submit_command(self, submit, *args, **kwargs):
        """잠금 검사와 비동기 명령 제출을 직렬화한다. future 대기는 잠금 밖에서.

        이미 제출된 명령은 취소되었다고 가정하지 않는다. 실제 통신 연결 시
        진행 중/미결 명령 추적 및 정지 후 지연 명령 실행 방지 검증이 필요하다.
        """
        with self._guard:
            if self._result is not None:
                raise MotionBlocked('공통 안전 잠금: 신규 장비 명령 금지')
            return submit(*args, **kwargs)

    def apply_decision(self, decision):
        """STEP 6-3 Decision의 정지/잠금 요청을 실행한다. RETRY 등은 호출자 처리."""
        if not (decision.stop_required or decision.lock_required):
            return self.snapshot()
        return self.trip(decision.exception_id, request_stop=decision.stop_required,
                         admin_required=decision.admin_required)

    def trip(self, exception_id, *, request_stop=True, admin_required=True):
        """먼저 잠금을 활성화한 뒤 정지 요청. 동시 호출에도 정지 명령은 한 번만.

        첫 호출이 잠금만 요구한 경우 후속 정지 요청은 허용한다. 다른 스레드가
        처리 중이면 현재 스냅샷을 반환하며, 정지 완료로 해석하면 안 된다.
        """
        with self._guard:
            if self._result is None:
                self._result = StopResult(str(exception_id), StopState.LOCKED,
                                          admin_required=admin_required)
            elif admin_required and not self._result.admin_required:
                self._result = replace(self._result, admin_required=True)
            run_stop = request_stop and not self._stop_attempted
            if run_stop:
                self._stop_attempted = True
                self._checking = True
                self._result = replace(self._result, state=StopState.CHECKING, stop_requested=True)
            elif self._checking:
                return self._result
        if not run_stop:
            return self._publish()
        errors = []
        ack = None
        try:
            r = self.transport.call('move_stop', {'stop_mode': self.settings.stop_mode},
                                    self.settings.request_timeout_sec)
            ack = getattr(r, 'success', None) is True
            if not ack:
                errors.append('MoveStop 성공 응답 없음')
        except Exception as e:
            errors.append(f'MoveStop 응답 실패: {e}')
        return self._confirm(ack=ack, errors=errors)

    def diagnose_once(self):
        """추가 진단 1회: 상태 읽기만 수행하며 정지/이동 명령을 재전송하지 않는다."""
        with self._guard:
            if self._result is None or not self._stop_attempted or self._checking or self._diagnosed:
                return self._result
            self._diagnosed = True
            self._checking = True
            self._result = replace(self._result, state=StopState.CHECKING)
            ack = self._result.stop_ack
        return self._confirm(ack=ack, errors=[])

    def _confirm(self, *, ack, errors):
        deadline = self.clock() + self.settings.confirmation_timeout_sec
        samples = 0
        robot_state = motion_status = None
        confirmed = False
        confirmation_available = getattr(self.transport, 'stop_confirmation_available', None)
        can_confirm = confirmation_available is None or confirmation_available()
        if not can_confirm:
            errors.append('전송된 명령의 실행 여부가 미확정입니다.')
        try:
            while can_confirm and self.clock() < deadline:
                try:
                    def read(key, field):
                        left = deadline - self.clock()
                        if left <= 0:
                            raise TimeoutError('정지 확인 제한 시간 초과')
                        r = self.transport.call(key, {}, min(left, self.settings.request_timeout_sec))
                        value = getattr(r, field, None)
                        if getattr(r, 'success', None) is not True or type(value) is not int:
                            raise RuntimeError(f'{key} 유효 응답 없음')
                        return value
                    motion_status = read('check_motion', 'status')
                    robot_state = read('get_robot_state', 'robot_state')
                    # 보수적으로 STANDBY(1) + IDLE(0)만 확인으로 인정한다.
                    # 보호정지/비상정지는 별도 관리자 확인 대상으로 잠금을 유지한다.
                    samples = samples + 1 if motion_status == 0 and robot_state == 1 and self.clock() < deadline else 0
                    if samples >= self.settings.consecutive_idle_samples:
                        confirmed = True
                        break
                except Exception as e:
                    samples = 0
                    errors.append(f'정지 상태 조회 실패: {e}')
                remaining = deadline - self.clock()
                if remaining > 0:
                    self.sleep(min(remaining, self.settings.poll_interval_sec))
        except Exception as e:
            errors.append(f'정지 확인 루프 실패: {e}')
        with self._guard:
            self._result = replace(self._result,
                state=StopState.CONTROLLER_IDLE if confirmed else StopState.UNCONFIRMED,
                stop_ack=ack, idle_samples=samples, robot_state=robot_state,
                motion_status=motion_status, admin_required=self._result.admin_required or not confirmed or ack is not True,
                errors=self._result.errors + tuple(errors))
            self._checking = False
        return self._publish()

    def _publish(self):
        # 알림/기록 실패가 잠금을 해제하지 않는다. 전달 성공은 콜백의 True 응답으로만 인정.
        # 호출자는 같은 사건 ID의 알림/기록 중복을 제거하도록 구현한다.
        result = self.snapshot()
        if result.admin_required and not result.admin_delivered and self.notify_admin is not None:
            try:
                delivered = self.notify_admin(result) is True
                if delivered:
                    with self._guard:
                        self._result = replace(self._result, admin_delivered=True)
            except Exception as e:
                with self._guard:
                    self._result = replace(self._result, errors=self._result.errors + (f'관리자 알림 실패: {e}',))
        if self.record is not None:
            try:
                self.record(self.snapshot())
            except Exception as e:
                with self._guard:
                    self._result = replace(self._result, errors=self._result.errors + (f'기록 실패: {e}',))
        return self.snapshot()
