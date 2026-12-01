"""STEP 6-5: 이동 중 힘·토크, 로봇 상태 및 RG2 파지 감시.

실제 장비 연결 전 가상 통신 시험 전용. 기존 STEP 6-2~4를 재사용하며
정상 판정은 한 번의 샘플에 대한 결과이지 이동 완료/물리 안전 인증이 아니다.
실제 이동의 명령 제출, 동작 완료 검증, 정지 통신 분리는 STEP 6-6에서 연결한다.
"""
from dataclasses import dataclass, replace
import math
from numbers import Real
import time

from .safety_monitor import check_grip, GripCode
from .exception_manager import Action


PROFILES = frozenset(('normal_motion', 'object_approach', 'object_transport',
                      'object_push', 'card_handover', 'drawer_open', 'drawer_close'))


def _positive(v):
    return type(v) in (int, float) and math.isfinite(v) and v > 0


def load_motion_policy(path):
    """가상 설정만 허용. 실물 기준은 별도 승인·검증 후 통합 단계에서 설계한다."""
    import yaml

    with open(path, encoding='utf-8') as f:
        p = yaml.safe_load(f)
    if not isinstance(p, dict) or p.get('real_robot_enabled') is not False:
        raise ValueError('STEP 6-5는 가상 통신 시험 전용입니다.')
    if type(p.get('force_ref')) is not int or p['force_ref'] != 0:
        raise ValueError('가상 시험의 ref는 0만 허용합니다.')
    for key in ('read_timeout_sec', 'cycle_timeout_sec', 'poll_interval_sec'):
        if not _positive(p.get(key)):
            raise ValueError(f'시간 설정 오류: {key}')
    if p['read_timeout_sec'] > p['cycle_timeout_sec']:
        raise ValueError('개별 응답 제한은 감시 주기 전체 제한 이내여야 합니다.')
    if set(p['profiles']) != PROFILES:
        raise ValueError('작업별 감시 프로필 누락 또는 오타')
    for profile in p['profiles'].values():
        if not all(_positive(profile.get(k)) for k in ('max_force_n', 'max_torque_nm')):
            raise ValueError('시험용 힘·토크 제한은 유한한 양수여야 합니다.')
    return p


@dataclass(frozen=True)
class Observation:
    robot_state: int | None = None
    motion_status: int | None = None
    force_n: tuple | None = None
    torque_nm: tuple | None = None
    force_norm_n: float | None = None
    torque_norm_nm: float | None = None
    grip_width_mm: float | None = None
    grip: bool | None = None
    busy: bool | None = None
    received_at: float | None = None


@dataclass(frozen=True)
class MonitorResult:
    ok: bool
    exception_id: str | None
    reason: str
    observation: Observation
    decision: object = None
    stop_result: object = None
    context: object = None


class MotionMonitor:
    """한 번의 이동 감시 주기. 전용 백그라운드 스레드를 임의 생성하지 않는다.

    transport.call(key, fields, timeout)는 STEP 6-4와 동일한 제한 시간 계약.
    read_grip(timeout)는 기존 단일 Modbus 소유자로부터 (RG2Sample, safety_ok)를
    받아야 한다. timeout을 지키는 통신부가 필요하며 내부에서 임의 재접속/쓰기를 하지 않는다.
    received_at은 수신 시각이지 컨트롤러의 측정 시각이 아니다.
    """
    def __init__(self, transport, policy, grip_policy, manager, stop, *,
                 read_grip=None, record=None, clock=time.monotonic):
        if policy.get('real_robot_enabled') is not False:
            raise ValueError('실물 사용 금지: 시험 전용 모듈')
        self.transport, self.policy, self.grip_policy = transport, policy, grip_policy
        self.manager, self.stop = manager, stop
        self.read_grip, self.record, self.clock = read_grip, record, clock

    def poll(self, ctx, profile, *, object_class=None, holding=False):
        """명령 제출 직후부터 완료 확인까지 호출. IDLE 보고만으로 종료하지 않는다.

        holding=True이면 파지된 물품의 폭과 Grip을 반드시 확인한다. 호출자는
        카드/서랍 등의 파지 상태를 명시해야 한다. 오류 시 물리 상태 미확정으로
        처리하고 정지 정책을 적용하며 자동 재이동하지 않는다.
        """
        obs = Observation()
        if self.stop.blocked:
            return MonitorResult(False, 'SY-09', '기존 안전 잠금 유지', obs,
                                 stop_result=self.stop.snapshot())
        active = replace(ctx, moving=True, physical_state_known=False,
                         stopped_confirmed=False, safe_to_retry_motion=False, safe_to_skip=False)
        def fail(eid, reason):
            decision = None
            # 정책 처리 실패도 정지를 건너뛰는 이유가 되지 않도록 별도 보수적 경로 제공.
            try:
                decision = self.manager.handle_exception(eid, active)
                if decision.stop_required and decision.lock_required:
                    sr = self.stop.apply_decision(decision)
                else:
                    sr = self.stop.trip(eid)
                if decision.action == Action.DIAGNOSE:
                    sr = self.stop.diagnose_once()
            except Exception as exc:
                reason += f'; 정책/정지 처리 오류: {exc}'
                sr = self.stop.trip(eid)
            result = MonitorResult(False, eid, reason, obs, decision, sr, ctx)
            if self.record is not None:
                try:
                    self.record(result)
                except Exception:
                    # 기록 실패 때문에 잠금을 해제하거나 다시 움직이지 않는다.
                    pass
            return result

        if profile not in PROFILES or type(holding) is not bool or (holding and not object_class):
            return fail('SY-09', '작업 감시 프로필/파지 대상 설정 오류')
        try:
            limits = self.policy['profiles'][profile]
            if not all(_positive(limits.get(k)) for k in ('max_force_n', 'max_torque_nm')):
                return fail('SY-09', '힘·토크 감시 기준 누락')
            if not math.isfinite(ctx.deadline) or self.clock() >= ctx.deadline:
                return fail('RB-05', '작업 제한 시간 초과')
            deadline = min(ctx.deadline, self.clock() + self.policy['cycle_timeout_sec'])
            def remaining():
                left = deadline - self.clock()
                if left <= 0:
                    raise TimeoutError('감시 주기 제한 시간 초과')
                return min(left, self.policy['read_timeout_sec'])
            def read(key, fields, attr):
                r = self.transport.call(key, fields, remaining())
                remaining()  # 늦게 도착한 정상 응답도 정상 판정에 사용하지 않는다.
                if getattr(r, 'success', None) is not True:
                    raise IOError(f'{key} 응답 실패')
                return getattr(r, attr)
            state = read('get_robot_state', {}, 'robot_state')
            if type(state) is not int:
                raise ValueError('로봇 상태 형식 오류')
            obs = replace(obs, robot_state=state)
            if state == 6:
                return fail('RB-09', '제어기 비상 정지 상태')
            if state not in (1, 2):
                return fail('RB-08', '제어기 이동 허용 상태 아님')
            status = read('check_motion', {}, 'status')
            obs = replace(obs, motion_status=status)
            if type(status) is not int or status not in (0, 1, 2):
                raise ValueError('이동 상태 응답 오류')
            raw = read('get_tool_force', {'ref': self.policy['force_ref']}, 'tool_force')
            if len(raw) != 6 or not all(isinstance(v, Real) and not isinstance(v, bool)
                                       and math.isfinite(v) for v in raw):
                raise ValueError('힘·토크 응답은 유한한 6개 값이어야 합니다.')
            # ROS 고정 배열의 수치 스칼라를 Python float로 변환한다.
            values = tuple(float(v) for v in raw)
            f, t = values[:3], values[3:]
            fn, tn = math.hypot(*f), math.hypot(*t)
            obs = replace(obs, force_n=f, torque_nm=t, force_norm_n=fn,
                          torque_norm_nm=tn, received_at=self.clock())
            # 힘(N)과 토크(Nm)를 합산하지 않는다. 방향별 판정은 좌표계 확인 후 추가.
            # 접촉이 예정된 작업도 별도 프로필을 사용한다. 가상 기준만 등록되어 있다.
            f_over, t_over = fn >= limits['max_force_n'], tn >= limits['max_torque_nm']
            if f_over or t_over:
                specific = {'object_push':'OR-05', 'card_handover':'CD-07',
                            'drawer_open':'DR-02', 'drawer_close':'DR-03'}
                return fail(specific.get(profile, 'RB-06' if f_over else 'RB-07'),
                            f'외력/토크 제한 초과: 힘 {fn:.3f} N, 토크 {tn:.3f} Nm; '
                            f'힘 초과={f_over}, 토크 초과={t_over}')
        except Exception as exc:
            eid = 'RB-05' if self.clock() >= ctx.deadline else 'SY-01'
            return fail(eid, f'로봇 감시 데이터 취득 실패: {exc}')
        if holding:
            try:
                if self.read_grip is None:
                    raise IOError('RG2 읽기 콜백 미연결')
                sample, safety_ok = self.read_grip(remaining())
                remaining()
                obs = replace(obs, grip_width_mm=sample.width_mm, grip=sample.grip, busy=sample.busy)
                code = check_grip(self.grip_policy, object_class, sample,
                                  now=self.clock(), transporting=True, safety_ok=safety_ok)
            except Exception as exc:
                return fail('SY-02', f'RG2 상태 취득 실패: {exc}')
            if code == GripCode.LOST:
                return fail('CD-08' if object_class == 'card' else 'GR-06', '이송 중 파지 이탈/미끄러짐 의심')
            if code != GripCode.OK:
                return fail('GR-10', f'이송 중 RG2 상태 확인 불가: {code.value}')
        if self.clock() >= deadline:
            return fail('RB-05' if self.clock() >= ctx.deadline else 'SY-04', '감시 주기 만료')
        if self.stop.blocked:
            return MonitorResult(False, 'SY-09', '감시 중 공통 잠금 발생', obs,
                                 stop_result=self.stop.snapshot())
        return MonitorResult(True, None, '이번 감시 주기 정상', obs)
