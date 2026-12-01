"""STEP 6-3: 예외 대응 판단 및 재시도 예산 관리.

장비 명령은 전혀 실행하지 않는다. 다음 단계의 공통 정지 경로와
Executor가 반환된 결정을 적용해야 한다. 물리 상태가 불명확할 때
재파지/밀기/물품 제외를 허용하지 않는 것이 설계 의도다.
"""
from dataclasses import dataclass
from enum import Enum
import math
import threading
import time


class Action(str, Enum):
    RETRY = 'RETRY'
    DIAGNOSE = 'DIAGNOSE'
    RECORD_ONLY = 'RECORD_ONLY'
    BLOCK = 'BLOCK'
    SKIP = 'SKIP'
    STOP = 'STOP'
    LOCK = 'LOCK'


@dataclass(frozen=True)
class Context:
    """동일 작업/물품/단계 ID는 재시도 중 변경하지 않는다.

    deadline: monotonic 절대 시각. 안전 관련 기본값은 모두 False.
    safe_to_skip: 물품 지지/해제, 위치 및 후속 경로까지 확인한 호출자만 True.
    safe_to_retry_motion: 재접근 경로와 상태를 확인한 호출자만 True.
    """
    task_id: str
    item_id: str
    stage: str
    deadline: float
    moving: bool = False
    physical_state_known: bool = False
    stopped_confirmed: bool = False
    safe_to_retry_motion: bool = False
    safe_to_skip: bool = False
    optional_item: bool = False
    empty_stage_confirmed: bool = False
    alignment_mode: str = ''


@dataclass(frozen=True)
class Decision:
    exception_id: str
    action: Action
    retry_kind: str
    retry_count: int
    retry_limit: int
    admin_required: bool
    reason: str
    # 정지/잠금의 실행 결과가 아니라 호출자에게 요구하는 조치다.
    stop_required: bool = False
    lock_required: bool = False


def load_policy(path):
    """정책 오타나 누락은 실행 전에 발견한다."""
    import yaml

    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f)
    expected = {f'{g}-{i:02}' for g,n in [('CV',10),('GR',10),('CD',11),('OR',8),('DR',3),('RB',10),('SY',10)] for i in range(1,n+1)} - {'GR-07'}
    if set(data['policies']) != expected:
        raise ValueError('61개 예외 ID 불일치')
    kinds = {'read','plan','motion','align','diagnostic','record','skip','block','stop','lock'}
    for v in data['policies'].values():
        if type(v['retries']) is not int or v['retries'] < 0 or v['kind'] not in kinds or type(v['admin']) is not bool:
            raise ValueError('예외 정책 오류')
    if type(data['stage_retry_limit']) is not int or data['stage_retry_limit'] <= 0:
        raise ValueError('단계 재시도 상한 오류')
    if data['alignment_limits'] != {'separate':1,'lay_down':2}:
        raise ValueError('밀기 예산 설정 오류')
    return data


class ExceptionManager:
    """하나의 작업 실행기가 공유하는 예외 예산. 실제 정지 래치는 STEP 6-4에서 구현."""
    def __init__(self, policy, *, clock=time.monotonic):
        self.policy = policy
        self.clock = clock
        self._counts = {}
        self._stage_counts = {}
        self._push_counts = {}
        self._blocked_tasks = set()
        self._lock = threading.Lock()

    def reserve_push(self, ctx, mode):
        """최초 밀기 포함 예산을 원자적으로 예약. 서로 다른 CV 오류도 같은 예산 사용.
        실제 명령 직전 호출하며 경로 검사 및 공통 정지 래치 확인은 호출자 책임.
        """
        with self._lock:
            key = (ctx.task_id, ctx.item_id, mode)
            limit = self.policy['alignment_limits'].get(mode, 0)
            if (ctx.task_id in self._blocked_tasks or not self._motion_ok(ctx)
                    or not self._time_ok(ctx) or self._push_counts.get(key,0) >= limit):
                return False
            self._push_counts[key] = self._push_counts.get(key,0)+1
            return True

    def _time_ok(self, c):
        return math.isfinite(c.deadline) and self.clock() < c.deadline

    @staticmethod
    def _motion_ok(c):
        return not c.moving and c.physical_state_known and c.stopped_confirmed and c.safe_to_retry_motion

    def handle_exception(self, exception_id, ctx):
        """판정과 재시도 예산 예약을 한 번에 수행한다.

        호출당 재시도 예약은 최대 한 번. 로그 조회용으로 재호출하지 않는다.
        상태 진단은 정지 요청과 함께 반환할 수 있으나 이동 재실행을 뜻하지 않는다.
        """
        eid = getattr(exception_id, 'value', exception_id)
        with self._lock:
            v = self.policy['policies'].get(eid)
            base = (ctx.task_id,ctx.item_id,ctx.stage)
            key = (*base,eid)
            count = self._counts.get(key,0)
            limit = v['retries'] if v else 0
            kind = v['kind'] if v else 'lock'
            admin = v['admin'] if v else True
            def result(action, reason, *, stop=False, lock=False):
                if lock:
                    self._blocked_tasks.add(ctx.task_id)
                return Decision(eid,action,kind,self._counts.get(key,0),limit,admin or lock,reason,stop,lock)
            def reserve():
                if (count >= limit or self._stage_counts.get(base,0) >= self.policy['stage_retry_limit'] or not self._time_ok(ctx)):
                    return False
                self._counts[key]=count+1
                self._stage_counts[base]=self._stage_counts.get(base,0)+1
                return True
            # 보호/충돌/시간 초과는 최소 한 번 진단만 허용. 자동 구동 재개 금지.
            if kind == 'diagnostic':
                if reserve():
                    return result(Action.DIAGNOSE,'정지 요청 및 상태 재확인만 허용',stop=True,lock=True)
                return result(Action.LOCK,'진단 예산 종료',stop=ctx.moving,lock=True)
            if ctx.task_id in self._blocked_tasks:
                return result(Action.LOCK,'이전 미확정 상태로 작업 차단',stop=ctx.moving,lock=True)
            if kind in ('stop','lock') or ctx.moving:
                return result(Action.STOP if kind=='stop' or ctx.moving else Action.LOCK,'후속 명령 차단 및 상태 확인',stop=kind=='stop' or ctx.moving,lock=True)
            if kind == 'record' and reserve():
                return result(Action.RECORD_ONLY,'DB 기록만 재시도')
            if kind in ('read','plan') and reserve():
                return result(Action.RETRY,'데이터/계획만 재시도')
            if kind in ('motion','align') and self._motion_ok(ctx) and reserve():
                return result(Action.RETRY,'확인된 안전 상태에서만 재실행 계획 허용')
            # 빈 트레이는 출근 스캔에 한하여 호출자가 명시적으로 확인해야 한다.
            if eid=='CV-01' and ctx.empty_stage_confirmed and ctx.stage=='check_in_scan' and ctx.physical_state_known and ctx.stopped_confirmed:
                return result(Action.SKIP,'빈 스테이지: 카드만 처리')
            # 좌표변환 실패, 장비/기록 문제 및 카드/서랍 실패는 일반 물품 제외로 숨기지 않는다.
            skippable = eid.startswith(('CV-','GR-','OR-')) or eid=='SY-10'
            if skippable and eid not in {'CV-07','GR-05','GR-08','GR-09','GR-10','CV-01','OR-08'} and ctx.optional_item and ctx.physical_state_known and ctx.stopped_confirmed and ctx.safe_to_skip:
                return result(Action.SKIP,'안전한 개별 물품 제외')
            return result(Action.BLOCK,'재시도 불가 또는 예산 종료',lock=not ctx.physical_state_known or kind=='record' or eid=='CV-07')
