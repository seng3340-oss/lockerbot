"""STEP 6-2: RG2 파지 판정 및 읽기 전용 Modbus 데이터 변환.

기존 드라이버의 _grip() 계약은 유지한다. 이 모듈은 판정만 반환하며
로봇 이동, 그리퍼 명령, 자동 재시도/정지를 직접 실행하지 않는다.
실물 연결은 단일 Modbus 소유자와 공통 정지 정책 연결 후 별도 구현한다.
"""
from dataclasses import dataclass
from decimal import Decimal
from enum import Enum
import math
import time


class GripCode(str, Enum):
    OK = 'OK'
    WAIT = 'WAIT'
    NO_GRIP = 'GR-01'
    NARROW = 'GR-02'
    WRONG = 'GR-03'
    UNCONFIRMED = 'GR-04'
    LOST = 'GR-06'
    INVALID = 'GR-10'
    CONFIG = 'CONFIG_INVALID'


@dataclass(frozen=True)
class RG2Sample:
    width_mm: float
    busy: bool
    grip: bool
    safety_raw: int
    received_at: float


def decode_registers(registers, received_at):
    """RG2 V2의 268 상태 비트와 275 폭(0.1 mm)을 읽는다.

    Busy/Grip을 제외한 비트는 안전 상태 판정을 위해 원시 마스크로 보존한다.
    """
    if len(registers) != 18 or any(type(x) is not int or not 0 <= x <= 65535 for x in registers):
        raise ValueError('RG2 레지스터 응답 오류')
    status = registers[10]
    return RG2Sample(registers[17] / 10, bool(status & 1), bool(status & 2),
                     status & ~3, received_at)


def read_rg2_sample(client, unit_id=65, clock=time.monotonic):
    """PyModbus 3.16.2의 device_id 인자로 읽기만 수행한다.
    호출자는 기존 Modbus 소유자의 잠금 안에서 호출해야 한다.
    응답 시각은 호스트 수신 시각이며 장비 자체의 측정 시각은 아니다.
    """
    response = client.read_holding_registers(address=258, count=18, device_id=unit_id)
    if response is None or response.isError():
        raise IOError('RG2 Modbus 읽기 실패')
    return decode_registers(response.registers, clock())


def grip_bounds(policy, object_class):
    """비율 경계에서 부동소수점 오판정을 피하기 위해 Decimal을 사용한다."""
    obj = policy['objects'][object_class]
    if obj.get('close_only') is True:
        # 카드는 폭 측정 없이 닫힘 완료(Grip 비트)로만 성공을 판정한다.
        return None, None, None
    dec = lambda v: Decimal(str(v))
    if 'min_width_mm' in obj:
        low, high = dec(obj['min_width_mm']), dec(obj['max_width_mm'])
        inclusive = obj.get('upper_inclusive', False)
    else:
        ref = dec(obj['grip_width_mm'])
        low, high = ref * dec(policy['grip_policy']['lower_ratio']), ref * dec(policy['grip_policy']['upper_ratio'])
        inclusive = False
    if not (low.is_finite() and high.is_finite() and 0 <= low < high <= dec(policy['gripper']['max_opening_mm'])):
        raise ValueError('파지 허용 범위 오류')
    return low, high, inclusive


def check_grip(policy, object_class, sample, *, now=None, transporting=False, safety_ok=False):
    """파지 폭 + Grip + Busy로 분류한다. 이송 중 이상은 GR-06으로 통합.
    safety_ok는 장비별 상태 해석을 완료한 호출자가 명시해야 한다.
    Docker에서는 가상 정상 상태를 전달한다. 미확인 상태는 정상으로 처리하지 않는다.
    """
    now = time.monotonic() if now is None else now
    try:
        low, high, inclusive = grip_bounds(policy, object_class)
        max_age = float(policy['grip_policy']['max_sample_age_sec'])
        if not math.isfinite(max_age) or max_age <= 0:
            return GripCode.CONFIG
    except (KeyError, ValueError, TypeError, ArithmeticError):
        return GripCode.CONFIG
    if (not isinstance(sample, RG2Sample) or safety_ok is not True or sample.safety_raw != 0 or
        type(sample.busy) is not bool or type(sample.grip) is not bool or
        not all(math.isfinite(v) for v in (sample.width_mm, sample.received_at, now)) or
        not 0 <= sample.width_mm <= 110 or not 0 <= now - sample.received_at <= max_age):
        return GripCode.INVALID
    if sample.busy:
        return GripCode.INVALID if transporting else GripCode.WAIT
    if low is None:
        # 카드: 닫힘 완료 + Grip 비트면 폭과 무관하게 성공.
        if transporting and not sample.grip:
            return GripCode.LOST
        return GripCode.OK if sample.grip else GripCode.NO_GRIP
    width = Decimal(str(sample.width_mm))
    too_wide = width > high if inclusive else width >= high
    if transporting and (not sample.grip or width < low or too_wide):
        return GripCode.LOST
    if width < low:
        return GripCode.NARROW if sample.grip else GripCode.NO_GRIP
    if too_wide:
        return GripCode.WRONG
    return GripCode.OK if sample.grip else GripCode.UNCONFIRMED
