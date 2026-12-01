"""카메라 검출점과 실제 TCP 파지점 사이의 회전 종속 보정.

보정값은 BASE 축에 고정하지 않고 TCP 로컬 좌표계에 저장한다. 따라서 손목이
회전하면 같은 장착 오차도 현재 TCP 자세에 맞춰 BASE 좌표에서 함께 회전한다.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path

from .doosan_driver import rotation_from_zyz


def _vector3(value, name):
    if (not isinstance(value, (list, tuple)) or len(value) != 3
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in value)):
        raise ValueError(f'{name}: 유한한 숫자 3개가 필요합니다.')
    return tuple(float(v) for v in value)


def _rotate(rotation, vector):
    return tuple(sum(rotation[row][column] * vector[column] for column in range(3))
                 for row in range(3))


def _inverse_rotate(rotation, vector):
    # 회전행렬의 역행렬은 전치행렬이다.
    return tuple(sum(rotation[row][column] * vector[row] for row in range(3))
                 for column in range(3))


def tcp_local_from_base_offset(reference_tcp_zyz_deg, measured_base_offset_mm):
    """기준 자세에서 실측한 BASE 오차를 TCP 로컬 보정값으로 변환한다."""
    angles = _vector3(reference_tcp_zyz_deg, 'reference_tcp_zyz_deg')
    offset = _vector3(measured_base_offset_mm, 'measured_base_offset_mm')
    return _inverse_rotate(rotation_from_zyz(angles), offset)


def base_offset_from_tcp_local(current_tcp_zyz_deg, tcp_local_offset_mm):
    """현재 TCP 자세에서 적용해야 할 BASE 보정 벡터를 계산한다."""
    angles = _vector3(current_tcp_zyz_deg, 'current_tcp_zyz_deg')
    offset = _vector3(tcp_local_offset_mm, 'tcp_local_offset_mm')
    return _rotate(rotation_from_zyz(angles), offset)


@dataclass(frozen=True)
class GraspCalibration:
    tcp_name: str
    tcp_local_offset_mm: tuple[float, float, float]
    gripper_open_width_mm: float

    def corrected_xyz(self, detected_base_xyz_mm, current_tcp_zyz_deg):
        detected = _vector3(detected_base_xyz_mm, 'detected_base_xyz_mm')
        offset = base_offset_from_tcp_local(current_tcp_zyz_deg, self.tcp_local_offset_mm)
        return tuple(detected[i] + offset[i] for i in range(3))

    def base_offset(self, current_tcp_zyz_deg):
        return base_offset_from_tcp_local(current_tcp_zyz_deg, self.tcp_local_offset_mm)


def load_grasp_calibration(path):
    data = json.loads(Path(path).read_text())
    required = {'schema_version', 'tcp_name', 'tcp_local_offset_mm', 'gripper_open_width_mm',
                'reference_measurement'}
    if not isinstance(data, dict) or set(data) != required or data['schema_version'] != 1:
        raise ValueError('파지 보정 파일 형식 또는 schema_version이 올바르지 않습니다.')
    if not isinstance(data['tcp_name'], str) or not data['tcp_name'].strip():
        raise ValueError('tcp_name이 필요합니다.')
    local = _vector3(data['tcp_local_offset_mm'], 'tcp_local_offset_mm')
    width = data['gripper_open_width_mm']
    if type(width) not in (int, float) or not math.isfinite(width) or not 0 < width <= 110:
        raise ValueError('gripper_open_width_mm는 0 초과 110 이하의 값이어야 합니다.')

    # 사람이 기록한 기준 실측과 저장된 로컬값이 불일치하면 잘못된 보정을 막는다.
    reference = data['reference_measurement']
    if not isinstance(reference, dict) or set(reference) != {'tcp_zyz_deg', 'base_offset_mm'}:
        raise ValueError('reference_measurement 형식이 올바르지 않습니다.')
    calculated = tcp_local_from_base_offset(reference['tcp_zyz_deg'], reference['base_offset_mm'])
    if math.dist(local, calculated) > 0.01:
        raise ValueError('기준 실측값과 TCP 로컬 보정값이 일치하지 않습니다.')
    return GraspCalibration(data['tcp_name'], local, float(width))
