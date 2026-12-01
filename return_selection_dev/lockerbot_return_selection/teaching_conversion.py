"""1차 프로젝트의 BASE mm·ZYZ 각도를 현재 티칭 JSON 형식으로 변환한다.

1차 goal_mapping.py의 Rz(A)Ry(B)Rz(C) → quaternion_xyzw 공식을
표준 라이브러리로 재사용한다. ROS 임포트, 파일 쓰기, TCP 설정은 하지 않는다.
관절각이나 상대 이동량은 시작 자세 없이는 절대 TCP 좌표가 될 수 없다.
"""

import math


def teaching_entry_from_dsr(pose, *, space, mode, reference, taught=False):
    """실측한 BASE 절대 작업 자세 6값을 티칭 항목 하나로 바꾼다.

    입력: [X_mm, Y_mm, Z_mm, A_deg, B_deg, C_deg], intrinsic ZYZ.
    출력: position(m), orientation(x,y,z,w), taught. 실제 점검 전에는
    taught=False를 유지한다. 이 함수는 측정값의 물리적 정확도를 판정하지 않는다.
    """
    if space != "task":
        raise ValueError("posj 관절각은 변환할 수 없습니다. 실제 TCP의 작업 좌표(posx)를 읽으세요.")
    if mode != "absolute" or reference != "base":
        raise ValueError("BASE 기준 절대 작업 좌표만 입력하세요. 상대 이동·TOOL·사용자 좌표는 지원하지 않습니다.")
    if type(taught) is not bool:
        raise ValueError("taught는 bool이어야 합니다.")
    if not isinstance(pose, (list, tuple)) or len(pose) != 6:
        raise ValueError("X,Y,Z,A,B,C 실측값 6개가 필요합니다.")
    try:
        valid = all(type(value) in (int, float) and math.isfinite(value) for value in pose)
    except OverflowError:
        valid = False
    if not valid:
        raise ValueError("좌표와 각도는 유한한 숫자여야 합니다.")

    x, y, z, a, b, c = (float(value) for value in pose)
    a, b, c = (math.radians(value) for value in (a, b, c))
    # 1차의 goal_mapping.py와 같은 ZYZ 공식이다. 일반적인 RPY/XYZ가 아니다.
    quaternion = [
        -math.sin(b / 2) * math.sin((a - c) / 2),
        math.sin(b / 2) * math.cos((a - c) / 2),
        math.cos(b / 2) * math.sin((a + c) / 2),
        math.cos(b / 2) * math.cos((a + c) / 2),
    ]
    # 부동소수점 반올림 오차만 정규화한다. 입력 각도 규약을 추정하지 않는다.
    norm = math.sqrt(sum(value * value for value in quaternion))
    quaternion = [value / norm for value in quaternion]
    return {
        "position": [x / 1000, y / 1000, z / 1000],
        "orientation": quaternion,
        "taught": taught,
    }
