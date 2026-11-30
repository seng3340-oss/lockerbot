"""Read-only analysis of the supplied 47-step M0609 drawer recording.

Joint FK is a nominal model estimate, not a replacement for controller FK.
No robot, ROS, IO or client is created. Source steps retain their original kinds.
"""
import math
import copy

from .doosan_driver import rotation_from_zyz


def vector(values, count):
    if not isinstance(values, (list, tuple)) or len(values) != count or any(
            type(v) not in (int, float) or not math.isfinite(v) for v in values):
        raise ValueError(f"유한한 숫자 {count}개가 필요합니다.")
    return tuple(float(v) for v in values)


def identity():
    return [[float(i == j) for j in range(4)] for i in range(4)]


def multiply(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def origin_transform(xyz, rpy):
    x, y, z = vector(xyz, 3)
    r, p, yaw = vector(rpy, 3)
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(yaw), math.sin(yaw)
    return [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr, x],
            [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr, y],
            [-sp, cp*sr, cp*cr, z], [0., 0., 0., 1.]]


def flange_fk(joint_degrees, model):
    q = vector(joint_degrees, 6)
    if model.get('model') != 'm0609' or model.get('root') != 'base_link' or model.get('flange') != 'link_6':
        raise ValueError('M0609 base_link→link_6 모델이 필요합니다. tool0/base 고정 분기는 포함하지 않습니다.')
    joints = model['joints']
    if len(joints) != 6:
        raise ValueError('6축 체인이 필요합니다.')
    transform = identity()
    for i, (degrees, joint) in enumerate(zip(q, joints), 1):
        if (joint['name'] != f'joint_{i}' or joint['axis'] != [0., 0., 1.]
                or joint['parent'] != ('base_link' if i == 1 else f'link_{i-1}')
                or joint['child'] != f'link_{i}'):
            raise ValueError('M0609 관절 체인 또는 축이 다릅니다.')
        radians = math.radians(degrees)
        if not joint['lower_rad'] <= radians <= joint['upper_rad']:
            raise ValueError(f'joint_{i} 범위를 벗어났습니다.')
        transform = multiply(transform, origin_transform(joint['xyz_m'], joint['rpy_rad']))
        transform = multiply(transform, origin_transform([0, 0, 0], [0, 0, radians]))
    return transform


def tcp_fk(joint_degrees, model, tcp_mm_zyz):
    x, y, z, a, b, c = vector(tcp_mm_zyz, 6)
    tcp = identity()
    rotation = rotation_from_zyz((a, b, c))
    for i in range(3):
        tcp[i][:3] = list(rotation[i])
        tcp[i][3] = (x, y, z)[i] / 1000
    return multiply(flange_fk(joint_degrees, model), tcp)


def position_mm(matrix):
    return [matrix[i][3] * 1000 for i in range(3)]


def rotation_difference(a, b):
    trace = sum(a[i][j] * b[i][j] for i in range(3) for j in range(3))
    return math.degrees(math.acos(max(-1., min(1., (trace-1)/2))))


def recorded_program(recording, level, opening):
    """Preserve distinct open/regrasp/UP/push steps; do not reverse opening."""
    if type(level) is not int or level not in (1, 2) or type(opening) is not bool:
        raise ValueError('서랍 층 1/2와 opening bool이 필요합니다.')
    start, end = {(1, True): (2, 11), (1, False): (13, 23),
                  (2, True): (25, 34), (2, False): (36, 46)}[(level, opening)]
    return tuple(step for step in recording['steps'] if start <= step['number'] <= end)


def analyze_recording(recording, model):
    steps = recording['steps']
    if [s['number'] for s in steps] != list(range(1, 48)):
        raise ValueError('원본 순서 1~47이 필요합니다.')
    current = None
    resolved = {}
    for step in steps:
        if step['kind'] == 'MOVE_JOINT_ABSOLUTE':
            current = tcp_fk(step['joint_deg'], model, recording['tcp_offset_mm_zyz_deg'])
        elif step['kind'] == 'MOVE_LINE_RELATIVE_BASE':
            delta = vector(step['delta_mm_zyz_deg'], 6)
            if current is None or any(abs(v) > 1e-10 for v in delta[3:]):
                raise ValueError('시작 자세와 회전량 0인 BASE 상대 직선 이동만 계산합니다.')
            current = [row[:] for row in current]
            for i in range(3):
                current[i][3] += delta[i] / 1000
        elif step['kind'] not in ('DIGITAL_OUTPUT', 'WAIT'):
            raise ValueError('지원하지 않는 기록 동작입니다.')
        if step['kind'].startswith('MOVE_'):
            resolved[step['number']] = dict(name=step['name'], kind=step['kind'],
                tcp_position_base_mm=position_mm(current), transform_base_tcp_m=current)
    levels = {}
    for level, closed, pulled, regrasp, up, pushed in ((1, 2, 7, 13, 18, 19), (2, 25, 30, 36, 41, 42)):
        xyz = lambda n: resolved[n]['tcp_position_base_mm']
        open_xyz = xyz(pulled)
        levels[str(level)] = dict(
            closed_handle_tcp_base_mm=xyz(closed), recorded_open_handle_tcp_base_mm=open_xyz,
            close_regrasp_tcp_base_mm=xyz(regrasp), close_up_tcp_base_mm=xyz(up),
            close_end_tcp_base_mm=xyz(pushed),
            open_to_regrasp_difference_mm=math.dist(open_xyz, xyz(regrasp)),
            up_displacement_base_mm=[a-b for a, b in zip(xyz(up), xyz(regrasp))],
            closing_is_reverse_of_opening=False,
            opening_source_steps=[s['number'] for s in recorded_program(recording, level, True)],
            closing_source_steps=[s['number'] for s in recorded_program(recording, level, False)])
    return dict(coordinate_source='nominal_M0609_model_FK', controller_fk_verified=False,
        tcp_name=recording['recorded_tcp_name'], tcp_offset_mm_zyz_deg=recording['tcp_offset_mm_zyz_deg'],
        recorded_pull_mm=recording['recorded_command_extension_mm'],
        reported_full_extension_mm=recording['reported_full_extension_mm'],
        active_command_extension_mm=recording['recorded_command_extension_mm'], additional_stroke_mm=0.,
        floor_is_not_handle=True, executable=False, levels=levels, resolved_moves=resolved)


def compensated_program(recording, model, *, level, opening, extension_mm=None):
    """기존 호출 이름을 유지하되 원본 프로그램만 반환한다. 추가 보정 금지.

    사용자가 원본 ±155mm·관절각·UP·DO·대기를 그대로 사용하도록 변경했다.
    과거 160mm 설정은 조용히 적용하지 않고 거절한다. 장비를 실행하지 않는다.
    """
    recorded, = vector([recording['recorded_command_extension_mm']], 1)
    requested, = vector([recorded if extension_mm is None else extension_mm], 1)
    if recorded != 155. or requested != recorded:
        raise ValueError('사용자 원본의 열기 +155mm / 닫기 -155mm만 허용합니다. 추가 5mm 보정은 사용하지 않습니다.')
    analyze_recording(recording, model)
    steps = recorded_program(recording, level, opening)
    expected_delta = (155. if opening else -155., 0., 0., 0., 0., 0.)
    if any(vector(step['delta_mm_zyz_deg'], 6) != expected_delta
           for step in steps if step['kind'] == 'MOVE_LINE_RELATIVE_BASE'):
        raise ValueError('기록된 서랍 이동량이 원본 ±155mm와 다릅니다. 변경한 기록은 실행 계획에 사용하지 않습니다.')
    return tuple(copy.deepcopy(step) for step in steps)


def _rigid(matrix):
    if not isinstance(matrix, (tuple, list)) or len(matrix) != 4:
        raise ValueError('컨트롤러 BASE→TCP의 4×4 변환이 필요합니다.')
    result = [list(vector(row, 4)) for row in matrix]
    if any(abs(a-b) > 1e-7 for a, b in zip(result[3], [0, 0, 0, 1])):
        raise ValueError('잘못된 동차 변환입니다.')
    for i in range(3):
        for j in range(3):
            if abs(sum(result[k][i]*result[k][j] for k in range(3)) - (i == j)) > 1e-5:
                raise ValueError('컨트롤러 변환의 회전 행렬이 잘못되었습니다.')
    a = result
    determinant = (a[0][0]*(a[1][1]*a[2][2]-a[1][2]*a[2][1])
        - a[0][1]*(a[1][0]*a[2][2]-a[1][2]*a[2][0])
        + a[0][2]*(a[1][0]*a[2][1]-a[1][1]*a[2][0]))
    if determinant < .99999:
        raise ValueError('회전 행렬에 반사가 포함되어 있습니다.')
    return result


def resolve_shifted_joint_targets(program, *, active_tcp_name, controller_fk_tcp, controller_ik_tcp):
    """Read-only bridge for vendor FK/IK (BASE→active TCP, translation meters).

    보존된 계산 도구이며 현재 원본 ±155mm 계획은 이 보정을 요청하지 않는다.

    FK(joints_deg, tcp_name) -> 4x4; IK(target, seed_deg, tcp_name) -> joints_deg.
    Callbacks must enforce bounded service timeouts and the original arm branch.
    Only the shifted joints are resolved; no move/IO callback is accepted here.
    Every result still needs current-start and full robot/environment path checks.
    """
    if active_tcp_name != 'grip' or not callable(controller_fk_tcp) or not callable(controller_ik_tcp):
        raise ValueError('활성 grip TCP와 컨트롤러 FK/IK 조회 연결이 필요합니다.')
    result = []
    for source in program:
        step = copy.deepcopy(source)
        if step['kind'] == 'MOVE_JOINT_TO_SHIFTED_TCP':
            seed = vector(step['joint_seed_deg'], 6)
            actual_seed_pose = _rigid(controller_fk_tcp(seed, active_tcp_name))
            target = copy.deepcopy(actual_seed_pose)
            shift = vector(step['base_shift_mm'], 3)
            for i in range(3):
                target[i][3] += shift[i]/1000
            joints = vector(controller_ik_tcp(target, seed, active_tcp_name), 6)
            if (any(abs(v) > limit for v, limit in zip(joints, [360, 360, 150, 360, 360, 360]))
                    or any(abs(a-b) > 15 for a, b in zip(joints, seed))
                    or abs(math.remainder(joints[4], 180)) < 15):
                raise ValueError('보정 IK의 관절 범위·분기·손목 특이점 여유를 확인하지 못했습니다.')
            actual = _rigid(controller_fk_tcp(joints, active_tcp_name))
            if (math.dist(position_mm(actual), position_mm(target)) > 2
                    or rotation_difference(actual, target) > 1):
                raise ValueError('보정한 관절 목표의 컨트롤러 FK가 요청 TCP 목표와 일치하지 않습니다.')
            step.update(kind='MOVE_JOINT_ABSOLUTE', joint_deg=list(joints),
                target_transform_base_tcp_m=target, target_position_base_mm=position_mm(target),
                controller_ik_required=False, controller_fk_checked=True,
                runtime_path_validation_required=True)
        result.append(step)
    return tuple(result)
