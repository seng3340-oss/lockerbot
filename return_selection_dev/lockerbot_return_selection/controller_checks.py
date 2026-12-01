"""실제 제어기의 읽기 전용 FK·IK로 경로 후보를 검사한다.

TCP 경로·관절 한계·해의 연속성을 검사한다. 로봇 링크/주변 물체의
3차원 충돌 검사를 대신하지 않으며, 이동 요청을 보내지 않는다.
"""
import math

from .doosan_driver import doosan_posx, rotation_from_zyz, rotation_error_degrees
from .teaching import TaughtPose
from .teaching_conversion import teaching_entry_from_dsr

SERVICES = {
    'fkin': ('Fkin', 'motion/fkin'), 'ikin': ('Ikin', 'motion/ikin'),
    'get_current_posj': ('GetCurrentPosj', 'aux_control/get_current_posj'),
    'get_solution_space': ('GetSolutionSpace', 'aux_control/get_solution_space'),
    'move_joint': ('MoveJoint', 'motion/move_joint'),
}


def pose(values, name='controller_checked'):
    row = teaching_entry_from_dsr(list(values), space='task', mode='absolute', reference='base', taught=True)
    return TaughtPose(name, 'dr_base', 'grip', tuple(row['position']), tuple(row['orientation']))


def six(values):
    result = [float(v) for v in values]
    if len(result) != 6 or not all(math.isfinite(v) for v in result):
        raise ValueError('제어기 좌표 응답은 유한한 숫자 6개여야 합니다.')
    return result


def close(a, b, mm=2., degrees=1.):
    return (math.dist(a[:3], b[:3]) <= mm and
            rotation_error_degrees(rotation_from_zyz(a[3:]), rotation_from_zyz(b[3:])) <= degrees)


def shift_tool_z(values, mm):
    rotation = rotation_from_zyz(values[3:])
    return [values[i] + rotation[i][2]*mm for i in range(3)] + list(values[3:])


def blend(a, b, fraction):
    pa, pb = pose(a), pose(b)
    qa, qb = pa.orientation, pb.orientation
    dot = sum(x*y for x, y in zip(qa, qb))
    if dot < 0:
        qb, dot = tuple(-v for v in qb), -dot
    angle = math.acos(max(-1., min(1., dot)))
    if angle < 1e-7:
        q = qa
    else:
        q = tuple((math.sin((1-fraction)*angle)*x + math.sin(fraction*angle)*y)/math.sin(angle)
                  for x, y in zip(qa, qb))
    return list(doosan_posx(TaughtPose('sample', 'dr_base', 'grip',
        tuple(x+(y-x)*fraction for x, y in zip(pa.position, pb.position)), q)))


class ControllerChecks:
    def __init__(self, driver):
        self.driver, self.frame = driver, None
        self.samples = 0

    def read(self, key, fields=None):
        return self.driver._call(key, fields or {}, self.driver.clock()+3)

    @staticmethod
    def joints(q):
        q = six(q)
        if any(abs(v) > (150 if i == 2 else 360) for i, v in enumerate(q)):
            raise ValueError('M0609 관절 한계를 넘는 IK 결과입니다.')
        if abs(math.sin(math.radians(q[4]))) < math.sin(math.radians(3)):
            raise ValueError('J5 특이점 부근입니다. 관측 자세·접근 방향을 다시 확인하세요.')
        return q

    def workspace(self, p):
        self.driver.policy.workspace.validate(self.driver.teaching, (pose(p),))

    def fk(self, q):
        result = six(self.read('fkin', {'pos': list(q), 'ref': 0}).conv_posx)
        return shift_tool_z(result, 250.) if self.frame == 'flange' else result

    def snapshot(self):
        self.driver._ready(self.driver.clock()+5)
        q = self.joints(self.read('get_current_posj').pos)
        tcp = six(self.read('get_current_pose', {'space_type': 1}).pos)
        flange = six(self.read('get_flange_pose', {'ref': 0}).pos)
        if not close(shift_tool_z(flange, 250.), tcp):
            raise ValueError('실제 grip TCP가 플랜지 기준 [0,0,250,0,0,0]과 다릅니다.')
        raw = six(self.read('fkin', {'pos': q, 'ref': 0}).conv_posx)
        if close(raw, tcp):
            self.frame = 'tcp'
        elif close(raw, flange):
            self.frame = 'flange'
        else:
            raise ValueError('제어기 FK가 실제 TCP·플랜지 어느 쪽과도 일치하지 않습니다.')
        self.samples = 0
        # 현재 자세의 역기구학도 왕복 검사한다. 성공 플래그만 믿지 않는다.
        self.ik(tcp, q)
        return q, tcp

    def ik(self, tcp, previous):
        branch = int(self.read('get_solution_space', {'pos': list(previous)}).sol_space)
        if not 0 <= branch <= 7:
            raise ValueError('제어기 IK 해 공간 응답 오류')
        request = shift_tool_z(tcp, -250.) if self.frame == 'flange' else list(tcp)
        q = self.joints(self.read('ikin', {'pos': request, 'sol_space': branch, 'ref': 0}).conv_posj)
        if max(abs(a-b) for a, b in zip(q, previous)) > 30:
            raise ValueError('IK 관절 해가 급변합니다. 경로를 나눠 다시 교시하세요.')
        if not close(self.fk(q), tcp):
            raise ValueError('IK 결과를 FK로 되돌린 목표가 일치하지 않습니다.')
        self.samples += 1
        return q

    def line(self, start, end, q):
        self.workspace(start)
        count = max(1, math.ceil(math.dist(start[:3], end[:3])/25),
                    math.ceil(rotation_error_degrees(rotation_from_zyz(start[3:]), rotation_from_zyz(end[3:]))/5))
        for i in range(1, count+1):
            p = blend(start, end, i/count)
            self.workspace(p)
            q = self.ik(p, q)
        return q

    def joint(self, start, end):
        end = self.joints(end)
        count = max(1, math.ceil(max(abs(a-b) for a, b in zip(start, end))/5))
        for i in range(1, count+1):
            q = self.joints([a+(b-a)*i/count for a, b in zip(start, end)])
            self.workspace(self.fk(q))
            self.samples += 1
        return end

    def commands(self, commands):
        q, p = self.snapshot()
        for command in commands:
            if command.pose:
                end = list(doosan_posx(command.pose))
                q, p = self.line(p, end, q), end
        return dict(검사='제어기 FK·IK, 관절 한계·연속성, TCP 작업 범위', 검사점=self.samples,
                    FK기준=self.frame, 주의='로봇 몸체·케이블·주변 구조물 충돌은 현장 경로 검토 필요')

    def recording(self, steps):
        q, p = self.snapshot()
        rows = []
        for step in steps:
            if step['kind'] == 'MOVE_JOINT_ABSOLUTE':
                q = self.joint(q, step['joint_deg'])
                p = self.fk(q)
            elif step['kind'] in ('MOVE_LINE_RELATIVE_BASE', 'MOVE_LINE_ABSOLUTE'):
                if step['kind'] == 'MOVE_LINE_RELATIVE_BASE':
                    delta = step['delta_mm_zyz_deg']
                    if abs(delta[0]) != 155 or any(delta[1:]):
                        raise ValueError('원본 ±155mm BASE 이동만 허용합니다.')
                    end = [a+b for a, b in zip(p, delta)]
                else:
                    end = six(step['pos'])
                q, p = self.line(p, end, q), end
            else:
                continue
            rows.append(dict(원본단계=step['number'], 이름=step['name'], 관절각=q[:], BASE_grip=p[:]))
        return dict(검사점=self.samples, FK기준=self.frame, 경로=rows,
                    주의='관절 이동의 로봇 몸체 충돌은 현장 검토 필요')
