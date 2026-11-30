"""사용자 원본 관절·BASE 상대 이동·DO·대기 실행 어댑터.

원본 내부 단계를 변경하지 않는다. CV 대기 위치까지의 연결 이동은
별도 단계로 표시하고 같은 FK·IK 검사와 현장 검토를 거친다.
"""
import hashlib
import json
import math
from pathlib import Path

from .controller_checks import close, six
from .doosan_driver import doosan_posx
from .session_trial import teaching_for

ROOT = Path(__file__).resolve().parents[1]
SOURCE_SHA = 'eac0ab69d9951ca5e693d5ceb7c4f034b388b27d7b83b263f3126229ef41e5db'


def recording():
    raw = ROOT/'drawer_teaching/recorded_motion.txt'
    data = json.loads((ROOT/'drawer_teaching/recorded_motion.json').read_text())
    if hashlib.sha256(raw.read_bytes()).hexdigest() != SOURCE_SHA or data['source_sha256'] != SOURCE_SHA:
        raise ValueError('원본 서랍 파일이 변경됐습니다. 자동 실행하지 않습니다.')
    # 원본을 정리한 단계 목록도 별도 고정 지문으로 검사한다.
    digest = hashlib.sha256(json.dumps(data['steps'],sort_keys=True,separators=(',',':'),ensure_ascii=False).encode()).hexdigest()
    if digest != '73512dd66f23cd968dd654ee845245364b9812d8593291e230320ba09ed12c22':
        raise ValueError('서랍 실행 단계가 원본 txt와 일치하지 않습니다.')
    return data['steps']


def program(config, opening):
    steps = recording()
    level = config.get('drawer_level', 1)
    if type(level) is not int or level not in (1, 2):
        raise ValueError('서랍 층은 1 또는 2여야 합니다.')
    safe, random = steps[0], steps[11 if level == 1 else 34]
    if opening:
        result = [safe] + (steps[1:12] if level == 1 else steps[24:35])
        result = result + [dict(safe, number='연결-안전관절', name='원본 Safe Point로 복귀')]
    else:
        result = [dict(safe, number='연결-안전관절'), dict(random, number='연결-원본대기')]
        result += steps[12:24] if level == 1 else steps[35:47]
    for name in ('transit', 'park'):
        p = teaching_for(config).require((name,))[0]
        result.append(dict(number='연결-'+name, name='CV '+name+' 연결 직선 이동',
                           kind='MOVE_LINE_ABSOLUTE', pos=list(doosan_posx(p))))
    return result


class RecordedDrawer:
    def __init__(self, trial):
        self.trial, self.driver = trial, trial.driver

    def execute(self, opening):
        t, d = self.trial, self.driver
        t.verify_park()
        steps = program(t.config, opening)
        expected = 'closed' if opening else 'open'
        actual = t.state.get('drawer_state')
        if actual is None and opening:
            if not t.confirm('DRAWER_INITIAL_CLOSED', {'안내':'선택한 서랍이 완전히 닫혀 있고 그리퍼가 비었는지 확인',
                                                       '서랍층':t.config.get('drawer_level',1)}):
                raise ValueError('서랍 초기 닫힘 상태 확인이 필요합니다.')
        elif actual != expected:
            raise ValueError('서랍 상태가 맞지 않거나 미확정입니다. 현장 확인 없이 재실행하지 않습니다.')
        for index in (1, 2):
            if d._call('get_ctrl_box_digital_output', {'index':index}, d.clock()+3).value != 0:
                raise ValueError('DO1·DO2가 모두 OFF인 상태에서 시작하세요.')
        if abs(d._sample(d.clock(),d.clock()+3).width_mm-80)>3:
            raise ValueError('원본 서랍 동작은 빈 그리퍼를 80mm로 연 상태에서 시작하세요.')
        report = d.controller_checks.recording(steps)
        if not t.confirm('REVIEW_RECORDED_DRAWER', {'서랍층':t.config.get('drawer_level',1),
            '동작':'열기' if opening else '닫기', '원본이동_mm':155, '추가보정_mm':0,
            '전체단계':steps, '제어기검사':report}):
            raise ValueError('원본 서랍·추가 연결 경로 실행을 승인하지 않았습니다.')
        t.state['drawer_state'] = 'in_progress'
        t.save(t.state['stage'])
        active = None
        holding = False
        try:
            for step in steps:
                t.log('DRAWER_STEP_BEGIN', str(step['number'])+' '+step['name'], step=step)
                kind = step['kind']
                deadline = d.clock()+t.config['command_timeout_seconds']
                if kind == 'DIGITAL_OUTPUT':
                    index = step['index']
                    if step['value']:
                        if active is not None:
                            raise ValueError('서랍 DO 출력 중복')
                        active = index  # ON 응답이 유실돼도 같은 출력의 OFF만 정리한다.
                    t.mutation_attempted = True
                    d._action('set_ctrl_box_digital_output', {'index':index,'value':int(step['value'])}, deadline)
                    if not step['value']:
                        active = None
                    holding = index == 1
                elif kind == 'WAIT':
                    t.sleep(step['seconds'])
                    d._ready(d.clock()+3)
                else:
                    d._ready(deadline)
                    busy, grip = d._grip(deadline)
                    if busy or grip != holding:
                        raise ValueError('서랍 이동 전 실제 파지 상태가 기대와 다릅니다.')
                    if not holding:
                        sample = d._sample(d.clock(), deadline)
                        # 첫 이동은 빈 그리퍼면 허용. 손잡이 해제 후에는 프리셋 도달 확인.
                        if any(s['kind']=='DIGITAL_OUTPUT' for s in steps[:steps.index(step)]) and abs(sample.width_mm-80)>3:
                            raise ValueError('손잡이 해제 후 실제 개방 폭이 80mm 프리셋과 다릅니다.')
                    self.move(step, holding, deadline)
                t.log('DRAWER_STEP_DONE', str(step['number'])+' 실제 응답 완료')
            t.verify_park()
            t.state['drawer_state'] = 'open' if opening else 'closed'
            t.save(t.state['stage'])
        except BaseException:
            if active is not None:
                try:
                    d.transport.call('set_ctrl_box_digital_output', {'index':active,'value':0}, 1.)
                except BaseException:
                    pass
            t.state['drawer_state'] = 'unknown'
            t.save(t.state['stage'])
            raise

    def move(self, step, holding, deadline):
        d, t = self.driver, self.trial
        kind = step['kind']
        if kind == 'MOVE_JOINT_ABSOLUTE':
            key, target = 'move_joint', step['joint_deg']
            fields = dict(pos=target, vel=float(t.config.get('joint_speed_deg_s',10.)),
                          acc=float(t.config.get('joint_acceleration_deg_s2',20.)), mode=0)
        else:
            key = 'move_line'
            relative = kind == 'MOVE_LINE_RELATIVE_BASE'
            raw = step['delta_mm_zyz_deg'] if relative else step['pos']
            if relative and (abs(raw[0]) != 155 or any(raw[1:])):
                raise ValueError('원본 ±155mm 이동이 아닙니다.')
            start = six(d._call('get_current_pose',{'space_type':1},deadline).pos)
            target = [a+b for a,b in zip(start,raw)] if relative else raw
            fields = dict(pos=raw, vel=list(d.settings.velocity), acc=list(d.settings.acceleration),ref=0,mode=int(relative))
        fields.update(time=0.,radius=0.,blend_type=0,sync_type=1)
        t.mutation_attempted = True
        d._action(key,fields,deadline)
        while True:
            d._remaining(deadline)
            state = d._call('get_robot_state',{},deadline).robot_state
            motion = d._call('check_motion',{},deadline).status
            if state not in (1,2) or motion not in (0,1,2):
                raise ValueError('서랍 이동 중 로봇 상태가 달라졌습니다.')
            if holding and d._grip(deadline) != (False,True):
                raise ValueError('서랍 이동 중 손잡이 파지 유실')
            if motion == 0 and state == 1:
                if key == 'move_joint':
                    actual = six(d._call('get_current_posj',{},deadline).pos)
                    reached = max(abs(a-b) for a,b in zip(actual,target)) <= .5
                else:
                    actual = six(d._call('get_current_pose',{'space_type':1},deadline).pos)
                    reached = close(actual,target,mm=3,degrees=2)
                if reached:
                    return
            t.sleep(min(.1,d._remaining(deadline)))
