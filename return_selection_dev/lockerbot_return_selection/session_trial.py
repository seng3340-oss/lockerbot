"""기존 두산·DO 그리퍼 실행부를 사용하는 단계별 단일 물품 현장 시험.

CV 목표를 추정하지 않는다. 작업자가 기록한 grip TCP 자세만 사용한다.
운영 DB 및 안전·예외 브랜치와 분리된 시험 기록을 사용한다.
"""
from dataclasses import replace
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import time

from .doosan_driver import DriverCommand, doosan_posx, rotation_error_degrees, rotation_from_quaternion
from .teaching import RobotTeaching, TeachingEntry
from .teaching_conversion import teaching_entry_from_dsr

POINTS = {"park": "대기 위치", "transit": "트레이와 서랍 사이의 여유 이동 위치",
          "tray": "트레이의 물품 집기·놓기 위치", "drawer": "열린 서랍의 물품 놓기·집기 위치"}
VIEW_POINTS = {'park': '트레이 관측·수동 서랍 조작 대기 위치', 'transit': '여유 있는 중간 이동 위치',
               'drawer_view': '열린 서랍 내부를 볼 수 있는 관측 위치'}


def atomic_json(path, data):
    path = Path(path)
    temporary = path.with_suffix(path.suffix + '.tmp')
    with temporary.open('w', encoding='utf-8') as stream:
        json.dump(data, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write('\n')
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)


def teaching_for(config):
    entries = []
    for name in VIEW_POINTS if config.get('mode') == 'cv' else POINTS:
        raw = config['points'].get(name)
        if raw is None:
            entries.append(TeachingEntry(name, 'points.' + name, None, None, False))
        else:
            value = teaching_entry_from_dsr(raw, space='task', mode='absolute', reference='base', taught=True)
            entries.append(TeachingEntry(name, 'points.' + name, tuple(value['position']),
                                         tuple(value['orientation']), True))
    # 서랍 손잡이·카메라 관측 자세를 쓰지 않는 별도 시험용 티칭 집합이다.
    return RobotTeaching(Path('session_config.json'), 'dr_base', 'grip', tuple(entries), (), ())


def commands_for(config, operation):
    if config.get('mode') == 'cv':
        raise ValueError('CV 모드는 고정 물품 좌표를 사용하지 않습니다. 최신 관측을 요청하세요.')
    if operation not in ('store', 'return'):
        raise ValueError('수납(store) 또는 반환(return)만 허용합니다.')
    teaching = teaching_for(config)
    poses = {p.name: p for p in teaching.require(tuple(POINTS))}
    clearance = config['clearance_mm']
    if type(clearance) not in (int, float) or not math.isfinite(clearance) or not 0 < clearance <= 300:
        raise ValueError('현장에서 확인한 위쪽 여유높이 0 초과~300mm를 입력하세요.')
    source, target = (poses['tray'], poses['drawer']) if operation == 'store' else (poses['drawer'], poses['tray'])
    if math.dist(source.position, target.position) < .01:
        raise ValueError('트레이와 서랍의 실제 좌표가 구분되지 않습니다.')
    def above(pose):
        return replace(pose, name=pose.name + '_above',
                       position=(*pose.position[:2], pose.position[2] + clearance / 1000))
    pick_high, place_high = above(source), above(target)
    return (
        DriverCommand('GRIPPER_OPEN'), DriverCommand('MOVE_LINE', pick_high),
        DriverCommand('MOVE_LINE', source), DriverCommand('GRIPPER_CLOSE'),
        DriverCommand('MOVE_LINE', pick_high, True), DriverCommand('MOVE_LINE', poses['transit'], True),
        DriverCommand('MOVE_LINE', place_high, True), DriverCommand('MOVE_LINE', target, True),
        DriverCommand('GRIPPER_OPEN'), DriverCommand('MOVE_LINE', place_high),
        DriverCommand('MOVE_LINE', poses['transit']), DriverCommand('MOVE_LINE', poses['park']),
    )


def command_rows(commands):
    names = {'MOVE_LINE': '직선 이동', 'GRIPPER_OPEN': '그리퍼 열기', 'GRIPPER_CLOSE': '그리퍼 닫기'}
    return [dict(number=i + 1, action=names[c.kind], point=c.pose.name if c.pose else None,
                 base_mm_zyz_deg=list(doosan_posx(c.pose)) if c.pose else None,
                 holding=c.requires_grip) for i, c in enumerate(commands)]


class TrialSession:
    def __init__(self, folder, config, driver, confirm, *, sleep=time.sleep, clock=time.monotonic):
        self.folder, self.config, self.driver = Path(folder), config, driver
        self.confirm, self.sleep, self.clock = confirm, sleep, clock
        self.state_path = self.folder / 'session_state.json'
        self.state = json.loads(self.state_path.read_text())
        self.mutation_attempted = False

    def log(self, event, message, **details):
        row = dict(at=datetime.now(timezone.utc).isoformat(), session_id=self.state['session_id'],
                   event=event, message=message, **details)
        with (self.folder / 'events.jsonl').open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + '\n')
            stream.flush()
            os.fsync(stream.fileno())
        print(f"[{row['at']}] {message}", flush=True)

    def save(self, stage):
        self.state['stage'] = stage
        atomic_json(self.state_path, self.state)

    def verify_park(self):
        driver = self.driver
        driver._ready(driver.clock() + 5)
        park = teaching_for(self.config).require(('park',))[0]
        actual = driver._call('get_current_pose', {'space_type': 1}, driver.clock() + 5).pos
        value = teaching_entry_from_dsr([float(v) for v in actual], space='task', mode='absolute', reference='base')
        if (math.dist(value['position'], park.position) > driver.settings.position_tolerance_m or
                rotation_error_degrees(rotation_from_quaternion(value['orientation']),
                                       rotation_from_quaternion(park.orientation)) > driver.settings.orientation_tolerance_deg):
            raise ValueError('현재 TCP가 기록한 대기 위치와 다릅니다. 펜던트에서 대기 위치로 이동한 뒤 실행하세요.')
        if driver._grip(driver.clock() + 5) != (False, False):
            raise ValueError('서랍 수동 조작 전 그리퍼가 정지·빈 상태여야 합니다.')

    def manual_drawer(self, opening):
        self.verify_park()
        action = '열어' if opening else '닫아'
        self.log('MANUAL_DRAWER_BEGIN', f'로봇은 대기 중입니다. 서랍을 직접 {action} 주세요. 최소 10초 대기합니다.')
        end = self.clock() + 10
        for remaining in range(10, 0, -1):
            print(f'서랍 수동 조작: {remaining}초', flush=True)
            self.sleep(max(0, end - (remaining - 1) - self.clock()))
        # 시간 경과를 완료 증거로 간주하지 않는다. 손을 뺀 뒤 작업자가 완료를 알린다.
        if not self.confirm('DRAWER_OPEN_DONE' if opening else 'DRAWER_CLOSED_DONE',
                            {'안내': f'서랍을 {"원본 +155mm 명령에 해당하는 위치까지 열고" if opening else "닫고"} 손을 뺐으면 확인'}):
            raise ValueError('서랍 수동 조작이 완료되지 않았습니다.')
        self.verify_park()
        self.log('MANUAL_DRAWER_DONE', '작업자가 서랍 개방 완료를 확인했습니다.' if opening else '작업자가 서랍 폐쇄 완료를 확인했습니다.')

    def operate_drawer(self, opening):
        mode = self.config.get('drawer_mode', 'manual')
        if mode == 'manual':
            return self.manual_drawer(opening)
        if mode != 'recorded':
            raise ValueError('서랍 모드는 manual 또는 recorded여야 합니다.')
        from .recorded_drawer_runtime import RecordedDrawer
        return RecordedDrawer(self).execute(opening)

    def execute(self, operation):
        expected = 'prepared' if operation == 'store' else 'stored'
        if self.state['stage'] != expected:
            raise ValueError(f'단계 순서가 다릅니다: 현재 {self.state["stage"]}, 필요한 단계 {expected}')
        commands = commands_for(self.config, operation)
        driver = self.driver
        driver.require_ready(gripper=True)
        driver.policy.workspace.validate(driver.teaching, tuple(c.pose for c in commands if c.pose))
        self.verify_park()
        if not self.confirm('REVIEW_SESSION_PATH', {'작업': '수납' if operation == 'store' else '반환',
                                                     '경로': command_rows(commands)}):
            raise ValueError('작업자가 경로 실행을 시작하지 않았습니다.')
        # 별도 프로세스가 같은 단계를 재실행하지 못하도록 실제 명령 전에 저장한다.
        self.save('in_progress_' + operation)
        try:
            self.manual_drawer(True)
            driver._command_attempted = False
            for i, command in enumerate(commands):
                self.log('COMMAND_BEGIN', f'{i + 1}/{len(commands)} ' + command_rows((command,))[0]['action'],
                         command=command_rows((command,))[0])
                self.mutation_attempted = True
                deadline = driver.clock() + self.config['command_timeout_seconds']
                if command.kind == 'MOVE_LINE':
                    driver._move(command, deadline)
                else:
                    driver._ready(deadline)
                    driver._gripper(command.kind == 'GRIPPER_CLOSE', deadline)
                feedback_deadline = driver.clock() + 5
                sample = driver._sample(driver.clock(), feedback_deadline)
                actual = driver._call('get_current_pose', {'space_type': 1}, feedback_deadline).pos
                self.log('COMMAND_DONE', f'{i + 1}/{len(commands)} 실제 완료 피드백 확인',
                         tcp_base_mm_zyz_deg=[float(v) for v in actual], width_mm=sample.width_mm,
                         busy=sample.busy, grip=sample.grip_detected)
            self.verify_park()
            destination = '서랍' if operation == 'store' else '트레이'
            if not self.confirm('ITEM_AT_DESTINATION', {'안내': f'같은 물품이 {destination}에 놓였는지 직접 확인'}):
                raise ValueError('목적지의 실제 물품을 확인하지 못했습니다.')
            self.manual_drawer(False)
            self.save('stored' if operation == 'store' else 'returned')
            self.log('SESSION_DONE', ('수납' if operation == 'store' else '반환') + ' 단계 완료')
        except BaseException as exc:
            # 로그/상태 저장 오류도 실제 중단으로 취급한다. 임의 해제·자동 재시도하지 않는다.
            stop = '장비 명령 전 중단'
            if self.mutation_attempted:
                try:
                    response = driver.transport.call('move_stop', {'stop_mode': 1}, 1.)
                    stop = '정지 요청 응답 수신' if getattr(response, 'success', None) is True else '정지 응답 미확인'
                except BaseException:
                    stop = '정지 응답 미확인'
            self.save('unknown')
            self.log('SESSION_INTERRUPTED', f'단계 중단: {exc}; {stop}. 실물 확인이 필요합니다.')
            raise

    def finish(self):
        if self.state['stage'] != 'returned':
            raise ValueError('반환 완료 후 종료하세요. 미확정 단계는 자동 초기화하지 않습니다.')
        self.verify_park()
        self.save('complete')
        self.log('SESSION_COMPLETE', '시험 종료. 추가 이동·그리퍼 명령을 보내지 않습니다.')
