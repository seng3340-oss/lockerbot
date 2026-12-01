"""단계별 시험에 현재 CV 관측을 공급한다. 수동 물품 좌표로 대체하지 않는다."""
import hashlib
import json
import math
from pathlib import Path
import time
import uuid

from .doosan_driver import DriverCommand, rotation_error_degrees, rotation_from_quaternion
from .session_trial import TrialSession, atomic_json, command_rows, teaching_for
from .teaching import TaughtPose
from .teaching_conversion import teaching_entry_from_dsr


class CVProvider:
    def __init__(self, directory, geometry_path, *, clock=time.time, sleep=time.sleep):
        self.directory, self.geometry_path = Path(directory), Path(geometry_path)
        self.clock, self.sleep = clock, sleep

    def readiness(self):
        if (self.directory/'camera_check_pending').exists():
            raise ValueError('새 카메라 기준점 검증을 완료해야 합니다.')
        geometry = json.loads(self.geometry_path.read_text())
        surfaces = json.loads((self.directory / 'cv_surfaces.json').read_text())
        checks = json.loads((self.directory / 'camera_checks.json').read_text())
        transform = hashlib.sha256(json.dumps(geometry['T_flange_color_optical'], sort_keys=True).encode()).hexdigest()
        if geometry.get('calibration_confirmed') is not True or set(surfaces) != {'tray', 'drawer'}:
            raise ValueError('확인한 hand-eye와 트레이·열린 서랍 작업 영역이 필요합니다.')
        if surfaces['drawer'].get('opening_command_mm') != 155:
            raise ValueError('서랍 작업 영역을 원본 +155mm 명령에 해당하는 열림 상태에서 다시 지정하세요.')
        references = checks.get('points', [])
        if len(references) < 3 or checks.get('transform_id') != transform:
            raise ValueError('현재 보정값에 대한 독립 기준점 3개 검증이 필요합니다.')
        vectors = []
        for row in references:
            measured, expected = row['camera_base_m'], row['reference_base_mm']
            if (len(measured) != 3 or len(expected) != 3 or
                    any(type(v) not in (int, float) or not math.isfinite(v) for v in (*measured, *expected)) or
                    math.dist(measured, [v/1000 for v in expected]) > .003):
                raise ValueError('현재 카메라→BASE 기준점 오차가 3mm를 넘거나 형식이 잘못됐습니다.')
            vectors.append([v/1000 for v in expected])
        a, b = ([vectors[i][j] - vectors[0][j] for j in range(3)] for i in (1, 2))
        cross = [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]
        if math.sqrt(sum(v*v for v in cross)) < .001:
            raise ValueError('카메라 기준점은 한 줄에 몰리지 않게 선택하세요.')
        for surface in surfaces.values():
            if surface.get('transform_id') != transform or surface.get('serial') != checks.get('serial'):
                raise ValueError('작업 영역·기준점·현재 카메라 보정값이 일치하지 않습니다.')
        return hashlib.sha256(json.dumps([surfaces, checks, geometry['T_flange_color_optical']], sort_keys=True).encode()).hexdigest()

    def ask(self, kind, surface, label, *, above_bottom=None, held_shape=None, finger_axis_tool_deg=None,
            pick_tcp_above_bottom_mm=None, check_state=None):
        if type(finger_axis_tool_deg) not in (int,float) or not math.isfinite(finger_axis_tool_deg) or not -180 <= finger_axis_tool_deg <= 180:
            raise ValueError('실제 grip 툴 기준 그리퍼 개폐 축이 필요합니다.')
        expected_digest = self.readiness()
        requested_at = self.clock()
        request = dict(request_id=uuid.uuid4().hex, requested_at=requested_at, kind=kind, surface=surface, label=label)
        request['finger_axis_tool_deg'] = finger_axis_tool_deg
        if kind == 'pick':
            if type(pick_tcp_above_bottom_mm) not in (int,float) or not math.isfinite(pick_tcp_above_bottom_mm) or not 3<=pick_tcp_above_bottom_mm<=35:
                raise ValueError('실측한 차 키 파지 시 TCP와 물품 바닥의 높이 차이 3~35mm가 필요합니다.')
            request['pick_tcp_above_bottom_mm'] = pick_tcp_above_bottom_mm
        if above_bottom is not None:
            request['tcp_above_item_bottom_m'] = above_bottom
        if held_shape is not None:
            request.update(held_width_m=held_shape['held_width_m'], held_length_m=held_shape['held_length_m'])
        atomic_json(self.directory / 'cv_request.json', request)
        last_error = '카메라 창의 응답이 없습니다.'
        deadline = requested_at + 10
        while self.clock() < deadline:
            if self.readiness() != expected_digest:
                raise ValueError('CV 작업 영역·보정값이 요청 도중 변경됐습니다.')
            if check_state is not None:
                check_state()
            try:
                answer = json.loads((self.directory / 'cv_response.json').read_text())
                if answer.get('request_id') != request['request_id']:
                    raise ValueError('이전 CV 요청의 응답입니다.')
                if answer.get('error'):
                    raise ValueError(answer['error'])
                now = self.clock()
                if (answer.get('kind') != kind or answer.get('surface') != surface or answer.get('label') != label
                        or answer['camera_stamp'] < requested_at or not 0 <= now-answer['camera_stamp'] <= 2
                        or not 0 <= now-answer['created_at_unix'] <= 2):
                    raise ValueError('현재 요청 이후의 최신 CV 영상이 필요합니다.')
                values = answer['target_mm_zyz_deg'] + answer['observed_tcp']
                if len(values) != 12 or any(type(v) not in (int, float) or not math.isfinite(v) for v in values):
                    raise ValueError('CV 목표·관측 자세 형식 오류')
                if self.readiness() != expected_digest:
                    raise ValueError('CV 작업 영역·보정값이 요청 도중 변경됐습니다.')
                return answer
            except (OSError, ValueError, KeyError, TypeError) as exc:
                last_error = str(exc)
            self.sleep(.1)
        raise ValueError('최신 CV 목표를 얻지 못했습니다: ' + last_error)


def target_pose(answer):
    value = teaching_entry_from_dsr(answer['target_mm_zyz_deg'], space='task', mode='absolute', reference='base', taught=True)
    return TaughtPose('cv_' + answer['surface'], 'dr_base', 'grip', tuple(value['position']), tuple(value['orientation']))


class CVTrialSession(TrialSession):
    def __init__(self, *args, cv, **kwargs):
        super().__init__(*args, **kwargs)
        self.cv = cv

    def holding_check(self, holding):
        self.driver._ready(self.driver.clock() + 3)
        if self.driver._grip(self.driver.clock() + 3) != (False, holding):
            raise ValueError('CV 대기 중 실제 파지·그리퍼 정지 상태가 달라졌습니다.')

    def observe(self, kind, surface, *, holding=False, above_bottom=None, held_shape=None):
        if self.cv.readiness() != self.state['cv_workspace_sha256']:
            raise ValueError('준비 이후 CV 작업 영역·보정 자료가 바뀌었습니다.')
        answer = self.cv.ask(kind, surface, self.config['label'], above_bottom=above_bottom, held_shape=held_shape,
                             finger_axis_tool_deg=self.config['finger_axis_tool_deg'],
                             pick_tcp_above_bottom_mm=self.config.get('car_key_tcp_above_bottom_mm'),
                             check_state=lambda: self.holding_check(holding))
        actual = self.driver._call('get_current_pose', {'space_type': 1}, self.driver.clock() + 3).pos
        def rotation(values):
            converted = teaching_entry_from_dsr([float(v) for v in values], space='task', mode='absolute', reference='base')
            return rotation_from_quaternion(converted['orientation'])
        if (math.dist(actual[:3], answer['observed_tcp'][:3]) > 3 or
                rotation_error_degrees(rotation(actual), rotation(answer['observed_tcp'])) > 2):
            raise ValueError('CV 촬영 때와 현재 TCP 위치가 다릅니다.')
        self.log('CV_TARGET', '최신 CV로 ' + ('집기 위치' if kind == 'pick' else '빈 적치 위치') + ' 계산', evidence=answer)
        return answer

    def high(self, pose, surface):
        # 서랍 높이 60mm와 테두리 여유를 포함한 접근 높이. 경로는 별도 검토한다.
        clearance = max(self.config['clearance_mm']/1000, .080 if surface == 'drawer' else .030)
        return TaughtPose(pose.name + '_above', pose.frame_id, pose.tcp_frame,
                         (*pose.position[:2], pose.position[2] + clearance), pose.orientation)

    def run_commands(self, commands):
        self.driver.policy.workspace.validate(self.driver.teaching, tuple(c.pose for c in commands if c.pose))
        report = self.driver.controller_checks.commands(commands)
        self.log('CONTROLLER_PATH_CHECK', '명령 전 제어기 FK·IK 경로 검사 완료', report=report)
        for command in commands:
            self.log('COMMAND_BEGIN', 'CV 단계: ' + command_rows((command,))[0]['action'], command=command_rows((command,))[0])
            self.mutation_attempted = True
            deadline = self.driver.clock() + self.config['command_timeout_seconds']
            if command.kind == 'MOVE_LINE':
                self.driver._move(command, deadline)
            else:
                self.driver._ready(deadline)
                self.driver._gripper(command.kind == 'GRIPPER_CLOSE', deadline)
            deadline = self.driver.clock() + 3
            sample = self.driver._sample(self.driver.clock(), deadline)
            actual = self.driver._call('get_current_pose', {'space_type': 1}, deadline).pos
            self.log('COMMAND_DONE', '실제 도달·파지 피드백 확인', tcp_base_mm_zyz_deg=[float(v) for v in actual],
                     width_mm=sample.width_mm, busy=sample.busy, grip=sample.grip_detected)

    def review(self, commands, **evidence):
        self.driver.policy.workspace.validate(self.driver.teaching, tuple(c.pose for c in commands if c.pose))
        report = self.driver.controller_checks.commands(commands)
        if not self.confirm('REVIEW_SESSION_PATH', {'현재 CV 경로': command_rows(commands), '제어기 검사':report, **evidence}):
            raise ValueError('표시된 CV·이동 경로 실행을 시작하지 않았습니다.')

    def execute(self, operation):
        if operation not in ('store', 'return'):
            raise ValueError('수납 또는 반환만 지원합니다.')
        expected = 'prepared' if operation == 'store' else 'stored'
        if self.state['stage'] != expected:
            raise ValueError('현재 단계에서 실행할 수 없습니다: ' + self.state['stage'])
        self.driver.require_ready(gripper=True)
        if self.state.get('cv_workspace_sha256') != self.cv.readiness():
            raise ValueError('준비 이후 CV 영역·보정값이 변경됐습니다.')
        self.verify_park()
        poses = {p.name: p for p in teaching_for(self.config).require(('park', 'transit', 'drawer_view'))}
        source, destination = ('tray', 'drawer') if operation == 'store' else ('drawer', 'tray')
        source_view, destination_view = ('park', 'drawer_view') if operation == 'store' else ('drawer_view', 'park')
        static = [DriverCommand('MOVE_LINE', poses['transit']), DriverCommand('MOVE_LINE', poses['drawer_view']),
                  DriverCommand('MOVE_LINE', poses['transit']), DriverCommand('MOVE_LINE', poses['park'])]
        self.review(static, 안내='정적 관측·중간 이동 경로입니다. 물품 위치는 이후 최신 CV로 구합니다.')
        self.save('in_progress_' + operation)
        try:
            self.operate_drawer(True)
            self.run_commands((DriverCommand('GRIPPER_OPEN'),))
            if source_view != 'park':
                self.run_commands((DriverCommand('MOVE_LINE', poses['transit']), DriverCommand('MOVE_LINE', poses[source_view])))
            pick = self.observe('pick', source)
            pose = target_pose(pick)
            high = self.high(pose, source)
            take = (DriverCommand('MOVE_LINE', high), DriverCommand('MOVE_LINE', pose),
                    DriverCommand('GRIPPER_CLOSE'), DriverCommand('MOVE_LINE', high, True),
                    DriverCommand('MOVE_LINE', poses['transit'], True),
                    DriverCommand('MOVE_LINE', poses[destination_view], True))
            self.review(take, CV=pick)
            refreshed = self.observe('pick', source)
            if math.dist(pick['target_mm_zyz_deg'][:3], refreshed['target_mm_zyz_deg'][:3]) > 3:
                raise ValueError('검토 중 물품의 CV 집기 위치가 바뀌었습니다.')
            if abs(math.remainder(pick['target_mm_zyz_deg'][3] - refreshed['target_mm_zyz_deg'][3], 180)) > 5:
                raise ValueError('검토 중 물품 파지 방향이 바뀌었습니다.')
            self.run_commands(take)
            place = self.observe('place', destination, holding=True, above_bottom=pick['tcp_above_item_bottom_m'], held_shape=pick)
            pose = target_pose(place)
            high = self.high(pose, destination)
            put = (DriverCommand('MOVE_LINE', high, True), DriverCommand('MOVE_LINE', pose, True),
                   DriverCommand('GRIPPER_OPEN'), DriverCommand('MOVE_LINE', high),
                   DriverCommand('MOVE_LINE', poses[destination_view]))
            self.review(put, CV=place)
            refreshed = self.observe('place', destination, holding=True, above_bottom=pick['tcp_above_item_bottom_m'], held_shape=pick)
            if math.dist(place['target_mm_zyz_deg'][:3], refreshed['target_mm_zyz_deg'][:3]) > 3:
                raise ValueError('검토 중 빈 적치 영역이 바뀌었습니다.')
            self.run_commands(put)
            observed = self.observe('pick', destination)
            if math.dist(observed['target_mm_zyz_deg'][:2], place['target_mm_zyz_deg'][:2]) > 10:
                raise ValueError('놓은 뒤 CV 재인식 위치가 목표와 다릅니다.')
            if destination_view != 'park':
                self.run_commands((DriverCommand('MOVE_LINE', poses['transit']), DriverCommand('MOVE_LINE', poses['park'])))
            self.verify_park()
            self.operate_drawer(False)
            self.save('stored' if operation == 'store' else 'returned')
            self.log('SESSION_DONE', ('CV 수납' if operation == 'store' else 'CV 반환') + '·목적지 재인식 완료')
        except BaseException as exc:
            if self.mutation_attempted:
                try:
                    response = self.driver.transport.call('move_stop', {'stop_mode': 1}, 1.)
                    stop = '정지 요청 응답 수신' if getattr(response, 'success', None) is True else '정지 응답 미확인'
                except BaseException:
                    stop = '정지 응답 미확인'
            else:
                stop = '장비 명령 전 중단'
            self.save('unknown')
            self.log('SESSION_INTERRUPTED', f'CV 단계 중단: {exc}; {stop}. 자동 재집기·해제하지 않습니다.')
            raise
