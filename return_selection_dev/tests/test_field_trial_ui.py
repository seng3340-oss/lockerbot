"""현장 확인 입력을 실제 터미널처럼 전달하는지 가짜 실행기로 검증한다."""
import os
from pathlib import Path
import queue
import sys
from tempfile import TemporaryDirectory
import unittest

from field_preflight import preflight_items
from field_trial_ui import PAGES, PROMPT, PROMPT_LABELS, SessionProcess, first_record
from field_workflows import WORKFLOWS


class FieldTrialUiTests(unittest.TestCase):
    def test_preflight_distinguishes_files_present_from_readiness(self):
        with TemporaryDirectory() as directory:
            cv_dir = Path(directory) / 'output/window'
            cv_dir.mkdir(parents=True)
            (cv_dir / 'camera_checks.json').write_text('{}')
            items = preflight_items('trial', {}, cv_dir, {'ready': False, 'issue': '검증 미완료'},
                                    {'images': None}, None)
        statuses = {title: status for status, title, _ in items}
        self.assertEqual('차단', statuses['실행기 준비 검사'])
        self.assertEqual('있음', statuses['카메라→BASE 보정 검증'])
        self.assertEqual('누락', statuses['대기·경유·서랍 관측 교시'])
        self.assertEqual('미확인', statuses['수납·반환 드라이버 이미지'])

    def test_workflows_expose_only_existing_trial_pages(self):
        self.assertEqual(list(WORKFLOWS), ['CHECK_IN', 'GO_OUT', 'RETURN', 'CHECK_OUT'])
        self.assertEqual(list(PAGES)[-1], 'preflight')
        for flow in WORKFLOWS.values():
            self.assertLessEqual({target for _, target in flow['links']}, {'card', 'trial', 'capture'})

    def test_workflows_describe_each_situation_boundary(self):
        headings = {key: tuple(title for title, _ in flow['steps'])
                    for key, flow in WORKFLOWS.items()}
        self.assertIn('반복 물품 수납', headings['CHECK_IN'])
        self.assertIn('요청 물품 반환', headings['GO_OUT'])
        self.assertIn('반복 재수납', headings['RETURN'])
        self.assertIn('필수 출입증·전체 결과', headings['CHECK_OUT'])

    def test_check_json_can_be_read_among_command_output(self):
        output = '이미지 확인\n{invalid\n{"stage": "unknown", "ready": false}\n종료\n'
        self.assertEqual(first_record(output, 'stage', 'ready'), {'stage': 'unknown', 'ready': False})
        self.assertIsNone(first_record(output, 'tcp', 'gripper'))

    def test_each_operator_prompt_requires_its_own_response(self):
        events = queue.Queue()
        script = '''
import sys
import time
assert sys.stdin.isatty()
for heading in sys.argv[2:]:
    print(heading, flush=True)
    print('{"path": "fake"}', flush=True)
    print(sys.argv[1][:12], end='', flush=True)
    time.sleep(.03)
    reply = input(sys.argv[1][12:])
    print('reply=' + reply, flush=True)
'''
        job = SessionProcess([sys.executable, '-B', '-c', script, PROMPT, *PROMPT_LABELS[:2]],
                             'store', Path.cwd(), os.environ, events)
        self.addCleanup(lambda: job.process.kill() if job.process.poll() is None else None)
        prompts = []
        while True:
            event, source, value = events.get(timeout=5)
            self.assertIs(job, source)
            if event == 'prompt':
                self.assertIn('path', value)
                self.assertIn(PROMPT_LABELS[len(prompts)], value)
                prompts.append(value)
                job.respond(len(prompts) == 1)
            if event == 'exit':
                self.assertEqual(0, value)
                break
        self.assertEqual(2, len(prompts))
        self.assertIn('reply=확인', job.output)
        self.assertIn('reply=아니오', job.output)
