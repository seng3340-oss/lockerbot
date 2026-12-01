"""데이터셋 촬영 v2 구성으로 단계별 현장 시험을 실행하는 Tkinter 화면."""
from __future__ import annotations

import argparse
import base64
import io
import codecs
from datetime import datetime
import errno
import json
import os
from pathlib import Path
import pty
import queue
import re
import signal
import subprocess
import sys
import threading
import time

from field_capture import CAMERAS, MODELS, OUTCOMES, TASKS, Episode, model_info
from field_preflight import docker_inventory, preflight_items
from field_workflows import WORKFLOWS


DARK, BG, PANEL = '#142333', '#edf2f6', '#ffffff'
INK, MUTED, BORDER = '#182b3b', '#40586c', '#d2dce5'
OK, WARN, ERROR, BLUE = '#16715b', '#8b5b08', '#b33244', '#225e84'
FONT = 'Noto Sans CJK KR'
PROMPT = '완료했으면 확인, 중단하려면 아니오: '
PROMPT_LABELS = (
    '표시된 전체 직선 경로·자세·여유높이를 펜던트에서 검토한 후 실행',
    '서랍을 완전히 열고 손을 뺐는지 확인',
    '서랍을 닫고 손을 뺐는지 확인',
    '목적지에 같은 물품이 있는지 확인',
)
STEPS = {'prepare': ('setup', '연결·인식 준비'), 'store': ('prepared', '수납'),
         'return': ('stored', '반환'), 'finish': ('returned', '종료 확인')}
STAGES = {'setup': '설정', 'prepared': '수납 대기', 'stored': '반환 대기',
          'returned': '종료 확인 대기', 'complete': '완료', 'unknown': '미확정',
          'in_progress_store': '수납 중', 'in_progress_return': '반환 중'}
HELPERS = {'driver': '실기 드라이버', 'watch': '자세 수신', 'camera': '카메라 창',
           'card-driver': '카드 V5 실기 드라이버'}
CARD_ACTIONS = {'card-verify': '실행 환경 확인', 'card-preview': '카드 미리보기',
                'card-driver': '카드용 드라이버 시작', 'card-stop': '카드용 드라이버 종료',
                'card-execute': '실기 집기 실행'}
CARD_DONE = '카드 확인 자세로 복귀해 RG2를 열었어.'
PAGES = {'setup': '현장 준비', 'trial': '수납·반환 시험', 'card': '카드 받기',
         'capture': '데이터 수집', 'workflow': '업무 시나리오', 'safety': '안전·복구',
         'preflight': '실행 전 확인'}
SITUATION_HELP = {
    '출근': '카드 집기는 카드 받기 시험에서 시작합니다. 출근 전체 실행은 인증·수납 단계 연결이 필요합니다.',
    '외출': '요청 물품 반환을 확인하려면 수납·반환 시험을 엽니다. 외출 전체 실행은 준비 중입니다.',
    '외출복귀': '물품 재수납은 수납·반환 시험에서 확인합니다. 복귀 인증과 카드 재수납 규칙은 연결이 필요합니다.',
    '퇴근': '소지품 반환은 수납·반환 시험에서 확인합니다. 출입증 반환을 포함한 퇴근 전체 실행은 준비 중입니다.',
    '현장 준비': '준비 상태 확인을 먼저 누르고 필요한 드라이버·카메라·자세 수신을 선택합니다.',
    '수납·반환 시험': '준비 검사를 통과하면 준비 → 수납 → 반환 → 종료 순서로 진행합니다.',
    '카드 받기': '실행 항목에서 카메라 미리보기 또는 실기 집기를 고른 뒤 표시된 버튼을 누릅니다.',
    '데이터 수집': '작업과 영상 소스를 선택하고 수집을 시작합니다. 관측 결과를 선택한 뒤 저장합니다.',
    '안전·복구': '실행 로그와 안전·복구 기능의 연결 상태를 확인합니다.',
    '실행 전 확인': '준비 상태 다시 확인을 눌러 누락 파일과 현장에서 확인할 항목을 봅니다.',
}
PREFLIGHT_SCOPES = {'common': '실기 공통', 'trial': '수납·반환', 'card': '카드 V5',
                    'measurements': '실측 대조', 'capture': '데이터 수집'}
PREFLIGHT_STATUS = {
    '차단': ERROR, '누락': ERROR, '현장 확인': WARN, '미확인': WARN,
    '있음': BLUE, '통과': OK, '수집 가능': OK,
}
FEATURES = {
    'setup': (
        ('관측 자세 교시', 'CLI 사용 가능', '펜던트에서 대기·경유·서랍 관측 자세를 기록합니다.', 'sessions.sh teach'),
        ('트레이·서랍 작업 영역', 'CLI 사용 가능', '카메라에서 집고 놓을 영역을 지정합니다.', 'sessions.sh surface-tray / surface-drawer'),
        ('카메라 기준점 검증', 'CLI 사용 가능', '독립 기준점으로 카메라에서 BASE까지의 좌표를 확인합니다.', 'sessions.sh check-camera'),
        ('작업 범위·그리퍼 설정', 'CLI 사용 가능', '실측 작업 범위와 그리퍼 조건을 입력합니다.', 'sessions.sh configure'),
    ),
    'card': (
        ('카드 V5 미리보기', 'UI 연결됨', '카드 라벨과 카메라 기준 집기점을 V5 창에서 표시합니다.', ''),
        ('카드 집기·복귀', 'UI 연결됨', '두산 대기 상태와 RG2 서비스를 확인하고 기존 V5 집기 시퀀스를 시작합니다.', ''),
        ('카드 파지 판정', '백엔드 미구현', '인출 전 RG2 파지 신호와 실제 폭을 확인하는 단계가 필요합니다.', ''),
    ),
    'safety': (
        ('시험 로그·결과 미확정', 'UI 연결됨', '시험 실행 로그와 준비 차단·미확정 상태를 수납·반환 화면에서 확인할 수 있습니다.', ''),
        ('공통 안전 정지 확인', 'UI 미연결', '별도 안전 브랜치에 명령 잠금과 제어기 정지 확인이 있습니다.', 'feat/safety-exception'),
        ('안전 상세 로그', 'UI 미연결', '예외 코드·센서 관측값·정지 결과를 전달하는 콜백이 준비돼 있습니다.', 'SafetyLogCallbacks'),
        ('DB 기록만 재시도', 'UI 미연결', '미저장 업무 결과를 기록만 재시도하는 경로가 있습니다.', 'MainExecutor.retry_records'),
    ),
}
CHIP_COLORS = {'UI 연결됨': ('#dcf3e9', '#14634e'), 'CLI 사용 가능': ('#dcecf8', '#205981'),
               'UI 미연결': ('#fff0d8', '#805305'), '백엔드 미구현': ('#fbe4e8', '#963245')}


def first_record(output, *keys):
    """명령 로그 사이에서 필요한 JSON 객체를 읽는다."""
    decoder = json.JSONDecoder()
    for line in re.finditer(r'(?m)^\{', output):
        try:
            record, _ = decoder.raw_decode(output[line.start():])
        except ValueError:
            continue
        if isinstance(record, dict) and all(key in record for key in keys):
            return record
    return None


def load_record(path):
    try:
        record = json.loads(path.read_text(encoding='utf-8'))
        return record if isinstance(record, dict) else {}
    except (OSError, ValueError):
        return {}


def fresh(stamp, max_age):
    return type(stamp) in (int, float) and 0 <= time.time() - stamp <= max_age


def readiness_message(issue):
    """읽기 어려운 전체 파일 경로는 실행 로그에서 확인한다."""
    def missing_file(match):
        names = {'cv_surfaces.json': '작업 영역 설정', 'camera_checks.json': '카메라 기준점 검증'}
        filename = Path(match.group(1)).name
        return f'{names.get(filename, filename)} 파일이 없습니다.'

    summary = re.sub(r"\[Errno 2\] No such file or directory: '([^']+)'", missing_file, issue)
    return summary if len(summary) <= 110 else summary[:100] + '… 로그 참조'


class SessionProcess:
    """실행기의 터미널 입력과 출력만 전달한다."""

    def __init__(self, command, name, cwd, env, events):
        self.name, self.events, self.output = name, events, ''
        self.pty, slave = pty.openpty()
        try:
            self.process = subprocess.Popen(command, cwd=cwd, env=env, stdin=slave,
                                            stdout=slave, stderr=slave, start_new_session=True)
        except BaseException:
            os.close(self.pty)
            raise
        finally:
            os.close(slave)
        threading.Thread(target=self.read, daemon=True).start()

    def read(self):
        decoder = codecs.getincrementaldecoder('utf-8')(errors='replace')
        tail = ''
        card_line = ''
        try:
            while True:
                chunk = os.read(self.pty, 4096)
                if not chunk:
                    break
                text = decoder.decode(chunk).replace('\r', '')
                if self.name in ('card-preview', 'card-execute'):
                    *lines, card_line = (card_line + text).split('\n')
                    text = ''
                    for line in lines:
                        prefix, _, payload = line.partition(' ')
                        if prefix in ('@CARD_live', '@CARD_capture'):
                            if len(payload) <= 150000:
                                self.events.put(('card_image', self, (prefix[6:], payload)))
                        else:
                            text += line + '\n'
                    if len(card_line) > 150000:
                        card_line = ''
                self.output = (self.output + text)[-65536:]
                self.events.put(('output', self, text))
                if self.name in ('store', 'return') and PROMPT in tail + text:
                    heading = max(PROMPT_LABELS, key=self.output.rfind)
                    index = self.output.rfind(heading)
                    details = self.output[index:] if index >= 0 else PROMPT
                    self.events.put(('prompt', self, details))
                tail = (tail + text)[-(len(PROMPT) - 1):]
        except OSError as exc:
            if exc.errno != errno.EIO:  # 자식이 PTY를 닫으면 Linux에서 EIO가 반환된다.
                self.events.put(('output', self, f'\n출력 읽기 실패: {exc}\n'))
        finally:
            if card_line and not card_line.startswith('@CARD_'):
                self.output = (self.output + card_line)[-65536:]
                self.events.put(('output', self, card_line))
            code = self.process.wait()
            os.close(self.pty)
            self.events.put(('exit', self, code))

    def respond(self, approved):
        os.write(self.pty, ('확인\n' if approved else '아니오\n').encode())

    def interrupt(self):
        if self.process.poll() is None:
            # docker exec -it의 입력으로 Ctrl+C를 전달한다. `watch`는 조회 전용이다.
            if self.name == 'watch':
                os.write(self.pty, b'\x03')
            else:
                os.killpg(self.process.pid, signal.SIGINT)


class FieldTrialUI:
    def __init__(self, root, runtime, run_name):
        import tkinter as tk
        from tkinter import messagebox, ttk
        from PIL import Image, ImageTk

        self.tk, self.ttk, self.messagebox = tk, ttk, messagebox
        self.image, self.image_tk = Image, ImageTk
        self.root, self.runtime, self.run_name = root, runtime, run_name
        self.run_dir = runtime / 'transfer_runs' / run_name
        self.cv_dir = runtime / 'cv_realsense_test/output/window'
        self.events = queue.Queue()
        self.jobs = {}
        self.camera_controls = []
        self.camera_pending = {}
        self.active = self.pending = None
        self.readiness = {}
        self.frame_key = self.photo = None
        self.grip_at = 0.
        self.event_key = None
        self.buttons = {}
        self.capture_root = Path(__file__).resolve().parent / 'capture_sessions'
        self.episode = self.last_episode = None
        self.saving_capture = False
        self.preflight_inventory = {}
        self.preflight_pending = self.preflight_opened = False
        self.card_verified = None
        self.root.title('LockerBot 현장 시험')
        self.root.geometry('1380x790+40+40')
        self.root.minsize(1050, 670)
        self.root.configure(bg=BG)
        self.build()
        self.refresh_controls()
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.root.after(80, self.drain)
        self.root.after(300, self.render)
        if self.run_dir.is_dir():
            self.root.after_idle(self.start, 'check')

    def build(self):
        tk, ttk = self.tk, self.ttk
        style = ttk.Style(self.root)
        if 'clam' in style.theme_names():
            style.theme_use('clam')
        style.configure('TFrame', background=BG)
        style.configure('Panel.TFrame', background=PANEL)
        style.configure('TLabel', background=BG, foreground=INK, font=(FONT, 11))
        style.configure('TButton', padding=(9, 5), background='#edf3f7', foreground=INK,
                        bordercolor='#d8e2eb', relief='flat', font=(FONT, 11))
        style.map('TButton', background=[('active', '#e2edf5')],
                  foreground=[('disabled', '#5b7184')])
        style.configure('Action.TButton', foreground='white', background='#196b62', bordercolor='#196b62')
        style.map('Action.TButton', foreground=[('disabled', '#5b7184')],
                  background=[('disabled', '#e7eef3'), ('active', '#217c72')],
                  bordercolor=[('disabled', '#e7eef3')])
        style.configure('Compact.TButton', padding=(7, 3))
        style.configure('Compact.Action.TButton', padding=(7, 3))
        style.configure('TNotebook', background=PANEL, borderwidth=0)
        style.configure('TNotebook.Tab', padding=(12, 8), font=(FONT, 10),
                        background='#edf3f7', foreground=MUTED, borderwidth=0)
        style.map('TNotebook.Tab', background=[('selected', '#dceeea')],
                  foreground=[('selected', '#145e55')])
        style.configure('TEntry', padding=(8, 6), foreground=INK)
        style.configure('TCombobox', padding=(8, 6), foreground=INK)
        style.configure('Vertical.TScrollbar', gripcount=0, borderwidth=0,
                        background='#cdd9e3', troughcolor='#edf3f7', arrowcolor=MUTED)

        top = tk.Frame(self.root, bg=DARK, padx=22, pady=13)
        top.pack(fill='x')
        logo = tk.Frame(top, bg=DARK)
        logo.pack(side='left')
        tk.Label(logo, text='LockerBot', bg=DARK, fg='#f5fbff', font=(FONT, 19, 'bold'),
                 padx=0).pack(side='left')
        tk.Label(logo, text='현장 시험', bg=DARK, fg='#99c8c4', font=(FONT, 10),
                 padx=13).pack(side='left', anchor='s', pady=(0, 4))
        self.badge = tk.Label(top, text='준비 점검 필요', bg=WARN, fg='white', padx=12, pady=5,
                              font=(FONT, 10, 'bold'))
        self.badge.pack(side='right')
        self.tcp = tk.StringVar(value='TCP —  ·  상태 미확인')
        tk.Label(top, textvariable=self.tcp, bg='#26384a', fg='#dce7f0', padx=12, pady=5,
                 font=(FONT, 10)).pack(side='right', padx=(0, 10))

        nav = tk.Frame(self.root, bg=PANEL, padx=18)
        nav.pack(fill='x')
        self.pages = {}
        self.choices = {flow['title']: ('workflow', index) for index, flow in enumerate(WORKFLOWS.values())}
        self.choices.update({title: (key, None) for key, title in PAGES.items() if key != 'workflow'})
        self.label(nav, '실행할 상황', strong=True).pack(side='left', padx=(0, 10), pady=8)
        self.choice = ttk.Combobox(nav, values=list(self.choices), state='readonly', width=24, font=(FONT, 11))
        self.choice.pack(side='left', pady=8)
        self.choice.bind('<<ComboboxSelected>>', self.choose_situation)
        self.situation_help = self.tk.StringVar()
        help_label = self.label(nav, variable=self.situation_help, size=10, color=MUTED)
        help_label.pack(side='left', fill='x', expand=True, padx=(12, 0))
        help_label.bind('<Configure>', lambda event: help_label.configure(wraplength=event.width))
        tk.Frame(self.root, height=1, bg=BORDER).pack(fill='x')

        view = ttk.Frame(self.root, padding=(16, 12, 16, 16))
        view.pack(fill='both', expand=True)
        view.rowconfigure(0, weight=1)
        view.columnconfigure(0, weight=1)
        for name in PAGES:
            page = ttk.Frame(view)
            page.grid(row=0, column=0, sticky='nsew')
            self.pages[name] = page
        self.trial_hint = tk.StringVar(value='실행 전 확인에서 준비 상태를 볼 수 있습니다.')
        self.stage_text = tk.StringVar(value='준비 점검 필요')
        self.build_trial(self.pages['trial'])
        self.build_setup(self.pages['setup'])
        self.build_capture(self.pages['capture'])
        for name in ('card', 'safety'):
            self.build_feature_page(self.pages[name], name)
        self.build_workflows(self.pages['workflow'])
        self.build_preflight(self.pages['preflight'])
        self.select_page('workflow')

    def choose_situation(self, _event):
        page, index = self.choices[self.choice.get()]
        if index is not None:
            self.workflow_tabs.select(index)
        self.select_page(page)

    def select_page(self, name):
        for key, page in self.pages.items():
            if key == name:
                page.grid()
            else:
                page.grid_remove()
        if name == 'workflow':
            self.choice.set(self.workflow_tabs.tab(self.workflow_tabs.select(), 'text'))
        else:
            self.choice.set(PAGES[name])
        self.situation_help.set(SITUATION_HELP[self.choice.get()])
        if name == 'preflight':
            self.render_preflight()
            if not self.preflight_opened:
                self.preflight_opened = True
                self.check_preflight()

    def label(self, parent, text='', *, variable=None, size=11, strong=False, color=INK, wrap=0):
        return self.tk.Label(parent, text=text, textvariable=variable, bg=parent.cget('bg'),
                             fg=color, font=(FONT, size, 'bold' if strong else 'normal'),
                             anchor='w', justify='left', wraplength=wrap, bd=0)

    def heading(self, parent, title, subtitle):
        header = self.tk.Frame(parent, bg=BG)
        header.pack(fill='x', pady=(0, 11))
        self.label(header, title, size=18, strong=True).pack(anchor='w')
        if subtitle:
            hint = self.label(header, subtitle, size=11, color=MUTED)
            hint.pack(fill='x', pady=(2, 0))
            header.bind('<Configure>', lambda event: hint.configure(wraplength=event.width))

    def panel(self, parent, title=None):
        panel = self.tk.Frame(parent, bg=PANEL, highlightthickness=1,
                              highlightbackground=BORDER, padx=13, pady=10)
        if title:
            self.label(panel, title, size=11, strong=True).pack(fill='x', pady=(0, 8))
        return panel

    def chip(self, parent, status):
        pale, ink = CHIP_COLORS[status]
        return self.tk.Label(parent, text=status, bg=pale, fg=ink,
                             font=(FONT, 9, 'bold'), padx=9, pady=3, bd=0)

    def build_trial(self, page):
        tk, ttk = self.tk, self.ttk
        self.heading(page, '소지품 수납·반환 시험', '실행 단계와 카메라 관측값을 확인합니다. 작업자 확인이 필요하면 검토 화면이 열립니다.')
        body = ttk.Frame(page)
        body.pack(fill='both', expand=True)
        body.columnconfigure(0, minsize=215)
        body.columnconfigure(1, weight=3, minsize=340)
        body.columnconfigure(2, weight=2, minsize=310)
        body.rowconfigure(0, weight=1)

        left = ttk.Frame(body, width=225)
        left.grid(row=0, column=0, sticky='ns', padx=(0, 12))
        controls = self.panel(left, '실행 단계')
        controls.pack(fill='x')
        self.label(controls, self.run_name, size=9, color=MUTED, wrap=187).pack(fill='x')
        self.label(controls, variable=self.stage_text, size=15, strong=True).pack(fill='x', pady=(5, 8))
        note = tk.Frame(controls, bg='#eef4f8', padx=8, pady=6)
        note.pack(fill='x', pady=(0, 8))
        self.label(note, variable=self.trial_hint, size=10, color=MUTED, wrap=174).pack(fill='x')
        for name, (_, label) in STEPS.items():
            self.add_button(controls, name, label, action=name in ('store', 'return'))
        links = ttk.Frame(controls, style='Panel.TFrame')
        links.pack(fill='x', pady=(7, 2))
        ttk.Button(links, text='현장 준비', command=lambda: self.select_page('setup'),
                   style='Compact.TButton').pack(side='left', fill='x', expand=True, padx=(0, 4))
        ttk.Button(links, text='실행 전 확인', command=lambda: self.select_page('preflight'),
                   style='Compact.TButton').pack(side='left', fill='x', expand=True)
        self.label(controls, '실물 수납·반환 미검증', size=10, color=MUTED).pack(fill='x', pady=(6, 0))

        preview = self.panel(body)
        preview.grid(row=0, column=1, sticky='nsew', padx=(0, 12))
        preview.columnconfigure(0, weight=1)
        preview.rowconfigure(1, weight=1)
        preview.grid_propagate(False)
        self.label(preview, '실시간 카메라', size=11, strong=True).grid(row=0, column=0, sticky='w', pady=(0, 8))
        self.screen = tk.Canvas(preview, bg='#142533', highlightthickness=0, borderwidth=0)
        self.screen.grid(row=1, column=0, sticky='nsew')
        self.screen.bind('<Configure>', self.resize_preview)
        self.camera_text = tk.StringVar(value='영상 대기 · RealSense')
        self.label(preview, variable=self.camera_text, size=9, color=MUTED).grid(row=2, column=0, sticky='w', pady=(8, 0))
        camera_actions = self.ttk.Frame(preview, style='Panel.TFrame')
        camera_actions.grid(row=3, column=0, sticky='ew', pady=(4, 0))
        self.add_camera_controls(camera_actions, lambda: 'camera')

        right = ttk.Frame(body)
        right.grid(row=0, column=2, sticky='nsew')
        review = self.panel(right, '동작 검토')
        review.pack(fill='x', pady=(0, 10))
        facts = tk.Frame(review, bg='#eff5f8', padx=10, pady=7)
        facts.pack(fill='x')
        self.target = tk.StringVar(value='확정된 CV 목표 없음')
        self.grip = tk.StringVar(value='RG2 상태 미확인')
        self.label(facts, variable=self.target, strong=True).pack(fill='x')
        self.label(facts, variable=self.grip, size=10, color=MUTED).pack(fill='x', pady=(3, 0))
        self.review_text = tk.StringVar(value='경로 또는 서랍 확인을 요청하면 여기에 표시됩니다.')
        self.label(review, variable=self.review_text, size=10, color=MUTED, wrap=273).pack(fill='x', pady=8)
        row = ttk.Frame(review, style='Panel.TFrame')
        row.pack(fill='x')
        self.approve = ttk.Button(row, text='확인', style='Action.TButton', command=lambda: self.respond(True))
        self.approve.pack(side='left', fill='x', expand=True)
        self.reject = ttk.Button(row, text='아니오', command=lambda: self.respond(False))
        self.reject.pack(side='left', fill='x', expand=True, padx=(6, 0))

        logs = self.panel(right)
        logs.pack(fill='both', expand=True)
        self.tabs = ttk.Notebook(logs)
        self.tabs.pack(fill='both', expand=True)
        self.log_frame = ttk.Frame(self.tabs, padding=(0, 7, 0, 0), style='Panel.TFrame')
        self.detail_frame = ttk.Frame(self.tabs, padding=(0, 7, 0, 0), style='Panel.TFrame')
        self.tabs.add(self.log_frame, text='실행 로그')
        self.tabs.add(self.detail_frame, text='검토 상세')
        self.log = self.text_panel(self.log_frame)
        self.details = self.text_panel(self.detail_frame)

    def build_setup(self, page):
        self.heading(page, '현장 준비', '수납·반환 전에 장비와 작업 공간의 준비 상태를 확인합니다.')
        columns = self.ttk.Frame(page)
        columns.pack(fill='both', expand=True)
        controls = self.panel(columns, '시험 및 장비 연결')
        controls.pack(side='left', fill='y', padx=(0, 12))
        self.label(controls, self.run_name, strong=True, wrap=220).pack(fill='x')
        self.label(controls, variable=self.trial_hint, size=10, color=MUTED, wrap=220).pack(fill='x', pady=(5, 7))
        self.label(controls, variable=self.grip, size=10, color=MUTED, wrap=220).pack(fill='x', pady=(0, 7))
        for name, title in (('init', '새 시험 만들기'), ('check', '준비 상태 확인'),
                            ('driver', '실기 드라이버 시작'), ('stop-driver', '드라이버 종료'),
                            ('watch', '자세 수신 시작 / 중지'), ('camera', '카메라 창 열기 / 닫기'),
                            ('inspect', '로봇·RG2 상태 조회')):
            self.add_button(controls, name, title, action=name == 'check', compact=True)
        items = self.panel(columns, '현장 설정 기능')
        items.pack(side='left', fill='both', expand=True)
        self.feature_rows(items, 'setup', wrap=520)

    def build_feature_page(self, page, name):
        descriptions = {
            'card': '카드를 인식해 받는 과정과 집기 확인 상태를 봅니다.',
            'safety': '실행 중단, 미확정 결과, 기록 복구의 연결 상태를 봅니다.',
        }
        self.heading(page, PAGES[name], descriptions[name])
        area = self.ttk.Frame(page)
        area.pack(fill='both', expand=True)
        items = self.panel(area, '카메라' if name == 'card' else '기능과 연결 상태')
        items.pack(side='left', fill='both', expand=True, padx=(0, 12))
        if name == 'card':
            self.build_card_controls(area, items)
            return
        self.feature_rows(items, name, wrap=580)
        legend = self.panel(area, '표시 기준')
        legend.pack(side='left', fill='y')
        meanings = {'UI 연결됨': '이 앱에서 사용할 수 있습니다.', 'CLI 사용 가능': '기존 터미널 명령을 사용합니다.',
                    'UI 미연결': '백엔드 기능은 있으며 화면 연결이 필요합니다.',
                    '백엔드 미구현': '실행 로직 구현이 필요합니다.'}
        for status, meaning in meanings.items():
            self.chip(legend, status).pack(anchor='w', pady=(4, 2))
            self.label(legend, meaning, size=9, color=MUTED, wrap=210).pack(fill='x', pady=(0, 9))
        if name == 'safety':
            self.ttk.Button(legend, text='시험 로그 열기', command=self.open_logs).pack(fill='x', pady=(6, 0))

    def build_card_controls(self, area, items):
        controls = self.panel(area, '카드 V5 실행')
        controls.pack(side='right', fill='y')
        self.card_status = self.tk.StringVar(value='실행 대기')
        self.label(controls, variable=self.card_status, size=12, strong=True, wrap=215).pack(fill='x', pady=(0, 8))
        self.label(controls, '실행 항목', strong=True).pack(anchor='w', pady=(0, 3))
        self.card_action = self.ttk.Combobox(controls, state='readonly', values=list(CARD_ACTIONS.values()),
                                            font=(FONT, 11), width=21)
        self.card_action.set(CARD_ACTIONS['card-preview'])
        self.card_action.pack(fill='x')
        action_frame = self.ttk.Frame(controls, style='Panel.TFrame')
        action_frame.pack(fill='x', pady=(5, 0))
        for name, title in CARD_ACTIONS.items():
            self.add_button(action_frame, name, title, action=name in ('card-preview', 'card-execute'))
        self.card_action.bind('<<ComboboxSelected>>', self.show_card_action)
        self.show_card_action()
        self.ttk.Button(controls, text='데이터 수집 화면', command=lambda: self.select_page('capture')).pack(
            fill='x', pady=(8, 0))
        self.label(controls, '종료하려면 V5 영상 창에서 Q 또는 Esc를 누르세요.',
                   size=9, color=MUTED, wrap=205).pack(fill='x', pady=(12, 0))
        camera_actions = self.ttk.Frame(items, style='Panel.TFrame')
        camera_actions.pack(fill='x', pady=(0, 6))
        self.add_camera_controls(camera_actions, lambda: 'card-preview')
        self.card_images = {}
        image_row = self.ttk.Frame(items, style='Panel.TFrame')
        image_row.pack(fill='x', pady=(0, 8))
        self.card_live_caption = self.tk.StringVar(value='실시간 영상')
        for key, title in (('live', '실시간 영상'), ('capture', '집기점 확정 이미지')):
            panel = self.panel(image_row)
            panel.pack(side='left', anchor='n', fill='x', expand=True, padx=4)
            self.label(panel, title, variable=self.card_live_caption if key == 'live' else None,
                       strong=True).pack(fill='x', pady=(0, 4))
            viewport = self.tk.Frame(panel, width=262, height=160, bg='#142533')
            viewport.pack(fill='x')
            viewport.pack_propagate(False)
            label = self.tk.Label(viewport, text='카메라 수신 대기' if key == 'live' else '집기점 확정 대기',
                                  bg='#142533', fg='white')
            label.pack(fill='both', expand=True)
            self.card_images[key] = label
        logs = self.ttk.Notebook(items)
        logs.pack(fill='both', expand=True, pady=(8, 0))
        output = self.ttk.Frame(logs, style='Panel.TFrame')
        logs.add(output, text='실행 로그')
        self.card_log = self.text_panel(output)

    def show_card_action(self, _event=None):
        for name, title in CARD_ACTIONS.items():
            button = self.buttons[name]
            if title == self.card_action.get():
                button.pack(fill='x', pady=2)
            else:
                button.pack_forget()

    def show_card_image(self, kind, payload):
        try:
            with self.image.open(io.BytesIO(base64.b64decode(payload, validate=True))) as frame:
                frame.thumbnail((260, 160))
                photo = self.image_tk.PhotoImage(frame)
        except (OSError, ValueError):
            return
        label = self.card_images[kind]
        label.configure(image=photo, text='')
        label.photo = photo
        if kind == 'capture':
            self.card_status.set('집기점 확정 · 캡처 표시')
        elif self.card_status.get().endswith(' 중') and not getattr(self.card_images['capture'], 'photo', None):
            self.card_status.set('실행 중 · 카메라 수신')

    def notes_panel(self, parent):
        text = self.text_panel(parent, font=(FONT, 11))
        text.tag_configure('heading', font=(FONT, 12, 'bold'), spacing1=5, spacing3=2)
        text.tag_configure('body', foreground=INK, spacing2=2, spacing3=7)
        for status, color in PREFLIGHT_STATUS.items():
            text.tag_configure(status, foreground=color, font=(FONT, 10, 'bold'))
        for status, (_, color) in CHIP_COLORS.items():
            text.tag_configure(status, foreground=color, font=(FONT, 10, 'bold'))
        return text

    @staticmethod
    def show_notes(text, items):
        top, _ = text.yview()
        text.configure(state='normal')
        text.delete('1.0', 'end')
        for status, title, detail in items:
            if status:
                text.insert('end', status + '  ', (status, 'heading'))
            text.insert('end', title + '\n', ('heading',))
            text.insert('end', detail + '\n', ('body',))
        text.configure(state='disabled')
        text.yview_moveto(top)

    def build_workflows(self, page):
        self.heading(page, PAGES['workflow'], '업무별 처리 순서와 현장에서 열 수 있는 시험 화면을 확인합니다.')
        self.ttk.Style(self.root).layout('Workflow.TNotebook.Tab', [])
        tabs = self.ttk.Notebook(page, style='Workflow.TNotebook')
        tabs.pack(fill='both', expand=True)
        self.workflow_tabs = tabs
        for code, flow in WORKFLOWS.items():
            frame = self.ttk.Frame(tabs, padding=12)
            tabs.add(frame, text=flow['title'])
            self.heading(frame, flow['title'], flow['summary'])
            panels = self.ttk.Frame(frame)
            panels.pack(fill='both', expand=True)
            panels.columnconfigure(0, weight=1, uniform='workflow')
            panels.columnconfigure(1, weight=1, uniform='workflow')
            panels.rowconfigure(0, weight=1)
            steps = self.panel(panels, '업무 순서')
            steps.grid(row=0, column=0, sticky='nsew', padx=(0, 10))
            self.show_notes(self.notes_panel(steps),
                            [('', f'{index}. {title}', detail)
                             for index, (title, detail) in enumerate(flow['steps'], 1)])
            capabilities = self.panel(panels, '현재 연결 상태')
            capabilities.grid(row=0, column=1, sticky='nsew')
            actions = self.ttk.Frame(capabilities, style='Panel.TFrame')
            actions.pack(side='bottom', fill='x', pady=(8, 0))
            for title, target in flow['links']:
                self.ttk.Button(actions, text=title, command=lambda name=target: self.select_page(name)).pack(
                    side='left', padx=(0, 6))
            self.show_notes(self.notes_panel(capabilities), flow['connections'])

    def build_preflight(self, page):
        self.heading(page, PAGES['preflight'], '실기 구동 전에 필요한 파일, 교시값과 현장에서 확인할 정보를 봅니다.')
        header = self.panel(page)
        header.pack(fill='x', pady=(0, 9))
        self.preflight_update_text = self.tk.StringVar(value='파일 확인 대기')
        self.preflight_button = self.ttk.Button(header, text='준비 상태 다시 확인',
                                               command=self.check_preflight, style='Action.TButton')
        self.preflight_button.pack(side='right')
        self.label(header, variable=self.preflight_update_text, size=10, color=MUTED).pack(side='left', fill='x')
        tabs = self.ttk.Notebook(page)
        tabs.pack(fill='both', expand=True)
        tabs.enable_traversal()
        self.preflight_tabs = tabs
        self.preflight_notes = {}
        for scope, title in PREFLIGHT_SCOPES.items():
            pane = self.ttk.Frame(tabs, padding=10, style='Panel.TFrame')
            tabs.add(pane, text=title)
            self.preflight_notes[scope] = self.notes_panel(pane)

    def check_preflight(self):
        if self.preflight_pending:
            return
        self.preflight_pending = True
        self.preflight_button.configure(state='disabled')
        self.preflight_update_text.set('로컬 파일·Docker 정보 확인 중')
        self.render_preflight()
        if self.run_dir.is_dir():
            self.start('check')

        def inspect():
            self.events.put(('preflight', None, docker_inventory()))

        threading.Thread(target=inspect, daemon=True).start()

    def render_preflight(self):
        config = load_record(self.run_dir / 'session_config.json')
        for scope, text in self.preflight_notes.items():
            items = preflight_items(scope, config, self.cv_dir, self.readiness,
                                    self.preflight_inventory, self.card_verified)
            self.show_notes(text, items)

    def build_capture(self, page):
        self.heading(page, '작업 데이터 수집', '카메라 영상과 장비 상태를 저장할 시도를 설정하세요.')
        columns = self.ttk.Frame(page)
        columns.pack(fill='both', expand=True)
        form = self.panel(columns, '새 시도')
        form.pack(side='left', fill='both', expand=True, padx=(0, 12))
        result = self.panel(columns, '기록 상태')
        result.pack(side='left', fill='both', expand=True)

        self.capture_task = self.tk.StringVar(value=TASKS['card_pick'])
        self.capture_camera = self.tk.StringVar(value=CAMERAS['card_v5'])
        self.capture_model = self.tk.StringVar(value=MODELS['object_best']['title'])
        self.capture_object = self.tk.StringVar()
        self.capture_context = self.tk.StringVar()
        self.capture_outcome = self.tk.StringVar(value=OUTCOMES['unknown'])
        self.capture_note = self.tk.StringVar()
        self.capture_status = self.tk.StringVar(value='수집 대기')
        self.capture_location = self.tk.StringVar()

        def field(parent, title, variable, choices=None):
            self.label(parent, title, strong=True).pack(anchor='w', pady=(4, 3))
            widget = (self.ttk.Combobox(parent, textvariable=variable, values=list(choices.values()),
                                        state='readonly', font=(FONT, 11)) if choices else
                      self.ttk.Entry(parent, textvariable=variable, font=(FONT, 11)))
            widget.pack(fill='x', pady=(0, 8))
            return widget

        task = field(form, '작업', self.capture_task, TASKS)
        def update_capture_defaults(_event=None):
            is_card = self.capture_task.get() == TASKS['card_pick']
            self.capture_camera.set(CAMERAS['card_v5'] if is_card else CAMERAS['staged'])
            self.capture_model.set(MODELS['card_best']['title'] if is_card else MODELS['object_best']['title'])
            self.refresh_model_hint()
        task.bind('<<ComboboxSelected>>', update_capture_defaults)
        camera = field(form, '영상 소스', self.capture_camera, CAMERAS)
        camera_actions = self.ttk.Frame(form, style='Panel.TFrame')
        camera_actions.pack(fill='x', pady=(0, 6))
        self.add_camera_controls(camera_actions, lambda: (
            'card-preview' if self.capture_camera.get() == CAMERAS['card_v5'] else 'camera'))
        self.capture_camera.trace_add('write', lambda *_args: self.refresh_camera_controls())
        model = field(form, '시험 모델', self.capture_model,
                      {key: value['title'] for key, value in MODELS.items()})
        self.capture_model_hint = self.tk.StringVar()
        self.label(form, variable=self.capture_model_hint, size=9, color=MUTED, wrap=380).pack(
            anchor='w', pady=(0, 5))
        model.bind('<<ComboboxSelected>>', lambda _event: self.refresh_model_hint())
        obj = field(form, '대상 물품 라벨', self.capture_object)
        context = field(form, '시험 조건 · 슬롯 · 초기 상태', self.capture_context)
        self.capture_settings = ((task, 'readonly'), (camera, 'readonly'), (model, 'readonly'),
                                 (obj, 'normal'), (context, 'normal'))
        self.capture_start = self.ttk.Button(form, text='수집 시작', command=self.start_capture, style='Action.TButton')
        self.capture_start.pack(fill='x', pady=(5, 7))
        self.label(form, '현장 CV 창 또는 카드 V5를 별도로 실행하면 영상이 저장됩니다.',
                   color=MUTED, wrap=380).pack(anchor='w')

        self.label(result, variable=self.capture_status, size=12, strong=True, wrap=415).pack(fill='x', pady=(0, 9))
        self.label(result, variable=self.capture_location, size=10, color=MUTED, wrap=415).pack(fill='x', pady=(0, 10))
        self.capture_result_field = field(result, '직접 확인한 결과', self.capture_outcome, OUTCOMES)
        self.capture_note_field = field(result, '결과 메모 · 실패 원인', self.capture_note)
        self.capture_save = self.ttk.Button(result, text='종료 및 저장', command=self.save_capture)
        self.capture_save.pack(fill='x', pady=(5, 6))
        self.capture_open = self.ttk.Button(result, text='저장 폴더 열기', command=self.open_capture)
        self.capture_open.pack(fill='x')
        self.refresh_model_hint()

    def selected_model_key(self):
        title = self.capture_model.get()
        return next(key for key, value in MODELS.items() if value['title'] == title)

    def refresh_model_hint(self):
        try:
            info = model_info(self.selected_model_key())
            self.capture_model_hint.set(f"{info['family']} · {info['bytes'] / 1024 / 1024:.1f} MiB · SHA {info['sha256'][:12]}…")
        except (OSError, ValueError) as exc:
            self.capture_model_hint.set(f'모델 확인 실패 · {exc}')

    def start_capture(self):
        task = next(key for key, name in TASKS.items() if name == self.capture_task.get())
        camera = next(key for key, name in CAMERAS.items() if name == self.capture_camera.get())
        model_key = self.selected_model_key()
        try:
            self.episode = Episode(self.capture_root, self.runtime, self.run_dir, task, camera,
                                   self.capture_object.get(), self.capture_context.get(),
                                   model_key=model_key)
        except (OSError, ValueError) as exc:
            self.capture_status.set(f'수집 시작 실패 · {exc}')
            return
        self.capture_outcome.set(OUTCOMES['unknown'])
        self.capture_note.set('')
        self.capture_location.set(str(self.episode.path))
        self.refresh_capture()

    def save_capture(self):
        episode = self.episode
        if episode is None or self.saving_capture or episode.path in self.active_card_capture_dirs():
            return
        outcome = next(key for key, name in OUTCOMES.items() if name == self.capture_outcome.get())
        note = self.capture_note.get()
        self.saving_capture = True

        def finish():
            try:
                data = episode.finish(outcome, note)
            except (OSError, ValueError, KeyError) as exc:
                self.events.put(('capture_done', episode, exc))
            else:
                self.events.put(('capture_done', episode, data))

        threading.Thread(target=finish, daemon=True).start()
        self.refresh_capture()

    def active_card_capture_dirs(self):
        return {getattr(job, 'episode_path', None) for job in self.jobs.values()
                if job.name in ('card-preview', 'card-execute')}

    def open_capture(self):
        path = self.episode.path if self.episode else self.last_episode
        if path is not None:
            try:
                subprocess.Popen(['xdg-open', str(path)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except OSError as exc:
                self.capture_status.set(f'폴더 열기 실패 · {exc}')

    def refresh_capture(self):
        episode = self.episode
        active_card = any(name in self.jobs for name in ('card-preview', 'card-execute'))
        for widget, state in self.capture_settings:
            widget.configure(state='disabled' if episode else state)
        self.capture_start.configure(state='disabled' if episode or active_card else 'normal')
        self.capture_open.configure(state='normal' if episode or self.last_episode else 'disabled')
        can_label = episode is not None and not self.saving_capture
        self.capture_result_field.configure(state='readonly' if can_label else 'disabled')
        self.capture_note_field.configure(state='normal' if can_label else 'disabled')
        if episode is None:
            self.capture_save.configure(state='disabled')
            return
        pending_card = episode.path in self.active_card_capture_dirs()
        self.capture_save.configure(state='normal' if can_label and not pending_card else 'disabled')
        if self.saving_capture:
            status = '수집 종료 및 저장 중'
        elif episode.fault:
            status = f'수집 오류 · {episode.fault}'
        elif pending_card:
            status = '카드 V5 수집 중 · 영상 창 종료 후 저장 가능'
        elif episode.manifest['camera'] == 'card_v5':
            status = '카드 V5 대기 · 카드 받기 화면에서 실행하세요.'
        elif episode.frame_count:
            status = f'수집 중 · RGB-D {episode.frame_count}프레임 · 수신 자세 {episode.pose_count}건'
        else:
            status = '현장 CV 영상 대기 · 카메라 창을 확인하세요.'
        self.capture_status.set(status)

    def capture_event(self, event, **fields):
        if self.episode is not None and not self.saving_capture:
            try:
                self.episode.mark(event, **fields)
            except OSError as exc:
                self.episode.fault = str(exc)

    def feature_rows(self, panel, name, wrap):
        for title, status, description, entry in FEATURES[name]:
            row = self.tk.Frame(panel, bg='#f6f9fb', padx=13, pady=8)
            row.pack(fill='x', pady=(0, 8))
            top = self.tk.Frame(row, bg=row.cget('bg'))
            top.pack(fill='x')
            self.label(top, title, strong=True).pack(side='left', fill='x', expand=True)
            self.chip(top, status).pack(side='right', padx=(8, 0))
            self.label(row, description, size=10, color=MUTED, wrap=wrap).pack(fill='x', pady=(4, 0))
            if entry:
                self.label(row, entry, size=9, color='#225e84', wrap=wrap).pack(fill='x', pady=(3, 0))

    def open_logs(self):
        self.select_page('trial')
        self.tabs.select(self.log_frame)

    def resize_preview(self, _event):
        if self.photo is None:
            self.draw_placeholder()

    def draw_placeholder(self):
        canvas = self.screen
        width, height = canvas.winfo_width(), canvas.winfo_height()
        canvas.delete('all')
        if min(width, height) < 40:
            return
        for x in range(0, width, 32):
            canvas.create_line(x, 0, x, height, fill='#1f3343')
        for y in range(0, height, 32):
            canvas.create_line(0, y, width, y, fill='#1f3343')
        x, y = width / 2, height / 2
        for dx in (-1, 1):
            for dy in (-1, 1):
                xx, yy = x + dx * 97, y + dy * 55
                canvas.create_line(xx - dx * 16, yy, xx, yy, xx, yy - dy * 16,
                                   fill='#699696', width=2)
        canvas.create_text(x, y - 7, text='최신 영상 없음', fill='#e2eef4', font=(FONT, 12, 'bold'))
        canvas.create_text(x, y + 19, text='현장 준비에서 카메라 창을 열 수 있습니다.',
                           fill='#b0c6d1', font=(FONT, 9))

    def text_panel(self, parent, *, font=('Noto Sans Mono CJK KR', 10)):
        bar = self.ttk.Scrollbar(parent)
        bar.pack(side='right', fill='y')
        panel = self.tk.Text(parent, width=31, height=10, wrap='word', bg='#f5f8fa', fg=INK,
                             font=font, state='disabled', relief='flat', spacing2=2,
                             padx=9, pady=7, yscrollcommand=bar.set)
        panel.pack(side='left', fill='both', expand=True)
        bar.configure(command=panel.yview)
        return panel

    def add_button(self, parent, name, label, action=False, inline=False, compact=False):
        style = 'Action.TButton' if action else 'TButton'
        button = self.ttk.Button(parent, text=label, command=lambda: self.start(name),
                                 style=f'Compact.{style}' if compact else style)
        if inline:
            button.pack(side='left', fill='x', expand=True, padx=2, pady=2)
        else:
            button.pack(fill='x', pady=2)
        self.buttons[name] = button

    def add_camera_controls(self, parent, target):
        buttons = {}
        for action, title in (('start', '연결'), ('restart', '재연결'), ('stop', '연결 종료')):
            button = self.ttk.Button(parent, text=title, style='Compact.TButton',
                                     command=lambda op=action: self.camera_action(target(), op))
            button.pack(side='left', padx=(0, 4))
            buttons[action] = button
        state = self.tk.StringVar()
        self.tk.Label(parent, textvariable=state, font=(FONT, 9), fg=MUTED,
                      bg=PANEL, bd=0).pack(side='left', padx=(3, 0))
        self.camera_controls.append((target, buttons, state))

    def refresh_camera_controls(self):
        for target, buttons, state in self.camera_controls:
            name = target()
            running = name in self.jobs
            pending = name in self.camera_pending
            other_camera = any(other in self.jobs for other in ('camera', 'card-preview', 'card-execute') if other != name)
            can_start = name in self.buttons and not self.buttons[name].instate(('disabled',)) and not other_camera
            can_stop = running and not pending and (self.active is None or self.active is self.jobs[name])
            for action, enabled in (('start', can_start and not running),
                                    ('restart', can_stop or can_start and not running), ('stop', can_stop)):
                buttons[action].configure(state='normal' if enabled and not pending else 'disabled')
            state.set('종료 중' if pending else '카메라 작업 실행 중' if running else
                      '다른 카메라 사용 중' if other_camera else '연결 대기')

    def camera_action(self, name, action):
        if name in self.camera_pending:
            return
        job = self.jobs.get(name)
        if job is None:
            if action != 'stop' and not any(other in self.jobs for other in ('camera', 'card-preview', 'card-execute')):
                self.start(name)
            return
        if action == 'start' or (self.active is not None and self.active is not job):
            return
        self.camera_pending[name] = action
        try:
            job.interrupt()
        except OSError as exc:
            self.camera_pending.pop(name, None)
            self.append(f'\n카메라 종료 요청 실패: {exc}\n', name)
        self.refresh_controls()

    def refresh_controls(self):
        allowed = {name: self.active is None for name in self.buttons}
        allowed['init'] &= not self.run_dir.exists()
        allowed['check'] &= self.run_dir.is_dir()
        allowed['inspect'] &= self.run_dir.is_dir()
        allowed['watch'] &= self.run_dir.is_dir()
        allowed['driver'] &= 'driver' not in self.jobs
        trial_connected = any(name in self.jobs for name in ('driver', 'watch', 'camera'))
        card_connected = 'card-driver' in self.jobs
        for name in ('card-preview', 'card-execute'):
            allowed[name] &= not trial_connected
        allowed['card-driver'] &= not trial_connected and not card_connected
        allowed['card-stop'] &= card_connected
        for name in ('driver', 'stop-driver', 'watch', 'camera', 'inspect', *STEPS):
            allowed[name] &= not card_connected
        for name, (stage, _) in STEPS.items():
            allowed[name] &= self.readiness.get('ready') is True and self.readiness.get('stage') == stage
        for name, button in self.buttons.items():
            button.configure(state='normal' if allowed[name] else 'disabled')
        for button in (self.approve, self.reject):
            button.configure(state='normal' if self.pending is not None else 'disabled')
        self.refresh_capture()
        self.refresh_camera_controls()

    def display_status(self, label, color):
        self.badge.configure(text=label, bg=color)

    def append(self, text, job_name=''):
        panel = self.card_log if job_name in CARD_ACTIONS else self.log
        panel.configure(state='normal')
        panel.insert('end', text)
        if int(panel.index('end-1c').split('.')[0]) > 1800:
            panel.delete('1.0', '301.0')
        panel.see('end')
        panel.configure(state='disabled')

    def show_details(self, text):
        self.details.configure(state='normal')
        self.details.delete('1.0', 'end')
        self.details.insert('1.0', text)
        self.details.configure(state='disabled')

    def command(self, name):
        if name in ('init', 'check'):
            return [sys.executable, '-B', 'session_robot_test.py', name, '--run-dir', str(self.run_dir)]
        if name in CARD_ACTIONS:
            script = Path(__file__).resolve().with_name('card_v5_run.sh')
            return ['bash', str(script), name.removeprefix('card-')]
        return ['bash', 'sessions.sh', name]

    def start(self, name):
        if self.buttons[name].instate(('disabled',)):
            return
        if name in ('camera', 'watch') and name in self.jobs:
            try:
                self.jobs[name].interrupt()
            except OSError as exc:
                self.append(f'\n중단 요청 실패: {exc}\n')
            return
        if name == 'card-stop':
            try:
                self.jobs['card-driver'].interrupt()
                self.card_status.set('카드용 드라이버 종료 중')
            except OSError as exc:
                self.append(f'\n카드용 드라이버 종료 요청 실패: {exc}\n', name)
            return
        # A 게이트 제거: 사람이 장비와 주변을 직접 보므로 시작/실행 팝업을 띄우지 않는다.
        # if name in ('driver', 'card-driver') and not self.messagebox.askyesno(
        #         '실기 드라이버 시작', '드라이버 시작 시 로봇 제어권과 서보가 활성화될 수 있습니다.\n'
        #         '장비와 주변을 확인했고 시작하시겠습니까?', parent=self.root):
        #     return
        # if name == 'card-execute' and not self.messagebox.askyesno(
        #         '카드 실기 집기', '로봇이 저장된 자세로 이동하고 RG2가 개폐합니다.\n'
        #         '장비와 주변을 확인했고 실행하시겠습니까?', parent=self.root):
        #     return
        env = dict(os.environ, LOCKERBOT_TRIAL_NAME=self.run_name)
        if name == 'camera' and self.episode is not None:
            env['LOCKERBOT_CV_MODEL'] = self.episode.manifest['model']['path']
            env['LOCKERBOT_CV_MODEL_KEY'] = self.episode.manifest['model']['key']
        if name == 'camera':
            env['LOCKERBOT_CV_DETACH'] = '0'
        episode_path = None
        if name in ('card-preview', 'card-execute'):
            env['LOCKERBOT_CARD_UI_VIDEO'] = '1'
            self.card_live_caption.set('실시간 영상')
            for key, label in self.card_images.items():
                label.configure(image='', text='카메라 수신 대기' if key == 'live' else '집기점 확정 대기')
                label.photo = None
        if self.episode is not None and not self.saving_capture:
            if name in ('card-preview', 'card-execute') and self.episode.manifest['camera'] == 'card_v5':
                episode_path = self.episode.path
                env['LOCKERBOT_CARD_EPISODE_DIR'] = str(episode_path)
        try:
            job = SessionProcess(self.command(name), name, self.runtime, env, self.events)
        except OSError as exc:
            self.append(f'\n실행 실패: {exc}\n', name)
            self.display_status('실행 실패', ERROR)
            return
        job.episode_path = episode_path
        self.jobs[name] = job
        self.capture_event('RUN_STARTED', name=name)
        if name in CARD_ACTIONS:
            self.card_status.set(CARD_ACTIONS[name] + ' 중')
        if name not in HELPERS:
            self.active = job
            self.display_status('처리 중', BLUE)
            if name in STEPS:
                self.stage_text.set(f'{STEPS[name][1]} 진행 중')
        self.append(f'\n[{CARD_ACTIONS.get(name, HELPERS.get(name, STEPS.get(name, (None, name))[1]))}] 시작\n', name)
        self.refresh_controls()

    def respond(self, approved):
        job = self.pending
        if job is None or job is not self.active or job.process.poll() is not None:
            return
        self.pending = None
        try:
            job.respond(approved)
            self.capture_event('TRIAL_CONFIRMATION', name=job.name, approved=approved)
        except OSError as exc:
            self.append(f'\n현장 확인 전달 실패: {exc}\n')
        self.review_text.set('작업자 응답 전달 · 다음 단계 대기')
        self.tabs.select(self.log_frame)
        self.refresh_controls()

    def drain(self):
        for _ in range(100):
            try:
                event, job, value = self.events.get_nowait()
            except queue.Empty:
                break
            if event == 'output':
                if job.name not in ('watch', 'check'):
                    self.append(value, job.name)
                    if job.name in ('card-preview', 'card-execute'):
                        if '[미리보기]' in value:
                            self.card_status.set('카드 인식·집기점 표시 중')
                        elif '[카드 인식]' in value:
                            self.card_status.set('카드 인식 완료')
            elif event == 'prompt' and job is self.active:
                self.pending = job
                self.select_page('trial')
                self.review_text.set(value.splitlines()[0])
                self.show_details(value)
                self.tabs.select(self.detail_frame)
                self.display_status('작업자 확인 필요', WARN)
                self.refresh_controls()
            elif event == 'card_image':
                if self.jobs.get(job.name) is job:
                    self.show_card_image(*value)
            elif event == 'exit':
                self.completed(job, value)
            elif event == 'preflight':
                self.preflight_inventory = value
                self.preflight_pending = False
                checked = datetime.now().strftime('%H:%M:%S')
                docker_status = ' · Docker 조회 미확인' if None in value.values() else ''
                self.preflight_update_text.set(f'최근 확인 {checked}{docker_status} · 장비 상태는 현장에서 확인')
                self.preflight_button.configure(state='normal')
                self.render_preflight()
            elif event == 'capture_done':
                self.saving_capture = False
                if isinstance(value, Exception):
                    job.fault = f'저장 완료 상태 기록 실패 · {value}'
                else:
                    self.last_episode, self.episode = job.path, None
                    detail = ' · 수집 오류 있음' if value['capture_error'] else ''
                    if value['missing_sources']:
                        detail += ' · 센서 일부 미수신'
                    self.capture_status.set(f"저장됨 · RGB-D {value['rgbd_frames']}프레임"
                                            f" · ROS {sum(value['ros_samples'].values())}건"
                                            f" · 결과 {OUTCOMES[value['outcome']]}{detail}")
                self.refresh_capture()
        self.root.after(80, self.drain)

    def completed(self, job, code):
        self.jobs.pop(job.name, None)
        camera_action = self.camera_pending.pop(job.name, None)
        if camera_action == 'restart':
            self.root.after_idle(self.start, job.name)
        self.capture_event('RUN_ENDED', name=job.name, exit_code=code)
        if job.name != 'check':
            self.append(f'\n[{job.name}] 종료 코드 {code}\n', job.name)
        if job.name in CARD_ACTIONS:
            if job.name in ('card-preview', 'card-execute') and getattr(self.card_images['live'], 'photo', None):
                self.card_live_caption.set('마지막 수신 영상')
            if job is self.active:
                self.active = None
            if job.name == 'card-verify':
                self.card_verified = code == 0
                if self.preflight_opened:
                    self.render_preflight()
            if job.name == 'card-execute':
                complete = code == 0 and CARD_DONE in job.output
                if complete:
                    status = '집기 명령·복귀 완료 · 실제 파지 미검증'
                elif code == 2:
                    status = '실기 준비 차단 · 로그 확인'
                else:
                    status = '집기 결과 미확정 · 로그 확인'
                color = OK if complete else WARN
            elif job.name == 'card-driver':
                status, color = (('카드용 드라이버 종료', WARN) if code in (0, 130, -signal.SIGINT)
                                 else ('카드용 드라이버 실패 · 로그 확인', ERROR))
            else:
                status = ('실행 환경 확인 완료' if job.name == 'card-verify' else '미리보기 종료') if code == 0 or camera_action else '카드 V5 실행 실패'
                color = OK if code == 0 or camera_action else ERROR
            self.card_status.set(status)
            self.display_status(status, color)
            self.refresh_controls()
            return
        if job is self.active:
            self.active = self.pending = None
            self.review_text.set('작업자 확인을 요청하면 이곳에 표시됩니다.')
            if job.name == 'check':
                self.readiness = first_record(job.output, 'ready', 'stage') or {}
                stage = self.readiness.get('stage')
                issue = self.readiness.get('issue')
                summary = readiness_message(issue) if isinstance(issue, str) and issue else STAGES.get(
                    stage, '준비 상태를 읽지 못했습니다.')
                unknown = stage == 'unknown' or str(stage).startswith('in_progress_')
                self.stage_text.set('결과 미확정' if unknown else STAGES.get(stage, '준비 점검 필요'))
                if self.readiness.get('ready') is True and code == 0:
                    label, color = STAGES.get(stage, '준비 완료'), OK
                    self.trial_hint.set('준비 검사 통과 · 현재 단계의 동작을 선택하세요.')
                else:
                    self.readiness['ready'] = False
                    label, color = ('결과 미확정', ERROR) if unknown else ('준비 차단', WARN)
                    self.trial_hint.set('실행 전 확인에서 원인을 확인하세요.')
                self.display_status(label, color)
                self.append(f'[{label}] {summary}\n')
                self.show_details(job.output)
                if self.preflight_opened:
                    self.render_preflight()
            elif job.name == 'inspect':
                status = first_record(job.output, 'tcp', 'gripper') if code == 0 else None
                if status is not None:
                    self.show_tcp(status.get('tcp'), status.get('robot_state'), status.get('motion'))
                    self.show_grip(status['gripper'])
                else:
                    self.grip_at = 0
                    self.grip.set('RG2 조회 실패')
                self.display_status('장비 상태 확인' if code == 0 else '장비 조회 실패', OK if code == 0 else ERROR)
            elif job.name == 'init' or job.name in STEPS:
                if self.run_dir.is_dir():
                    self.readiness = {}
                    self.root.after_idle(self.start, 'check')
                else:
                    self.display_status('시험 생성 실패', ERROR)
            else:
                self.display_status('드라이버 종료' if code == 0 else '종료 실패', WARN if code == 0 else ERROR)
        self.refresh_controls()

    def show_grip(self, sample):
        if not isinstance(sample, dict) or type(sample.get('width_mm')) not in (int, float):
            return
        grip = '파지 있음' if sample.get('grip') is True else '파지 없음' if sample.get('grip') is False else '파지 미확인'
        busy = ' · 동작 중' if sample.get('busy') is True else ''
        self.grip.set(f"RG2  {sample['width_mm']:.1f} mm  ·  {grip}{busy}")
        self.grip_at = time.time()

    def show_tcp(self, tcp, state, motion):
        status = '대기' if state == 1 and motion == 0 else '이동 중' if state == 2 else '상태 확인 필요'
        self.tcp.set(f'TCP {tcp or "—"}  ·  {status}')

    def latest_gripper_event(self):
        path = self.run_dir / 'events.jsonl'
        try:
            stat = path.stat()
            if stat.st_mtime_ns == self.event_key:
                return
            self.event_key = stat.st_mtime_ns
            with path.open('rb') as stream:
                stream.seek(max(0, stat.st_size - 16384))
                lines = stream.read().splitlines()
            for line in reversed(lines):
                try:
                    event = json.loads(line)
                    if not isinstance(event, dict) or 'width_mm' not in event:
                        continue
                    timestamp = datetime.fromisoformat(event['at']).timestamp()
                except (ValueError, KeyError, TypeError):
                    continue
                if timestamp > self.grip_at and fresh(timestamp, 5):
                    self.show_grip(event)
                    self.grip_at = timestamp
                break
        except OSError:
            pass

    def render(self):
        frame_path = self.cv_dir / 'latest_prediction.jpg'
        try:
            frame = frame_path.stat()
            if not fresh(frame.st_mtime, 5):
                raise OSError('stale image')
            key = (frame.st_mtime_ns, self.screen.winfo_width(), self.screen.winfo_height())
            if key != self.frame_key and min(key[1:]) > 30:
                with self.image.open(frame_path) as image:
                    image.thumbnail((key[1], key[2]), self.image.Resampling.LANCZOS)
                    self.photo = self.image_tk.PhotoImage(image, master=self.root)
                self.screen.delete('all')
                self.screen.create_image(key[1] / 2, key[2] / 2, image=self.photo)
                self.frame_key = key
            self.camera_text.set('RealSense · 최신 영상')
        except (OSError, ValueError):
            had_image = self.photo is not None
            self.camera_text.set('영상 대기 · 카메라 창과 연결 상태를 확인하세요.')
            self.frame_key = self.photo = None
            if had_image or not self.screen.find_all():
                self.draw_placeholder()

        request = load_record(self.cv_dir / 'cv_request.json')
        answer = load_record(self.cv_dir / 'cv_response.json')
        target = answer.get('target_mm_zyz_deg')
        if (self.frame_key is not None and request.get('request_id') and
                request['request_id'] == answer.get('request_id') and fresh(answer.get('camera_stamp'), 2) and
                isinstance(target, list) and len(target) == 6 and all(type(x) in (int, float) for x in target)):
            kind = '집기' if answer.get('kind') == 'pick' else '적치'
            self.target.set(f'{kind} XYZ  {target[0]:.1f} · {target[1]:.1f} · {target[2]:.1f} mm')
        else:
            self.target.set('확정된 최신 CV 목표 없음')

        history = load_record(self.runtime / 'terminal_runtime/output/robot_pose_history.json')
        samples = history.get('samples')
        pose = samples[-1] if isinstance(samples, list) and samples else {}
        if isinstance(pose, dict) and fresh(pose.get('received_at_unix'), 3):
            self.show_tcp(pose.get('tcp_name'), pose.get('robot_state'), pose.get('motion_status'))
        elif not fresh(self.grip_at, 5):
            self.tcp.set('TCP —  ·  최신 상태 없음')
        self.latest_gripper_event()
        if self.grip_at and not fresh(self.grip_at, 5):
            self.grip.set('RG2 최신 상태 없음 · 장비 조회')
        self.refresh_capture()
        self.root.after(400, self.render)

    def close(self):
        if self.episode is not None:
            self.select_page('capture')
            self.messagebox.showinfo('시도 기록 중', '데이터 수집 화면에서 시도를 종료하고 저장해 주세요.',
                                     parent=self.root)
            return
        if self.jobs:
            self.messagebox.showinfo('실행 중', '현재 단계를 마치고 시작한 카메라·자세 수신·드라이버를 종료해 주세요.', parent=self.root)
            return
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runtime', type=Path, default=Path(__file__).resolve().parent,
                        help='sessions.sh가 있는 RG2 브랜치의 return_selection_dev 폴더')
    parser.add_argument('--run', default='staged-cv-trial', help='시험 폴더 이름')
    args = parser.parse_args()
    runtime = args.runtime.resolve()
    if not re.fullmatch(r'[A-Za-z0-9_-]+', args.run):
        parser.error('시험 이름은 영문·숫자·밑줄·하이픈만 사용할 수 있습니다.')
    if not all((runtime / name).is_file() for name in ('sessions.sh', 'session_robot_test.py')):
        parser.error('--runtime에 RG2 브랜치의 return_selection_dev 폴더를 지정하세요.')
    import tkinter as tk

    root = tk.Tk()
    FieldTrialUI(root, runtime, args.run)
    root.mainloop()


if __name__ == '__main__':
    main()
