#!/usr/bin/env python3
"""STT/LLM/CV 없이 고정 배치 물품을 시험한다. 기본은 연결 없는 사전 점검."""
import argparse
from datetime import datetime, timedelta, timezone
import json
import os
from pathlib import Path
import sys
import threading

sys.dont_write_bytecode = True

from lockerbot_return_selection.doosan_driver import load_driver_settings
from lockerbot_return_selection.item_transfer import load_transfer_policy
from lockerbot_return_selection.main_executor import report_dict
from lockerbot_return_selection.manual_workflow import (
    ManualWorkflowRuntime, load_manual_config, require_manual_ready,
)
from lockerbot_return_selection.reference import reference_root
from lockerbot_return_selection.robot_connection import load_connection_policy
from lockerbot_return_selection.selection import AuthenticatedSession, SelectionError, require_text
from lockerbot_return_selection.teaching import load_teaching
from lockerbot_return_selection.transfer_journal import TransferJournal

ROOT = Path(__file__).resolve().parent


def confirm(kind, details):
    print('\n작업자 확인:', kind, json.dumps(details, ensure_ascii=False, indent=2), file=sys.stderr)
    if kind == 'REVIEW_LINEAR_PATH':
        print('티칭 펜던트에서 현재 자세부터 표시된 직선 이동·자세·여유높이의 도달 가능성과 간섭을 검토하세요.', file=sys.stderr)
    print('실제로 확인했으면 "확인", 거절·없음은 "아니오": ', end='', file=sys.stderr, flush=True)
    answer = input().strip()
    if answer not in ('확인', '아니오'):
        raise ValueError('확인 또는 아니오를 입력해야 합니다. 자동 동의하지 않습니다.')
    return answer == '확인'


def test_storage(journal, config, *, initialize=False):
    """Only our explicitly initialized SQLite inside the owned journal folder."""
    path = journal.path.parent / 'manual_test.sqlite3'
    if path.is_symlink() or (not initialize and not path.is_file()):
        raise ValueError('시험 DB가 없거나 경로가 잘못되었습니다. --initialize로 새 시험 폴더를 만드세요.')
    source = reference_root(ROOT) / 'ws_cobot2/src/lockerbot_storage'
    sys.path.insert(0, str(source))
    import lockerbot_storage
    if Path(lockerbot_storage.__file__).resolve() != source / 'lockerbot_storage/__init__.py':
        raise ValueError('다른 작업 디렉토리의 storage가 로드되었습니다.')
    db = lockerbot_storage.Storage(path)
    if initialize:
        require_text(config['user_id'], 'user_id')
        db.initialize()
        db.register_user(config['user_id'], '수동 실물 시험 사용자')
        for item_id, item in config['items'].items():
            db.register_item(item_id, config['user_id'], item['name'], item['kind'], status=item['status'],
                location=item['location_id'], observed_at=datetime.now(timezone.utc) - timedelta(seconds=1))
    return db


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=ROOT / 'manual_test.json')
    parser.add_argument('--settings-dir', type=Path, default=ROOT)
    parser.add_argument('--run-dir', type=Path, default=ROOT / 'transfer_runs/manual-fixed-test')
    action = parser.add_mutually_exclusive_group()
    action.add_argument('--initialize', action='store_true', help='새 시험 DB·journal만 생성. ROS 시작 없음')
    action.add_argument('--execute', action='store_true', help='현장 설정·작업자 확인 후 실제 로봇 시험')
    action.add_argument('--retry-records', action='store_true', help='같은 시험 journal의 DB 기록만 복구. ROS 시작 없음')
    args = parser.parse_args()
    config_path = args.config if args.config.is_absolute() else ROOT / args.config
    settings_dir = args.settings_dir if args.settings_dir.is_absolute() else ROOT / args.settings_dir
    run_dir = args.run_dir if args.run_dir.is_absolute() else ROOT / args.run_dir
    config = load_manual_config(config_path)
    teaching = load_teaching(settings_dir / 'robot_teaching.json')
    policy = load_connection_policy(settings_dir / 'robot_connection.json')
    driver = load_driver_settings(settings_dir / 'doosan_driver.json')
    transfer = load_transfer_policy(settings_dir / 'item_transfer.json')
    issues = []
    for check in (lambda: require_manual_ready(config, teaching, policy), transfer.require_ready,
                  lambda: driver.require_ready(teaching, policy, gripper=True)):
        try:
            check()
        except (ValueError, SelectionError) as exc:
            issues.append(str(exc))
    if not config['execution_enabled'] or not config['operator_path_review_confirmed']:
        issues.append('수동 실행·작업자 경로 검토 설정이 비활성입니다.')
    if not any((args.execute, args.initialize, args.retry_records)):
        print(json.dumps(dict(config=str(config_path.resolve()), settings_dir=str(settings_dir.resolve()),
            run_dir=str(run_dir.resolve()), ready=not issues, issues=issues,
            service_clients_created=0, robot_motion_executed=False), ensure_ascii=False, indent=2))
        return 0 if not issues else 1
    if args.execute and issues:
        raise ValueError('실행 차단: ' + ' / '.join(issues))
    if args.execute and not sys.stdin.isatty():
        raise ValueError('수동 실물 시험은 작업자가 확인할 수 있는 터미널에서만 실행하세요.')
    require_text(config['user_id'], 'user_id')
    if not confirm('LOCAL_TEST_USER', dict(user_id=config['user_id'],
            run_dir=str(run_dir.resolve()), operation='initialize' if args.initialize else 'records' if args.retry_records else 'execute')):
        return 1
    journal = TransferJournal(run_dir, create=args.initialize)
    runtime = executor = node = context = thread = None
    try:
        storage = test_storage(journal, config, initialize=args.initialize)
        if args.initialize:
            print(json.dumps(dict(initialized=str(journal.path.parent), robot_motion_executed=False)))
            return 0
        session = AuthenticatedSession(config['session_id'], config['user_id'],
            datetime.now(timezone.utc) + timedelta(seconds=config['task']['timeout_seconds'] + 120), True)
        def audit(entry):
            with (journal.path.parent / 'manual_confirmations.jsonl').open('a', encoding='utf-8') as stream:
                stream.write(json.dumps(entry, ensure_ascii=False) + '\n')
                stream.flush()
                os.fsync(stream.fileno())
        if args.retry_records:
            runtime = ManualWorkflowRuntime(config=config, storage=storage, session=session,
                                            journal=journal, record_only=True)
            status = runtime.retry_records()
            print(json.dumps(dict(code=status.code.name, message=status.message, robot_motion_executed=False), ensure_ascii=False))
            return 0 if status.success else 1
        import rclpy
        from rclpy.context import Context
        from rclpy.node import Node
        from rclpy.signals import SignalHandlerOptions
        from lockerbot_return_selection.ros_executor_lifecycle import create_draining_executor
        context = Context()
        rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
        node = Node('manual_fixed_layout_test', context=context)
        runtime = ManualWorkflowRuntime(node, config=config, teaching=teaching, connection_policy=policy,
            driver_settings=driver, transfer_policy=transfer, storage=storage, session=session,
            journal=journal, confirm=confirm, audit=audit, allow_real_robot=True)
        executor = create_draining_executor(num_threads=4, context=context)
        executor.add_node(node)
        spin_errors = []
        def spin():
            try:
                executor.spin()
            except BaseException as exc:
                spin_errors.append(exc)
        thread = threading.Thread(target=spin)
        thread.start()
        report = runtime.execute()
        print(json.dumps(report_dict(report), ensure_ascii=False, indent=2))
        if spin_errors:
            raise RuntimeError('ROS 콜백 처리 실패: ' + repr(spin_errors))
        return 0 if report.status.success else 1
    finally:
        if executor is not None:
            while not executor.shutdown(timeout_sec=5.):
                print('ROS 콜백 종료 대기 중: 객체를 먼저 파괴하지 않습니다.', file=sys.stderr)
            if thread is not None:
                thread.join()
        if runtime is not None:
            runtime.close()
        if node is not None:
            node.destroy_node()
        if context is not None and context.ok():
            context.shutdown()
        journal.close()


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (ValueError, OSError, SelectionError) as exc:
        print('수동 시험 차단:', exc, file=sys.stderr)
        raise SystemExit(1)
