"""비동기 스레드 예외·미회수 Future 예외도 실패로 처리하는 ROS 테스트 실행기."""

import argparse
import gc
import io
from pathlib import Path
import sys
import threading
import unittest
from unittest.mock import patch


class StderrMirror(io.TextIOBase):
    """출력을 그대로 보여주면서 unittest 밖에서 출력되는 예외 표식을 보존한다."""

    def __init__(self, target):
        self.target = target
        self.fragments = []
        self.lock = threading.RLock()

    def write(self, text):
        with self.lock:
            self.fragments.append(text)
            return self.target.write(text)

    def flush(self):
        self.target.flush()


def run_suite(suite):
    original = sys.stderr
    mirror = StderrMirror(original)
    async_errors = []
    thread_hook, unraisable_hook = threading.excepthook, sys.unraisablehook

    def on_thread_error(args):
        async_errors.append(args.exc_value)
        thread_hook(args)

    def on_unraisable(args):
        async_errors.append(args.exc_value)
        unraisable_hook(args)

    with patch.object(sys, "stderr", mirror), patch.object(threading, "excepthook", on_thread_error), \
            patch.object(sys, "unraisablehook", on_unraisable):
        result = unittest.TextTestRunner(verbosity=2, stream=mirror).run(suite)
        # 마지막 test fixture와 Future 순환 참조의 정리 메시지도 검증 범위에 넣는다.
        gc.collect()
        gc.collect()
    output = "".join(mirror.fragments)
    markers = ("The following exception was never retrieved:",
               "cannot use Destroyable because destruction was requested",
               "Exception in thread", "Exception ignored in")
    detected = [marker for marker in markers if marker in output]
    if async_errors or detected:
        print(f"ROS 종료 검증 실패: 비동기 예외 {len(async_errors)}건, 표식 {detected}", file=original)
        return 1
    print("ROS 종료 검증: 백그라운드 예외·미회수 Future 예외 0건", file=original)
    return 0 if result.wasSuccessful() else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pattern", default="test_*.py")
    parser.add_argument("--repeat", type=int, default=1)
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error("repeat는 양수여야 합니다.")
    root = str(Path(__file__).resolve().parent)
    # 매 반복마다 새 TestCase 인스턴스로 생성한다.
    suite = unittest.TestSuite(unittest.defaultTestLoader.discover(root, pattern=args.pattern)
                               for _ in range(args.repeat))
    return run_suite(suite)


if __name__ == "__main__":
    raise SystemExit(main())
