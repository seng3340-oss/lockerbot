"""ROS 콜백을 마친 뒤 알림 객체를 해제하는 executor. 임포트 시 ROS 연결 없음.

이 환경의 Jazzy MultiThreadedExecutor.shutdown은 내부 guard condition을
worker join보다 먼저 파괴한다. 준비된 콜백의 gc.trigger()와 겹치면
InvalidHandle이 발생하므로, 콜백 배출 → spin 종료 → worker join → 내부
자원 해제 순서를 적용한다. 제조사/설치된 rclpy 파일은 수정하지 않는다.
"""

import math
import threading
import time


def create_draining_executor(*, num_threads=4, context=None):
    """사용자가 초기화한 ROS context에서만 생성한다. 노드·장비는 생성하지 않는다."""
    from rclpy.executors import Executor, MultiThreadedExecutor

    class DrainingExecutor(MultiThreadedExecutor):
        """Jazzy의 두 task 생성 지점을 추적하여 종료 중 미완료 콜백을 보존한다.

        create_task는 액션/완료 콜백, _make_handler는 서비스/타이머 등 entity
        콜백을 포함한다. Future.done뿐 아니라 Task.executing도 확인해야
        완료 콜백을 다시 예약하는 마지막 구간까지 종료됐음을 알 수 있다.
        """

        def __init__(self):
            self._lifecycle_lock = threading.RLock()
            self._shutdown_owner = threading.Lock()
            self._tracked_callbacks = set()
            self._callback_errors = []
            self._closing_dispatch = False
            self._resources_stopped = False
            super().__init__(num_threads=num_threads, context=context)

        @property
        def resources_stopped(self):
            return self._resources_stopped

        @property
        def callback_errors(self):
            with self._lifecycle_lock:
                self._retire_finished()
                return tuple(self._callback_errors)

        def _retire_finished(self):
            for task in tuple(self._tracked_callbacks):
                if (task.done() or task.cancelled()) and not task.executing():
                    error = task.exception()
                    if error is not None:
                        self._callback_errors.append(error)
                    self._tracked_callbacks.remove(task)

        def create_task(self, callback, *args, **kwargs):
            with self._lifecycle_lock:
                self._retire_finished()
                task = super().create_task(callback, *args, **kwargs)
                self._tracked_callbacks.add(task)
                return task

        def _make_handler(self, *args, **kwargs):
            with self._lifecycle_lock:
                self._retire_finished()
                task = super()._make_handler(*args, **kwargs)
                self._tracked_callbacks.add(task)
                return task

        def shutdown(self, timeout_sec=None, *, wait_for_threads=True):
            """시간 내 배출 실패 시 False. 동작 취소·객체 파괴·강제 종료는 하지 않는다.

            호출자는 새 요청 접수와 자신이 소유한 반복 타이머를 먼저 멈춘다.
            context는 반환 후에 종료한다. 콜백 내부에서 호출하지 않는다.
            이 구현은 Jazzy의 _make_handler/_spin_done/_executor 종료 지점을
            사용하므로 다른 ROS 배포판에서는 회귀 검증 후 사용해야 한다.
            """
            if not wait_for_threads:
                raise ValueError("객체 해제 전에 worker 종료 확인이 필요합니다.")
            if timeout_sec is not None and (
                    type(timeout_sec) not in (int, float) or not math.isfinite(timeout_sec)):
                raise ValueError("종료 대기 시간은 유한한 숫자 또는 None이어야 합니다.")
            deadline = (None if timeout_sec is None or timeout_sec < 0
                        else time.monotonic() + timeout_sec)
            if not self._shutdown_owner.acquire(blocking=False):
                return False
            try:
                if self._resources_stopped:
                    return True
                # spin이 살아 있어야 실행 중 서비스 응답/액션 완료도 처리된다.
                while not self._closing_dispatch:
                    with self._lifecycle_lock:
                        self._retire_finished()
                        if not self._tracked_callbacks:
                            self._closing_dispatch = True
                            with self._shutdown_lock:
                                self._is_shutdown = True
                            self.wake()
                            break
                    if deadline is not None and time.monotonic() >= deadline:
                        return False
                    if self.is_spinning:
                        time.sleep(.001)
                    else:
                        # CLI의 KeyboardInterrupt 이후에는 호출자 스레드가 배출한다.
                        try:
                            self.spin_once(timeout_sec=.005)
                        except Exception as exc:
                            with self._lifecycle_lock:
                                self._retire_finished()
                                if not any(error is exc for error in self._callback_errors):
                                    raise
                remaining = None if deadline is None else max(0., deadline - time.monotonic())
                if not self._spin_done.wait(remaining):
                    return False
                # 마지막 spin에서 이미 선택된 handler도 guard가 살아 있을 때 마친다.
                while True:
                    with self._lifecycle_lock:
                        self._retire_finished()
                        if not self._tracked_callbacks:
                            break
                    if deadline is not None and time.monotonic() >= deadline:
                        return False
                    time.sleep(.001)
                self._executor.shutdown(wait=True)
                # 설치된 MultiThreadedExecutor의 파괴 순서를 재호출하지 않고,
                # worker가 끝난 뒤 base의 wait set/guard 정리만 수행한다.
                stopped = Executor.shutdown(self, timeout_sec=0.)
                self._resources_stopped = bool(stopped)
                errors = self.callback_errors
                if errors:
                    # Future 예외를 읽기만 해서 경고를 숨기지 않고 호출자에게 실패 전달.
                    raise RuntimeError(f"ROS 콜백 {len(errors)}건이 예외로 종료됐습니다.") from errors[0]
                return stopped
            finally:
                self._shutdown_owner.release()

    return DrainingExecutor()
