"""출근/복귀 공통 트레이 제어. 인식/계산/동작/대화는 각각 주입한다."""
import time

# check_grasp_clearance는 비호출 회귀 검증이 patch하는 모듈 속성이므로 유지한다.
from lab_tray_grasp import make_grasp_plan, check_grasp_clearance
from lab_tray_overlap import analyze_overlap
from lab_tray_types import TrayPolicy, TrayResult, TrayUncertain, TrayReobserve, TrayPlanExpired, TrayScanTimeout


def _scan_log(message):
    try:
        print(message, flush=True)
    except OSError:
        pass  # 부가 진행 로그가 원본 관측의 반환값/예외를 가리지 않는다.


def store_tray(vision, robot, calibration, teaching, dialog, executor, normal_store,
               depth_fn, correction, *, policy=TrayPolicy(), geometry=None, method="center_normal"):
    """정상 최초 장면은 원래 수납 함수. 겹침 발생 후에는 새 관측으로 한 개씩 처리.

    normal_store(observation, record)는 기존 함수를 그대로 호출하는 어댑터다.
    성공 DB 기록과 실제 파지 피드백은 동일하지 않다. 새 안전 예외 모듈은 연결하지 않는다.
    """
    if method not in ("center_normal", "reflection"):
        raise ValueError(f"지원하지 않는 트레이 방식: {method}")
    table_z = min(teaching[name]["tcp"][2] for name in ("tray_corner_a", "tray_corner_b"))
    taught = teaching["tray_pick_axis"]["tcp"][3:]
    known, transferred, recorded = set(), set(), set()
    original_record = executor.record

    def record(label, kind, location):
        if label in recorded:
            raise RuntimeError(f"{label}: 중복 수납 기록을 차단했습니다.")
        original_record(label, kind, location)
        recorded.add(label)

    executor.record = record
    executor.max_plan_age_seconds = policy.max_plan_age_seconds
    requests, automatic_retries, last_reason = 0, 0, ""

    def result(reason="", *, complete=False):
        deferred = tuple(sorted(known - recorded))
        return TrayResult(tuple(sorted(recorded)), deferred, complete and not deferred, reason)

    def finish(reason="", *, complete=False):
        executor.close()
        return result(reason, complete=complete)


    def store_clear(observation):
        if transferred:
            # 열린 같은 층을 유지하고 새 스캔 결과로 원본 내부 관측/파지를 다시 계산한다.
            placed = executor.store_items_original(observation, correction, record)
            if placed is not None:
                transferred.update(placed)
            executor.close()  # 마지막 물품 뒤 실제 닫기 성공 후 대기 기록을 확정한다.
        else:
            executor.close()
            normal_store(observation, record)  # 최초 비겹침은 원래 호출 그대로다.
        return result("" if known <= recorded else "수납하지 못한 물품을 트레이에 남겼습니다.",
                      complete=known <= recorded)

    def remember(observation):
        # 기존 depthless의 종류별 기록을 재시도 사이에도 유지한다. 파지 가능한 items와 분리.
        known.update(observation.detected_labels)
        known.update(sample.label for sample in observation.items)

    def require_present(analysis):
        missing = known - recorded - transferred - set(analysis.labels)
        if missing:
            raise TrayReobserve(f"수납 전 관측에서 사라진 물품 {', '.join(sorted(missing))}을 다시 확인합니다.")

    def observe():
        from lab_entry_vision import LabVisionError, LabVisionTimeout
        executor.motion.taught("tray_scan")
        # 현재 모듈은 taught 완료 후 원본 scan_items의 프레임 정지 판정을 사용한다.
        # 기존 상위 scan_with_retries의 1.5초 고정 대기는 이 모듈에서는 적용하지 않는다.
        for attempt in range(4):
            attempt_started = time.perf_counter()
            try:
                observation = vision.observe_tray(robot, calibration, teaching, policy=policy, method=method)
                _scan_log(f"[트레이 관측 시도 {attempt + 1}/4] 완료 · {time.perf_counter() - attempt_started:.2f}초")
                return observation
            except LabVisionError as error:
                _scan_log(f"[트레이 관측 시도 {attempt + 1}/4] 실패 · {time.perf_counter() - attempt_started:.2f}초 · {error}")
                if executor.in_hand:
                    raise  # 파지 상태는 자동 재시도·해제·닫기하지 않는다.
                if attempt == 3:
                    if isinstance(error, LabVisionTimeout):
                        raise TrayScanTimeout(f"기술적 관측 시간 초과: 원본 스캔 4회 실패. {error}") from error
                    raise TrayUncertain(str(error)) from error
                time.sleep(1.)

    def rearrange(reason):
        nonlocal requests, automatic_retries
        executor.park()
        if requests >= 1 + policy.additional_requests:
            return reason
        requests += 1
        automatic_retries = 0
        response = dialog.wait_for_rearrangement(reason, timeout=policy.rearrange_seconds)
        return None if response == "confirmed" else f"재배치 {response}: {reason}"

    # 한 종류 한 개, 최대 4개. 재배치 응답 횟수도 제한해 무진행 무한 반복을 막는다.
    for _ in range((policy.max_items + policy.additional_requests + 2) * 4):
        try:
            observation = observe()
            remember(observation)
            if observation.retry_reason:
                raise TrayReobserve(observation.retry_reason)
            analysis = analyze_overlap(observation, table_z, policy, method=method)
            print(f"[트레이 판정] {analysis.state}, 물품={analysis.labels}, 상부 후보={analysis.candidates}, 사유={analysis.reason}", flush=True)
            known.update(analysis.labels)
            require_present(analysis)
            if set(analysis.labels) & transferred:
                raise TrayUncertain("이미 수납 처리한 종류가 트레이에서 다시 보입니다.")
            if analysis.state == "uncertain":
                raise TrayUncertain(analysis.reason)
            if analysis.state == "clear" and observation.scan_error:
                # 기존 평면 스캔이 실패한 결과를 정상 수납 성공으로 바꾸지 않는다.
                raise TrayReobserve(observation.scan_error)
            if not analysis.labels:
                if known - (recorded | transferred):
                    raise TrayUncertain("아직 수납하지 않은 물품이 관측에서 사라졌습니다.")
                return finish(complete=True)
            if analysis.state == "clear":
                return store_clear(observation)
            # clear는 위에서 기존 함수로 인계한다. 새 파지는 확인된 겹침에만 적용한다.
            candidates = analysis.candidates
            plans, reasons = [], []
            for label in candidates:
                try:
                    plan = make_grasp_plan(
                        analysis.poses[label], taught, observation.observed_at, correction, depth_fn,
                        table_z=table_z, source_xyz=next(s.center for s in observation.items if s.label == label))
                    plans.append(plan)
                except TrayUncertain as error:
                    reasons.append(str(error))
            if not plans:
                raise TrayUncertain("; ".join(reasons) or "파지 가능한 상부 물체가 없습니다.")
            # 첫 겹침 뒤에만 세션을 활성화한다. 간단 모의 executor의 기존 API도 보존한다.
            begin_session = getattr(executor, "begin_session", None)
            if begin_session is not None:
                begin_session()
            stored = executor.store_overlap(plans, observation, correction)
            if stored is None:
                return finish(executor.reason or "서랍에 수납할 공간이 없습니다.")
            transferred.add(stored)
            automatic_retries = 0
        except TrayScanTimeout as error:
            if executor.in_hand:
                raise
            executor.park()
            return finish(str(error))
        except TrayReobserve as error:
            if executor.in_hand:
                raise RuntimeError("파지 상태의 오류는 자동 재관측으로 복귀하지 않습니다.") from error
            last_reason = str(error)
            if automatic_retries < 3:  # 기존 스캔과 같은 최초 + 3회, 총 4회
                automatic_retries += 1
                print(f"[자동 재관측 {automatic_retries}/3] {last_reason}", flush=True)
                continue
            if isinstance(error, TrayPlanExpired):
                # 계산 지연은 사람이 물품을 옮겨 해결하는 문제가 아니다.
                return finish(f"자동 재관측 기한 초과로 보류: {last_reason}")
            stop_reason = rearrange(last_reason)
            if stop_reason is not None:
                return finish(stop_reason)
        except TrayUncertain as error:
            if executor.in_hand:
                raise  # 파지 중 오류는 재배치/자동 닫기로 전환하지 않는다.
            last_reason = str(error)
            # 이동/그리퍼 RuntimeError는 이 경로에 잡히지 않고 기존 상위 정지 처리로 전달된다.
            stop_reason = rearrange(last_reason)
            if stop_reason is not None:
                return finish(stop_reason)
            # '네'는 재스캔만 허용. 이전 selected/reservation은 다음 반복에서 사용하지 않는다.
    return finish(last_reason or "진행 횟수 안에 수납을 마치지 못했습니다.")
