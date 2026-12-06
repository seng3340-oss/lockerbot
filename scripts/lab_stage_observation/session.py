"""능동 관측 상태기계. 소유자가 주입한 관측 전용 backend만 사용하며 수납 호출은 없다."""
import time
import sys
from .geometry import different
from .perception import process_view
from .planner import Scene, SceneChanged, rank_candidates
from .types import Result, Stop, BudgetExceeded


class Session:
    """backend 계약:

    offline: bool
    current() -> Current: 매번 실제 현재 자세/시각을 읽는다.
    evaluate(candidate, current, now) -> Feasibility: 전체 경로/탈출 포함 새 검사.
    move(candidate, evidence, deadline): 검사된 경유 경로만 이동하고 정지/도착 확인.
    capture(candidate, timeout) -> tuple[Frame,...]: 기존 열린 카메라/추론 재사용.
    changed() -> str: 사람 재배치/장면 변경 이벤트, 없으면 빈 문자열.

    각 메서드는 deadline/timeout 안에 반환해야 한다. 임의 Python callback을 강제 종료해
    이동을 중단시키지 않는다. 실물 backend의 timeout/정지는 소유자의 책임이다.
    """
    def __init__(self, teaching, candidates, baseline, calibration, calibration_source, backend,
                 *, policy=None, teaching_source="caller teaching", clock=time.monotonic, writer=None, candidate_provider=None, surface_reference=None):
        from .types import Policy
        from .geometry import Stage, rigid
        self.policy = policy or Policy()
        self.stage = Stage.from_teaching(teaching, teaching_source, self.policy.grid_mm, surface_reference=surface_reference)
        self.teaching = teaching
        self.candidates, self.baseline = tuple(candidates), baseline
        if len(candidates) != self.policy.candidate_count:
            raise ValueError("추가 후보 슬롯 수와 candidate_count가 다릅니다(기준 관측 제외).")
        ids = [c.candidate_id for c in (*self.candidates, baseline)]
        if len(ids) != len(set(ids)):
            raise ValueError("기준/추가 후보 ID 중복")
        self.calibration = rigid(calibration).copy()
        self.calibration_source = calibration_source
        self.backend, self.clock, self.writer = backend, clock, writer
        self.scene = Scene(self.stage, self.policy, age_reference="batch"
                           if getattr(backend,"geometric_ranking",False) else "all_frames")
        self.candidate_provider = candidate_provider
        self._candidate_ids = frozenset(ids[:-1])
        self.last_candidate = None
        self.events = []
        self.visits = 0
        self.started = None
        self.attempted = []
        self.captures_by_view = {}
        self._ran = False

    def event(self, kind, **values):
        event = {"event": kind, "at": self.clock(), **values}
        self.events.append(event)
        if self.writer is not None:
            try:
                self.writer.event(event)
            except OSError as error:
                # 부가 로그 출력 실패가 관측 결과나 원래 장비/시간상한 예외를 교체하지 않는다.
                self.events.append({"event": "event_sink_error", "at": event["at"],
                                    "for_event": kind, "reason": str(error)})

    def finish(self, status, reason):
        _, metrics = self.scene.readiness(self.clock())
        self.event("finished", status=status.value, reason=reason, visits=self.visits,
                   valid_views=metrics["distinct_live_views"], elapsed_seconds=self.clock()-self.started,
                   requires_pregrasp_recheck=True)
        return Result(status, reason, self.scene, tuple(self.events), self.visits, metrics["distinct_live_views"])

    def changed(self):
        reason = self.backend.changed()
        if reason:
            self.scene.invalidate(reason)
            raise SceneChanged(reason)

    def expired(self):
        return self.clock() - self.started >= self.policy.max_seconds

    def visit(self, candidate, *, current=None, evidence=None, allow_motion=False):
        self.changed()
        if self.expired():
            return False
        current = self.backend.current() if current is None else current
        if self.expired():
            return False
        if current.phase != "observing":
            raise ValueError("파지/수납 상태에서 능동 관측을 시작할 수 없습니다.")
        p = self.policy
        if (not getattr(self.backend,"geometric_ranking",False)
                and not 0 <= self.clock()-current.observed_at <= p.max_pose_skew_s):
            raise ValueError("현재 자세가 오래됐습니다.")
        needs_move = different(candidate.camera_pose, current.camera_pose, p.duplicate_position_mm, p.duplicate_rotation_deg)
        if needs_move:
            prepare = getattr(self.backend,"prepare_candidate",None) if getattr(self.backend,"geometric_ranking",False) else None
            if candidate.target_joints is None and prepare is not None:
                # 관절값 없이 저장한 기존 tray_scan도 원본처럼 필요한 순간에만 IK를 구한다.
                candidate = prepare(candidate,current)
                if self.expired():
                    return False
                current = self.backend.current()
                if self.expired():
                    return False
                if current.phase != "observing":
                    raise ValueError("파지/수납 상태에서 관측 이동을 시작할 수 없습니다.")
            validation_started = self.clock()
            evidence = self.backend.evaluate(candidate, current, self.clock()) if evidence is None else evidence
            if self.expired():
                return False
            if not evidence.complete(current, self.clock(), p.max_pose_skew_s, candidate):
                return False
            if not self.backend.offline and (not allow_motion or evidence.offline_only):
                return False
            self.event("move_selected", candidate=candidate.candidate_id, checks=evidence.checks,
                       source=evidence.source, offline_only=evidence.offline_only,
                       validation_scope=evidence.validation_scope,
                       validation_seconds=self.clock()-validation_started)
            move_started = self.clock()
            self.backend.move(candidate, evidence, self.started+p.max_seconds)
            self.event("move_completed",candidate=candidate.candidate_id,move_seconds=self.clock()-move_started)
        self.changed()
        if self.expired():
            return False
        arrived = self.backend.current()
        if arrived.phase != "observing" or different(candidate.camera_pose, arrived.camera_pose,
                                                       p.duplicate_position_mm, p.duplicate_rotation_deg):
            raise ValueError("관측 자세 도착/정지 상태를 확인하지 못했습니다.")
        self.last_candidate = candidate
        self.visits += 1
        self.attempted.append(arrived.camera_pose)
        self.event("visit", candidate=candidate.candidate_id, visit=self.visits,
                   frames_per_view=p.frames_per_view, retries_per_view=p.retries_per_view)
        last_error = None
        for attempt in range(p.retries_per_view+1):
            self.changed()
            remaining = p.max_seconds-(self.clock()-self.started)
            if remaining <= 0:
                return False
            try:
                # 재시도 전에 물리 이동하지 않는다. 프레임은 매번 새로 얻는다.
                self.event("capture_attempt", candidate=candidate.candidate_id, attempt=attempt+1)
                capture=getattr(self.backend,"capture_overview",None) or self.backend.capture
                frames = tuple(capture(candidate, min(p.capture_timeout_s, remaining)))
                self.changed()
                if self.expired():
                    return False
                # backend의 프레임 ID는 시점마다 재사용될 수 있으므로 관측 ID로 이름공간 분리.
                from dataclasses import replace
                observation_id = f"view-{self.visits}"
                frames = tuple(replace(f, frame_id=f"{observation_id}:{f.frame_id}") for f in frames)
                view = process_view(observation_id, candidate.candidate_id, frames, self.stage,
                                    self.calibration, self.calibration_source, p)
                if self.expired():
                    return False
                if any(different(candidate.camera_pose, pose, p.duplicate_position_mm, p.duplicate_rotation_deg)
                       for pose in view.camera_poses):
                    raise ValueError("촬영 실제 카메라 자세와 선택 시점 불일치")
                if self.writer is not None:
                    self.writer.view(view)
                if self.expired():
                    return False
                # 타임스탬프를 덮어쓰지 않으며 처리 중 경과 시간도 유효시간에 반영한다.
                actual = self.scene.add(view, self.clock())
                capture_record = getattr(self.backend, "last_capture", None)
                if capture_record is not None:
                    self.captures_by_view[observation_id] = capture_record
                self.event("observation", candidate=candidate.candidate_id, observation_id=observation_id,
                           actual_gain=actual, processing_seconds=view.settings.get("processing_seconds",{}),
                           capture_diagnostics=getattr(getattr(self.backend,"last_capture",None),"diagnostics",{}), captured_at=[f.captured_at for f in frames],
                           issues=list(view.issues), attempt=attempt+1)
                return True
            except SceneChanged:
                raise
            except (ValueError, RuntimeError) as error:
                last_error = error
                from lab_entry_vision import LabVisionTimeout
                # 실물 상태/RPC/계약 오류를 일시적 영상 오류로 반복하지 않는다.
                # 제한된 안정 관측 시간 초과만 재촬영한다. 닫힌 카메라/센서 읽기 실패는 전달한다.
                retryable = self.backend.offline or isinstance(error,LabVisionTimeout)
                self.event("capture_error", candidate=candidate.candidate_id, attempt=attempt+1,
                           reason=str(error), retryable=retryable,
                           capture_diagnostics=getattr(self.backend,"last_capture_diagnostics",{}))
                if not retryable:
                    raise
        raise RuntimeError(f"관측 재시도 소진: {last_error}") from last_error

    def run(self, *, allow_observation_motion=False):
        if self._ran:
            raise ValueError("관측 세션은 재사용할 수 없습니다.")
        self._ran = True
        self.started = self.clock()
        self.event("started", candidate_count=len(self.candidates), baseline_in_candidate_count=False, baseline_in_max_visits=True, baseline_observation_count=1,
                   maximum_visits=self.policy.max_visits, frames_per_view=self.policy.frames_per_view,
                   retries_per_view=self.policy.retries_per_view, offline=self.backend.offline,
                   teaching_source=self.stage.source,
                   observation_center=self.stage.observation_center.tolist(),
                   geometric_center=self.stage.geometric_center.tolist(),
                   operating_corners=self.stage.corners.tolist(), physical_boundary_confirmed=False,
                   surface_reference_source="teaching operating plane (physical surface unconfirmed)"
                   if self.stage.surface_reference is None else self.stage.surface_reference["source"])
        if not self.backend.offline and not allow_observation_motion:
            return self.finish(Stop.NO_CANDIDATE, "실물 관측 이동이 허용되지 않았습니다.")
        try:
            if not self.visit(self.baseline, allow_motion=allow_observation_motion):
                return self.finish(Stop.LIMIT if self.expired() else Stop.NO_CANDIDATE,
                                   "기준 관측의 시간 상한 또는 이동 검사 미충족")
            while True:
                self.changed()
                fulfilled, metrics = self.scene.readiness(self.clock())
                self.event("scene_quality", **metrics)
                # 상한이 먼저 도달했다면 성공 상태로 바꾸지 않는다.
                if self.expired() or self.visits >= self.policy.max_visits:
                    return self.finish(Stop.LIMIT, "전체 관측 시간 또는 기준 포함 방문 횟수 상한")
                if fulfilled:
                    return self.finish(Stop.FULFILLED, "전체 개요의 추가 시점·영역·관계 안정·정보 증가 조건 충족. 물품별 파지 판단은 별도")
                if (metrics["distinct_live_views"] >= 1+self.policy.min_additional_views
                        and self.scene.low_gain_updates >= self.policy.stable_updates):
                    return self.finish(Stop.PARTIAL, "추가 정보 증가 감소, 미확인 영역/표면/관계 잔존")
                planning_started = self.clock()
                if self.candidate_provider is not None:
                    current = self.backend.current()
                    updated = tuple(self.candidate_provider(self.scene,current))
                    if (len(updated) != self.policy.candidate_count or
                            frozenset(c.candidate_id for c in updated) != self._candidate_ids):
                        raise ValueError("장면 갱신 후 후보 슬롯 수/ID가 바뀌었습니다.")
                    self.candidates = updated
                    self.event("candidates_regenerated", derivation=getattr(self.candidate_provider,"last_metadata",{}),
                               planning_seconds=self.clock()-planning_started,
                               path_reference_mm=self.stage.observation_center.tolist(),
                               candidates=[{"candidate": c.candidate_id,"camera_pose": c.camera_pose.tolist(),
                                            "aim_point_base_mm": c.aim_point_base_mm} for c in updated])
                if self.expired():
                    return self.finish(Stop.LIMIT, "후보 준비 중 전체 관측 시간 상한")
                self.changed()
                # 후보 생성/IK 계산 전 자세의 시각을 갱신하지 않고 실제 자세를 다시 읽는다.
                current = self.backend.current()
                ranking_started = self.clock()
                ranked, rejected = rank_candidates(self.scene, self.candidates, current, self.clock(),
                                                    self.backend.evaluate, self.attempted,
                                                    offline=self.backend.offline, stop_requested=self.expired,
                                                    geometric_only=getattr(self.backend,"geometric_ranking",False),
                                                    gripper_blocking=not getattr(self.backend,"geometric_ranking",False))
                self.event("candidate_ranking", ranking_seconds=self.clock()-ranking_started,
                           strategy="geometry_then_selected_ik" if getattr(self.backend,"geometric_ranking",False) else "full_route_evaluation",
                           from_joints=list(current.joints),
                           ranked=[{"candidate": r.candidate.candidate_id, "score": r.score,
                                    "expected_gain": r.expected_gain, "movement_cost": r.movement_cost,
                                    "gripper_occlusion": r.occlusion, "reasons": r.reasons} for r in ranked],
                           rejected=list(rejected))
                if self.expired():
                    return self.finish(Stop.LIMIT, "후보 평가 중 전체 관측 시간 상한")
                self.changed()
                if not ranked:
                    exhausted = all(any(not different(c.camera_pose, old, self.policy.duplicate_position_mm,
                                                       self.policy.duplicate_rotation_deg) for old in self.attempted)
                                    for c in self.candidates)
                    return self.finish(Stop.PARTIAL if exhausted else Stop.NO_CANDIDATE,
                                       "후보 소진, 미확인 정보 존재" if exhausted else "현재 자세에서 이동 가능한 새 후보 없음")
                moved = False
                for chosen in ranked:
                    candidate = chosen.candidate
                    prepare = getattr(self.backend,"prepare_candidate",None) if getattr(self.backend,"geometric_ranking",False) else None
                    if prepare is not None:
                        # 기하 순위 상위 후보부터 필요한 IK만 계산한다. 도달 불가 후보는 다음 순위로 넘긴다.
                        try:
                            prepare_started = self.clock()
                            prepare_current = self.backend.current()
                            if self.expired():
                                return self.finish(Stop.LIMIT,"선택 후보 자세 조회 중 전체 관측 시간 상한")
                            if prepare_current.phase != "observing":
                                raise ValueError("파지/수납 상태에서 다음 관측 후보를 준비할 수 없습니다.")
                            candidate = prepare(candidate,prepare_current)
                            self.event("selected_candidate_prepared",candidate=candidate.candidate_id,
                                       preparation_seconds=self.clock()-prepare_started)
                        except RuntimeError as error:
                            # 실제 원본이 이미 로딩된 경우에만 도달 불가 예외를 분류한다.
                            # 독립 실행의 경로 import 실패로 장비 원예외를 덮어쓰지 않는다.
                            rejection = getattr(sys.modules.get("track_card_v2"),"PathRejected",None)
                            if rejection is None or not isinstance(error,rejection):
                                raise
                            self.event("candidate_unreachable",candidate=candidate.candidate_id,reason=str(error))
                            continue
                        if self.expired():
                            return self.finish(Stop.LIMIT,"선택 후보 준비 중 전체 관측 시간 상한")
                    # 순위 계산에 사용한 자세/검사 증거는 이동 권한으로 재사용하지 않는다.
                    if self.visit(candidate, allow_motion=allow_observation_motion):
                        moved = True
                        break
                    if self.expired():
                        return self.finish(Stop.LIMIT,"이동 직전 전체 관측 시간 상한")
                    # 기존 엄격 모드의 동작은 유지. native 모드만 다음 기하 후보를 확인한다.
                    if not getattr(self.backend,"geometric_ranking",False):
                        break
                if not moved:
                    return self.finish(Stop.NO_CANDIDATE,"이동 가능한 선택 후보 없음 또는 이동 직전 검사 실패")
        except KeyboardInterrupt:
            self.last_result = self.finish(Stop.USER, "사용자 중단. 자동 복귀/그리퍼 동작 없음")
            raise
        except SceneChanged as error:
            return self.finish(Stop.CHANGED, str(error))
        except BudgetExceeded as error:
            self.last_result = self.finish(Stop.LIMIT, str(error))
            return self.last_result
        except (ValueError, RuntimeError, OSError) as error:
            result = self.finish(Stop.ERROR, str(error))
            if not self.backend.offline:
                self.last_result = result
                raise  # 실물 예외는 원래 소유자의 정지 처리로 그대로 전달한다.
            return result
