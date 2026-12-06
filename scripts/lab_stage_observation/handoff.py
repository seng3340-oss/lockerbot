"""다시점 장면과 단일 시점 파지 입력 사이의 명시적 연결. 형상/파지 계산은 기존 함수다."""
from contextlib import nullcontext
from dataclasses import dataclass, field, replace
from types import SimpleNamespace
import math
import numpy as np
from .geometry import different, transform_points, Stage
from .perception import process_view
from .planner import SceneChanged
from .types import Stop
from lab_tray_flow import ObservationStopped


@dataclass(frozen=True)
class SingleViewCapture:
    frames: tuple
    detections: object  # 같은 LabVision.scan_items 호출에서 반환한 원래 리스트/객체
    scan_error: str
    source: str
    offline_only: bool = False
    diagnostics: dict = field(default_factory=dict)
    grasp_checks: tuple = ()  # 같은 원본 _stable_grasp 호출의 성공/실패와 원 ItemDetection 연결


def _capture_fresh(session, frames, now, max_age):
    # 원본의 plan 유효시간은 배치 관측 시각 기준이다. raw 각 프레임 나이는 바꾸지 않는다.
    from .freshness import observation_fresh
    reference = "batch" if getattr(session.backend, "geometric_ranking", False) is True else "all_frames"
    return observation_fresh(frames, now, max_age, reference=reference)


def legacy_observation(capture, calibration, teaching, *, policy, method):
    """이미 처리한 한 시점의 원래 스캔 결과와 프레임을 기존 observe_tray에 공급한다.

    카메라 읽기/신경망 추론/로봇 조회는 0회. 다른 시점의 표면·검출을 채워 넣지 않는다.
    """
    from lab_entry_vision import LabVision, LabVisionError
    from lab_tray_vision import TrayVision
    if not capture.frames or not capture.source:
        raise ValueError("원래 단일 시점 스캔과 출처가 필요합니다.")
    if capture.detections is None and not capture.scan_error:
        raise ValueError("원본 파지용 스캔 반환값이 없습니다.")

    class StoredVision:
        _lock = nullcontext()
        _source = SimpleNamespace(intr=capture.frames[0].intrinsics)
        _tracker = SimpleNamespace(transform_points=transform_points)
        _mask_point = staticmethod(LabVision._mask_point)

        def _require_open(self):
            pass  # 저장 자료만 처리하며 카메라 자원을 갖지 않는다.

        def _trace(self, *args, **kwargs):
            pass

        def scan_items(self, robot, matrix, *, frame_observer, samples, **kwargs):
            if samples != len(capture.frames):
                raise ValueError("원래 스캔과 정밀 관측 프레임 수가 다릅니다.")
            for frame in capture.frames:
                found = tuple({"label":d.label,"mask":d.mask,"conf":d.confidence} for d in frame.detections)
                frame_observer(frame.depth_mm,frame.flange_pose,found,frame.captured_at)
            if capture.scan_error:
                raise LabVisionError(capture.scan_error)
            return capture.detections  # 원래 객체의 닫힘 방향/폭/대표점을 보존한다.

    return TrayVision.observe_tray(StoredVision(),None,calibration,teaching,
                                  samples=len(capture.frames),policy=policy,method=method,diagnostics=False)


class ActiveObservationProvider:
    """store_tray의 관측 공급자. 불완전 결과를 기존 단일 스캔으로 fallback하지 않는다.

    factory(context) -> 새로운 Session. context에는 호출부 원래 자원과 선택 방식이 있다.
    저장된 한 시점의 원본 파지 검증과 Frame/View를 재사용한다. 최종 재촬영은 없다.
    합성 자료는 기본적으로 수납 입력으로 거부한다. allow_offline_handoff는 Mock 시험 전용.
    """
    def __init__(self, session_factory, *, allow_observation_motion=False,
                 allow_offline_handoff=False, trace=None):
        if not callable(session_factory):
            raise TypeError("새 관측 Session을 만드는 factory가 필요합니다.")
        self.session_factory = session_factory
        self.allow_observation_motion = allow_observation_motion
        self.allow_offline_handoff = allow_offline_handoff
        self.trace = trace
        self.sessions = []
        self.last_result = None
        self.last_stop = None
        self.handoffs = []
        self._active_handoff = None
        self.trace_errors = []

    def event(self, kind, **values):
        if self.trace is not None:
            try:
                self.trace(kind,**values)
            except OSError as error:
                # 부가 진단 출력만 해당한다. 수납/반환 DB 기록 콜백은 이 경로가 아니다.
                self.trace_errors.append({"event":kind,"reason":str(error)})

    def stop(self, status, reason, result=None):
        scene = None if result is None else result.scene
        labels = () if scene is None else tuple(sorted(scene.known_labels()))
        self._active_handoff = None
        self.last_stop = {"status":status.value,"reason":reason}
        self.event("active_observation_stopped",status=status.value,reason=reason)
        raise ObservationStopped(status.value,reason,labels=labels,observation_result=result)

    def __call__(self, *, vision, robot, calibration, teaching, policy, method):
        context = dict(vision=vision,robot=robot,calibration=calibration,teaching=teaching,
                       tray_policy=policy,method=method)
        # 새 사이클을 시작하면 이전 성공은 이력으로만 남고 실행 권한은 폐기한다.
        self._active_handoff = None
        self.last_result = None
        self.last_stop = None
        self.trace_errors.clear()
        try:
            session = self.session_factory(context)
        except ValueError as error:
            self.stop(Stop.ERROR,str(error))
        if any(session is previous for previous in self.sessions) or session._ran:
            self.stop(Stop.ERROR,"이전 수납 사이클의 관측 Session을 재사용할 수 없습니다.")
        expected = Stage.from_teaching(teaching,"caller teaching",session.policy.grid_mm)
        if (not np.allclose(expected.corners,session.stage.corners) or
                not np.allclose(expected.observation_center,session.stage.observation_center) or
                not np.allclose(calibration,session.calibration)):
            self.stop(Stop.ERROR,"관측 Session의 teaching/보정이 실제 호출부 입력과 다릅니다.")
        if session.policy.max_age_s > policy.max_plan_age_seconds:
            self.stop(Stop.ERROR,"관측이 기존 파지 유효시간보다 오래된 자료를 허용합니다.")
        self.sessions.append(session)
        result = session.run(allow_observation_motion=self.allow_observation_motion)
        self.last_result = result
        if result.status != Stop.FULFILLED:
            self.stop(result.status,result.reason,result)
        backend = session.backend
        if backend.offline and not self.allow_offline_handoff:
            self.stop(Stop.ERROR,"오프라인 관측 결과는 실제 수납에 전달하지 않습니다.",result)
        phase = backend.current()
        if phase.phase != "observing" or (getattr(backend,"geometric_ranking",False) is not True
                and not 0 <= session.clock()-phase.observed_at <= session.policy.max_pose_skew_s):
            self.stop(Stop.ERROR,"파지 전 확인을 시작할 관측 상태/현재 자세가 유효하지 않습니다.",result)
        reason = backend.changed()
        if reason:
            result.scene.invalidate(reason)
            self.stop(Stop.CHANGED,reason,result)
        checked_after = session.clock()
        if checked_after-session.started >= session.policy.max_seconds:
            self.stop(Stop.LIMIT,"기존 관측을 인계할 전체 관측 시간이 남지 않았습니다.",result)
        selected = None
        captures = getattr(session, "captures_by_view", {})
        known_labels = result.scene.known_labels()
        for stored_view in reversed(result.scene.views):
            original = captures.get(stored_view.observation_id)
            if not isinstance(original, SingleViewCapture) or original.scan_error or original.detections is None:
                continue
            frames = original.frames
            if (len(frames) != session.policy.frames_per_view or len(stored_view.frames) != len(frames)
                    or any(a.captured_at != b.captured_at or a.flange_pose != b.flange_pose
                           for a, b in zip(frames, stored_view.frames))
                    or not _capture_fresh(session, frames, checked_after,
                                          min(policy.max_plan_age_seconds,session.policy.max_age_s))):
                continue
            accepted = [item for item in original.detections if any(
                proof.get("success") is True and proof.get("detection") is item
                for proof in original.grasp_checks)]
            # 다른 시점으로 바뀌었을 때 보이는 면적 중심을 같은 점으로 합치지 않는다.
            # 저장된 이 단일 시점의 mask/depth 대응만 확인하며 새 geometry는 계산하지 않는다.
            need = math.ceil(len(frames)*session.policy.min_fraction)
            eligible_here = []
            for item in accepted:
                visible_count = sum(any(d.label == item.label and np.any(d.mask>0) for d in f.detections)
                                    for f in frames)
                depth_count = len({s.frame_id for s in stored_view.surfaces if s.label == item.label and len(s.points)})
                blocked = False
                for frame in frames:
                    excluded = np.zeros(frame.depth_mm.shape, bool)
                    if frame.gripper_mask is not None:
                        excluded |= np.asarray(frame.gripper_mask, bool)
                    if frame.interpolated_mask is not None:
                        excluded |= np.asarray(frame.interpolated_mask, bool)
                    if any(d.label == item.label and np.any((d.mask>0)&excluded) for d in frame.detections):
                        blocked = True
                        break
                if visible_count >= need and depth_count >= need and not blocked:
                    eligible_here.append(item)
            accepted = eligible_here
            # 최신 미검출은 과거의 물품이 사라졌다는 증거가 아니다. 유효한 이전 시점을 계속 찾는다.
            empty_confirmed = (not original.detections and not known_labels
                               and bool(stored_view.cells)
                               and all(state == "empty" for state in stored_view.cells.values()))
            if accepted or empty_confirmed:
                selected = (stored_view, original, accepted)
                break
        if selected is None:
            self.stop(Stop.PARTIAL,"유효시간 안에 원본 파지 안정성을 통과한 단일 시점 자료가 없습니다.",result)
        view, capture, accepted = selected
        frames = capture.frames
        if capture.offline_only and not self.allow_offline_handoff:
            self.stop(Stop.ERROR,"합성 파지용 검출 결과는 실제 수납에 전달하지 않습니다.",result)
        reason = backend.changed()
        if reason:
            result.scene.invalidate(reason)
            self.stop(Stop.CHANGED,reason,result)
        self._check_timing(session,frames,result)
        labels = [t.label for t in result.scene.tracks.values()]
        if len(labels) != len(set(labels)):
            self.stop(Stop.PARTIAL,"기존 수납은 동일 종류의 복수 물품을 지원하지 않습니다.",result)
        labels = sorted(result.scene.known_labels())
        # 최신 한 시점의 원자료만 기존 계산에 공급한다. 과거 하부 검출을 섞지 않는다.
        legacy_capture = capture if len(accepted) == len(capture.detections) else replace(capture,detections=accepted)
        observation = legacy_observation(legacy_capture,calibration,teaching,policy=policy,method=method)
        self._check_timing(session,frames,result)
        from lab_tray_overlap import analyze_overlap
        table_z = min(teaching[name]["tcp"][2] for name in ("tray_corner_a","tray_corner_b"))
        analysis = analyze_overlap(observation,table_z,policy,method=method)
        self._check_timing(session,frames,result)
        if analysis.state == "clear":
            if observation.scan_error or observation.scan_detections is None:
                self.stop(Stop.PARTIAL,observation.scan_error or "기존 정상 스캔 성공 자료가 없습니다.",result)
            eligible = tuple(item.label for item in observation.scan_detections)
            # 마지막 시점에서 관계를 놓쳤다고 과거의 확인된 겹침을 정상으로 뒤집지 않는다.
            if any(isinstance(state,tuple) and state[0] in eligible
                   for state in result.scene.relations.values()):
                self.stop(Stop.PARTIAL,"이전 시점의 겹침 관계가 최신 정상 판정으로 확인되지 않았습니다.",result)
        elif analysis.state == "overlap" and analysis.candidates:
            # 상부 후보의 법선/형상/안정성은 완성된 분석 함수가 판단한다.
            eligible = tuple(label for label in analysis.candidates if any(item.label == label for item in accepted))
        else:
            self.stop(Stop.PARTIAL,analysis.reason or "기존 파지 판단에서 처리 가능한 물품이 없습니다.",result)
        counts = {}
        for frame in frames:
            for label in {d.label for d in frame.detections if np.any(d.mask>0)}:
                counts[label] = counts.get(label,0)+1
        detected = {label for label,count in counts.items()
                    if count >= math.ceil(len(frames)*session.policy.min_fraction)}
        if not set(eligible) <= detected:
            self.stop(Stop.PARTIAL,"현재 파지 대상이 최신 프레임에서 가려져 있습니다. 제거로 판단하지 않습니다.",result)
        depth_seen = {label:len({s.frame_id for s in view.surfaces if s.label==label and len(s.points)})
                      for label in eligible}
        if any(count < math.ceil(len(frames)*session.policy.min_fraction) for count in depth_seen.values()):
            self.stop(Stop.PARTIAL,"현재 파지 대상의 원 촬영 깊이와 스캔 성공 자료가 대응하지 않습니다.",result)
        visible = set(observation.detected_labels)
        unobserved = tuple(sorted(set(labels)-visible))
        if not eligible:
            if labels:
                self.stop(Stop.PARTIAL,"최신 시점에 알려진 물품이 가려져 있습니다. 제거로 판단하지 않습니다.",result)
            if not all(state == "empty" for state in view.cells.values()):
                self.stop(Stop.PARTIAL,"빈 스테이지의 최신 상판 깊이를 확인하지 못했습니다.",result)
        self._check_timing(session,frames,result)
        if len([t.label for t in result.scene.tracks.values()]) != len({t.label for t in result.scene.tracks.values()}):
            self.stop(Stop.PARTIAL,"최신 관측에서 동일 종류의 복수 물품이 확인됐습니다.",result)
        labels = sorted(result.scene.known_labels())
        unobserved = tuple(sorted(set(labels)-visible))
        if not math.isfinite(observation.observed_at) or not _capture_fresh(
                session, frames, session.clock(), min(policy.max_plan_age_seconds,session.policy.max_age_s)):
            self.stop(Stop.ERROR,"기존 파지 입력 계산 중 관측 자료가 만료됐습니다.",result)
        # 인계 후보 외 물품은 장면 이력에 보존. 미검출을 제거/수납으로 기록하지 않는다.
        handoff = dict(observation=observation,capture=capture,stage_result=result,
                       analysis=analysis,analysis_policy=policy,analysis_table_z=table_z,
                       source_view=view.observation_id,checked_at=checked_after,method=method,
                       session=session,max_age_s=min(policy.max_plan_age_seconds,session.policy.max_age_s),
                       eligible_labels=eligible,known_labels=tuple(sorted(labels)),
                       unobserved_labels=unobserved,deferred_labels=tuple(sorted(set(labels)-set(eligible))),
                       requires_rescan_after_pick=analysis.state=="overlap",
                       requires_recheck_before_each_pick=True)
        self._active_handoff = handoff
        self.validate_for_execution(observation)
        # 최종 상태 검증을 통과한 경우에만 인계 완료 이력/로그를 공개한다.
        self.handoffs.append(handoff)
        self.event("active_observation_handoff",method=method,source_view=view.observation_id,
                   observed_at=observation.observed_at,frames=len(frames),additional_inference=0,
                   recheck_completed=False,reused_observation=True,additional_capture=0,
                   physical_grasp_verified=False,eligible_labels=eligible,
                   unobserved_labels=unobserved,requires_rescan_after_pick=handoff["requires_rescan_after_pick"],
                   requires_recheck_before_each_pick=True)
        return observation

    def validate_for_execution(self, observation):
        """기존 파지/정상 수납 호출 직전에 원 촬영 나이·장면·현재 자세를 다시 확인한다."""
        handoff = self._active_handoff
        if handoff is None or handoff["observation"] is not observation:
            self.stop(Stop.ERROR,"현재 인계와 다른 관측을 실행하려고 했습니다.",self.last_result)
        # 조회 도중 예외가 나더라도 이전 실행 권한이 남지 않게 한다.
        self._active_handoff = None
        session = handoff["session"]
        self._check_timing(session,handoff["capture"].frames,self.last_result,during_observation=False)
        if not _capture_fresh(session,handoff["capture"].frames,session.clock(),handoff["max_age_s"]):
            self.stop(Stop.ERROR,"파지 시작 전 관측 자료가 만료됐습니다.",self.last_result)
        reason = session.backend.changed()
        if reason:
            self.last_result.scene.invalidate(reason)
            self.stop(Stop.CHANGED,reason,self.last_result)
        current = session.backend.current()
        self._check_timing(session,handoff["capture"].frames,self.last_result,during_observation=False)
        if (current.phase != "observing" or
                (getattr(session.backend,"geometric_ranking",False) is not True and
                 not 0 <= session.clock()-current.observed_at <= session.policy.max_pose_skew_s)):
            self.stop(Stop.ERROR,"파지 시작 전 관측 자세/상태가 바뀌었습니다.",self.last_result)

        self._active_handoff = handoff

    def analysis_for(self, observation, *, policy, method, table_z):
        """같은 원본 입력으로 이미 계산한 완성본 분석만 재사용한다."""
        handoff = self._active_handoff
        if (handoff is not None and handoff["observation"] is observation
                and handoff["analysis_policy"] is policy and handoff["method"] == method
                and handoff["analysis_table_z"] == table_z):
            return handoff["analysis"]
        return None

    def metadata_for(self,observation):
        """단일 시점 자료를 바꾸지 않고 현재 인계의 장면/보류 정보를 전달한다."""
        handoff=self._active_handoff
        if handoff is None or handoff["observation"] is not observation:
            self.stop(Stop.ERROR,"현재 인계와 다른 관측의 메타데이터를 요청했습니다.",self.last_result)
        names=("known_labels","eligible_labels","unobserved_labels","deferred_labels","requires_rescan_after_pick",
               "requires_recheck_before_each_pick")
        return {name:handoff[name] for name in names}

    def validate_pick(self,observation,label):
        """실제 하강/닫기 직전 검사. 원래 이동으로 바뀐 카메라 자세를 NBV와 같게 요구하지 않는다."""
        from lab_tray_types import TrayPlanExpired
        handoff=self._active_handoff
        if handoff is None or handoff["observation"] is not observation or label not in handoff["eligible_labels"]:
            self.stop(Stop.ERROR,"현재 인계가 승인하지 않은 물품을 파지하려고 했습니다.",self.last_result)
        self._active_handoff=None
        session=handoff["session"]
        def timing():
            now=session.clock()
            if not _capture_fresh(session,handoff["capture"].frames,now,handoff["max_age_s"]):
                self.event("prepick_expired",label=label,source_view=handoff["source_view"])
                raise TrayPlanExpired(f"{label}: 서랍 관측/계획/접근 중 원 촬영 자료가 만료되어 새 관측이 필요합니다.")
        timing()
        reason=session.backend.changed()
        if reason:
            self.last_result.scene.invalidate(reason)
            self.stop(Stop.CHANGED,reason,self.last_result)
        current=session.backend.current()
        timing()
        if (current.phase not in ("observing","pregrasp") or
                (getattr(session.backend,"geometric_ranking",False) is not True and
                 not 0<=session.clock()-current.observed_at<=session.policy.max_pose_skew_s)):
            self.stop(Stop.ERROR,"실제 파지 전 상태/현재 자세가 유효하지 않습니다.",self.last_result)
        self._active_handoff=handoff
        self.event("prepick_validated",label=label,source_view=handoff["source_view"],
                   original_observed_at=observation.observed_at,additional_inference=0)

    def _check_timing(self, session, frames, result, *, during_observation=True):
        """촬영·후처리·최종 상태 조회 뒤에도 동일한 시계/상한을 적용한다."""
        now = session.clock()
        if during_observation and now-session.started >= session.policy.max_seconds:
            self.stop(Stop.LIMIT,"관측/인계 계산 중 전체 관측 시간 상한에 도달했습니다.",result)
        if not _capture_fresh(session,frames,now,session.policy.max_age_s):
            self.stop(Stop.ERROR,"관측/인계 계산 중 원 촬영 자료가 만료됐습니다.",result)
        return now
