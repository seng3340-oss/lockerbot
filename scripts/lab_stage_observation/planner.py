"""통합 장면과 가벼운 다음 시점 평가. 숨은 형상/미래 품질을 안다고 가정하지 않는다."""
import math
import numpy as np
from .geometry import different, project, rigid
from .types import Track, Ranked
from .freshness import observation_fresh


class SceneChanged(RuntimeError):
    pass


class Scene:
    def __init__(self, stage, policy, *, age_reference="all_frames"):
        if age_reference not in ("all_frames","batch"):
            raise ValueError("관측 시각 기준은 all_frames 또는 batch여야 합니다.")
        self.age_reference = age_reference
        self.stage, self.policy = stage, policy
        self.views = []  # 만료/무효화돼도 원자료는 이력에 남는다.
        self.invalidated = False
        self.invalid_reason = ""
        self.cells = {i: "unknown" for i in range(len(stage.grid))}
        self.heights = {}
        self.tracks = {}
        self.relations = {}
        self.issues = set()
        self.active_views = []
        self.gains = []
        self.stable_updates = 0
        self.low_gain_updates = 0
        self.previous_relations = None
        self.previous_signature = None
        self._refresh_key = None

    def scene_issues(self):
        """물품별 정밀 표면 부족과 전체 장면의 오류/관계 충돌을 구분한다."""
        return {issue for issue in self.issues
                if issue != "cell_observation_conflict"
                and not issue.startswith(("object_needs_other_view:","depth_missing:"))}

    def known_labels(self):
        # 깊이 부족 검출은 위치를 만들어내지 않고 종류 이력만 별도로 남긴다.
        return {t.label for t in self.tracks.values()} | {
            issue.split(":")[1] for issue in self.issues if issue.startswith("depth_missing:")}

    def invalidate(self, reason):
        self.invalidated, self.invalid_reason = True, reason
        self.cells = {i: "unknown" for i in self.cells}
        self.heights.clear()
        self.tracks.clear()
        self.relations.clear()
        self.active_views.clear()
        self.issues.add("scene_invalidated")
        self.stable_updates = 0
        self.low_gain_updates = 0

    def refresh(self, now):
        if self.invalidated:
            return
        p = self.policy
        active = [v for v in self.views if (
            all(math.isfinite(f.captured_at) and 0 <= now-f.captured_at for f in v.frames)
            if p.retain_overview_history else
            observation_fresh(v.frames,now,p.max_age_s,reference=self.age_reference))]
        refresh_key = tuple(id(v) for v in active)
        if self._refresh_key == refresh_key:
            return  # 동일 원자료를 readiness/순위/로그마다 다시 연결·통합하지 않는다.
        self.active_views = active
        self.cells = {i: "unknown" for i in self.cells}
        self.heights, self.tracks, self.relations, self.issues = {}, {}, {}, set()
        cell_votes = {}
        relation_votes = {}
        unlabelled_cells = set()
        for view in self.active_views:
            self.issues.update(issue for issue in view.issues if issue != "unlabelled_foreground")
            current_unlabelled = view.settings.get("unlabelled_foreground_cells")
            if current_unlabelled is None:
                # 구버전 기록에는 위치 증거가 없어 해소되었다고 임의 판단하지 않는다.
                if "unlabelled_foreground" in view.issues:
                    self.issues.add("unlabelled_foreground")
            else:
                resolved = {cell for cell,state in view.cells.items() if state == "empty"}
                resolved.update(cell for surface in view.surfaces if surface.stable for cell in surface.stage_cells)
                unlabelled_cells.difference_update(resolved)
                unlabelled_cells.update(current_unlabelled)
            for cell, state in view.cells.items():
                if state != "unknown":
                    cell_votes.setdefault(cell, set()).add(state)
            for cell, h in view.heights_mm.items():
                self.heights[cell] = h
            view_track_ids = set()
            frame_groups = {}
            for surface in view.surfaces:
                frame_groups.setdefault(surface.frame_id, []).append(surface)
            for samples in frame_groups.values():
                used = set()
                for s in samples:
                    # 종류만으로 연결하지 않는다. 관측 영역 교차와 거리를 함께 확인한다.
                    matches = []
                    for key, track in self.tracks.items():
                        if key in used or track.label != s.label:
                            continue
                        if any(old.stage_cells & s.stage_cells and np.linalg.norm(old.center-s.center) <= p.association_mm
                               for _, old in track.samples):
                            matches.append(track)
                    if len(matches) == 1:
                        track = matches[0]
                    else:
                        key = f"object-{len(self.tracks)+1}"
                        track = Track(key, s.label, ambiguous=len(matches) > 1)
                        self.tracks[key] = track
                        for match in matches:
                            match.ambiguous = True
                    used.add(track.track_id)
                    view_track_ids.add(track.track_id)
                    track.samples.append((view.observation_id, s))
            # 같은 종류가 여러 인스턴스면 label 기반 완성본 관계를 연결하지 않는다.
            by_label = {}
            for key in view_track_ids:
                by_label.setdefault(self.tracks[key].label, []).append(key)
            duplicate = any(len(ids) > 1 for ids in by_label.values())
            if duplicate:
                self.issues.add("duplicate_class_bridge_unsupported")
            if view.relations_known and not duplicate:
                visible_labels = {s.label for s in view.surfaces if s.stable}
                for upper, lower in view.relations:
                    if upper in by_label and (lower is None or lower in by_label):
                        u = by_label[upper][0]
                        l = None if lower is None else by_label[lower][0]
                        pair = (u, None) if l is None else tuple(sorted((u, l)))
                        relation_votes.setdefault(pair, set()).add((u, l))
                # 명시적 안정 관측 두 물품에 대한 관계 없음도 보존. 다른 시점과 충돌하면 미확정.
                labels = sorted(visible_labels & by_label.keys())
                for i, a in enumerate(labels):
                    for b in labels[i+1:]:
                        if not any({u, l} == {a, b} for u, l in view.relations):
                            pair = tuple(sorted((by_label[a][0], by_label[b][0])))
                            relation_votes.setdefault(pair, set()).add("clear")
            else:
                self.issues.add("relations_unverified")
        if unlabelled_cells:
            self.issues.add("unlabelled_foreground")
        for cell, votes in cell_votes.items():
            self.cells[cell] = next(iter(votes)) if len(votes) == 1 else "unknown"
            if len(votes) > 1:
                self.issues.add("cell_observation_conflict")
        for pair, votes in relation_votes.items():
            self.relations[pair] = next(iter(votes)) if len(votes) == 1 else "uncertain"
        if any(v == "uncertain" for v in self.relations.values()):
            self.issues.add("relation_conflict")
        for track in self.tracks.values():
            acceptable = [(view_id, s) for view_id, s in track.samples if s.stable and s.normal is not None]
            if not acceptable:
                track.selection_reason = "기존 표면·정지 프레임 안정 기준을 만족한 윗면 없음"
                continue
            # 한 시점의 실제 윗면 자료 하나를 선택. 평균 법선/합친 평면을 만들지 않는다.
            selected = max(acceptable, key=lambda entry: (entry[1].depth_fraction, -entry[1].rms_mm, entry[1].observed_at))
            track.representative = selected
            _, rep = selected
            consistent = [(v, s) for v, s in acceptable if self.same_face(rep, s)]
            track.face_conflict = len(consistent) != len(acceptable)
            track.selection_reason = "안정 윗면 중 유효 깊이 비율 우선, RMS 오차 우선, 동률이면 원 촬영 시각 우선"
            if track.face_conflict:
                track.selection_reason += "; 다른 면/불일치 자료는 분리 보존"
            if len({v for v, _ in consistent}) < 2:
                self.issues.add(f"object_needs_other_view:{track.track_id}")

        self._refresh_key = refresh_key

    def same_face(self, first, second):
        p = self.policy
        return (float(first.normal @ second.normal) >= math.cos(math.radians(p.same_face_angle_deg))
                and abs((second.plane_center-first.plane_center) @ first.normal) <= p.same_face_plane_mm
                and bool(first.stage_cells & second.stage_cells))

    def signature(self):
        # 반복 표본/포인트 수 증가는 정보 증가가 아니다.
        surface_cells = 0
        for track in self.tracks.values():
            if track.representative is not None:
                rep = track.representative[1]
                cells = set()
                for _, s in track.samples:
                    if s.stable and s.normal is not None and self.same_face(rep, s):
                        cells.update(s.stage_cells)
                surface_cells += len(cells)
        return (sum(s != "unknown" for s in self.cells.values()), surface_cells, len(self.relations))

    def add(self, view, now):
        if self.invalidated:
            raise SceneChanged(self.invalid_reason)
        if any(v.observation_id == view.observation_id for v in self.views):
            raise ValueError("관측 ID 중복")
        if not observation_fresh(view.frames,now,self.policy.max_age_s,reference=self.age_reference):
            raise ValueError("새 관측에 미래/오래된 프레임이 포함됐습니다.")
        self.refresh(now)
        before = self.signature()
        # 검증된 빈 상판이 기존 물체 자리를 드러낸 경우만 자동 변화 감지한다.
        # 가림에 따라 바뀐 표면 중심/높이만으로 이동을 확정하지 않는다.
        removed = [i for i, state in view.cells.items()
                   if state == "empty" and self.cells.get(i) == "observed"
                   and self.heights.get(i, 0.) - view.heights_mm.get(i, 0.) > self.policy.scene_change_height_mm]
        def removed_object(track):
            if track.representative is None:
                return False
            # 경계 셀에는 바닥도 보일 수 있다. 과거 실제 물체로 확인된 셀만 비교한다.
            footprint = {i for i in track.representative[1].stage_cells
                         if self.cells.get(i) == "observed" and self.heights.get(i, 0.) > self.policy.scene_change_height_mm}
            return (len(footprint) >= self.policy.scene_change_cells and
                    len(set(removed) & footprint) / len(footprint) >= self.policy.scene_change_fraction)
        removal_confirmed = any(removed_object(t) for t in self.tracks.values())
        if len(removed) >= self.policy.scene_change_cells and removal_confirmed:
            self.views.append(view)
            self.invalidate("실측 물체 영역이 빈 상판으로 바뀜: 이전 관측 이력 무효화")
            raise SceneChanged(self.invalid_reason)
        old_relations = dict(self.relations)
        self.views.append(view)
        self.refresh(now)
        after = self.signature()
        gain = sum(max(0, b-a) for a, b in zip(before, after)) / len(self.cells)
        self.gains.append(gain)
        low_gain = len(self.active_views) > 1 and gain <= self.policy.small_gain_fraction
        self.low_gain_updates = self.low_gain_updates + 1 if low_gain else 0
        # 첫 기준은 안정 갱신 횟수에 포함하지 않는다.
        stable = (len(self.active_views) > 1 and gain <= self.policy.small_gain_fraction
                  and old_relations == self.relations and not self.scene_issues())
        self.stable_updates = self.stable_updates + 1 if stable else 0
        self.previous_signature, self.previous_relations = after, dict(self.relations)
        return gain

    def context(self, track):
        occupied = set().union(*(s.stage_cells for _, s in track.samples))
        nx, ny = self.stage.shape
        neighbors = set()
        for cell in occupied:
            x, y = divmod(cell, ny)
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    if 0 <= x+dx < nx and 0 <= y+dy < ny:
                        neighbors.add((x+dx)*ny+y+dy)
        neighbors -= occupied
        return {"ring_width_mm": self.stage.grid_mm,
                "states": {s: sum(self.cells[i] == s for i in neighbors) for s in ("empty", "observed", "unknown")},
                "meaning": "observed surface neighborhood only; not 3D gripper clearance"}

    def readiness(self, now, *, require_stability=True):
        old_active = tuple(v.observation_id for v in self.active_views)
        self.refresh(now)
        if old_active != tuple(v.observation_id for v in self.active_views):
            self.stable_updates = 0
            self.low_gain_updates = 0
        coverage = sum(s != "unknown" for s in self.cells.values()) / len(self.cells)
        item_ok = all(t.representative is not None and not t.ambiguous and not t.face_conflict
                      and t.representative[1].depth_fraction >= self.policy.min_item_coverage
                      for t in self.tracks.values())
        empty_confirmed = bool(self.active_views) and all(s == "empty" for s in self.cells.values())
        distinct = []
        for view in self.active_views:
            pose = view.camera_poses[-1]
            if all(different(pose, old, self.policy.duplicate_position_mm, self.policy.duplicate_rotation_deg)
                   for old in distinct):
                distinct.append(pose)
        enough = len(distinct) >= 1 + self.policy.min_additional_views
        # 전체 개요 스캔의 완료는 모든 물품의 최종 파지 표면 완성을 뜻하지 않는다.
        # 표면 기준은 아래 진단과 기존 물품별 파지 판단에 남기며 완화하지 않는다.
        fulfilled = (enough and coverage >= self.policy.min_stage_coverage
                     and (bool(self.tracks) or empty_confirmed) and not self.scene_issues()
                     and (not require_stability or self.stable_updates >= self.policy.stable_updates))
        return fulfilled, {"coverage": coverage, "distinct_live_views": len(distinct),
                           "overview_history_retained": self.policy.retain_overview_history,
                           "recent_grasp_views": sum(observation_fresh(v.frames,now,self.policy.max_age_s,
                                                                       reference=self.age_reference) for v in self.active_views),
                           "stable_updates": self.stable_updates, "low_gain_updates": self.low_gain_updates, "item_information_sufficient": item_ok,
                           "empty_confirmed": empty_confirmed, "issues": sorted(self.issues),
                           "scene_blockers": sorted(self.scene_issues()),
                           "unknown_cells": sum(state=="unknown" for state in self.cells.values()),
                           "item_surface_status": {key: {"label": t.label,
                               "surface_sufficient": bool(t.representative is not None and not t.ambiguous
                                   and not t.face_conflict and t.representative[1].depth_fraction >= self.policy.min_item_coverage),
                               "reason": t.selection_reason,
                               "last_seen_at": max(s.observed_at for _,s in t.samples)}
                               for key,t in self.tracks.items()},
                           "physical_boundary_confirmed": self.stage.physical_boundary_confirmed}


def rank_candidates(scene, candidates, current, now, evaluator, attempted=(), *, offline=True, stop_requested=None, geometric_only=False, gripper_blocking=True):
    """후보 비교만 수행한다. 이동 허가는 visit의 실제 자세·경로 재검사에서 결정한다.

    예상 이득은 기하 규칙 점수이며 성공 확률이나 실측 품질이 아니다.
    검사 계산 중 흐른 시간으로 후보를 버리지 않으며 촬영 시각은 변경하지 않는다.
    """
    p = scene.policy
    scene.refresh(now)
    rejected, ranked = [], []
    if current.phase != "observing":
        return (), ({"reason": "current_phase_not_observing"},)
    rigid(current.camera_pose)
    if len(current.joints) != 6 or not np.isfinite(current.joints).all():
        raise ValueError("현재 관절 6개가 필요합니다.")
    prior = [v.camera_poses[-1] for v in scene.views] + list(attempted)
    unique = []
    for c in candidates:
        if stop_requested is not None and stop_requested():
            break
        if not c.source:
            rejected.append({"candidate": c.candidate_id, "reason": "candidate_source_missing"})
            continue
        rigid(c.camera_pose)
        if any(not different(c.camera_pose, pose, p.duplicate_position_mm, p.duplicate_rotation_deg)
               for pose in prior + unique + [current.camera_pose]):
            rejected.append({"candidate": c.candidate_id, "reason": "duplicate_view"})
            continue
        # 시작/목표/경유 경로와 검사 항목을 대조한다. 순위 계산은 이동 허가가 아니다.
        evidence = None if geometric_only else evaluator(c, current, now)
        if not geometric_only and (not evidence.matches(current, c) or (evidence.offline_only and not offline)):
            rejected.append({"candidate": c.candidate_id, "reason": evidence.reason or "motion_checks_unverified"})
            continue
        uv, _, visible = project(scene.stage.grid, c.camera_pose, c.intrinsics)
        if not visible.any():
            rejected.append({"candidate":c.candidate_id,"reason":"stage_not_visible"})
            continue
        occlusion = None
        if c.gripper_mask is not None:
            mask = np.asarray(c.gripper_mask, bool)
            if mask.shape != (c.intrinsics.height, c.intrinsics.width):
                raise ValueError("후보 그리퍼 마스크 크기 불일치")
            blocked = np.zeros(len(visible), bool)
            blocked[visible] = mask[uv[visible, 1], uv[visible, 0]]
            occlusion = float(blocked.sum() / max(1, visible.sum()))
            # 현재 실제 관측 물품 표면도 관심 영역으로 투영한다. 바닥 픽셀만으로 가림을 평가하지 않는다.
            interest = [t.samples[-1][1].points[::max(1, len(t.samples[-1][1].points)//128)]
                        for t in scene.tracks.values() if t.samples]
            if interest:
                from .occlusion import occlusion_fractions
                object_occlusion,_ = occlusion_fractions(c.camera_pose,c.intrinsics,mask,scene.stage.grid,interest)
                occlusion = max(occlusion,object_occlusion)
                if gripper_blocking and object_occlusion > p.max_object_gripper_occlusion:
                    rejected.append({"candidate":c.candidate_id,"reason":"gripper_object_occlusion",
                                     "fraction":object_occlusion,"verified":bool(c.gripper_source)})
                    continue
            visible &= ~blocked
            if gripper_blocking and occlusion > p.max_gripper_occlusion:
                rejected.append({"candidate": c.candidate_id, "reason": "gripper_occlusion", "fraction": occlusion})
                continue
        weights = np.array([1. if scene.cells[i] == "unknown" else .1 for i in range(len(visible))])
        # 현재 실측 표면의 부족한 면/경계 위치에만 추가 가중. 보이지 않은 뒤쪽 형상은 생성 안 함.
        for track in scene.tracks.values():
            if track.samples:
                for cell in track.samples[-1][1].stage_cells:
                    weights[cell] += 1. if track.representative is None or track.face_conflict else .25
        for pair, state in scene.relations.items():
            if state == "uncertain":
                for key in pair:
                    if key in scene.tracks:
                        for cell in scene.tracks[key].samples[-1][1].stage_cells:
                            weights[cell] += .5
        dirs = scene.stage.grid - c.camera_pose[:3, 3]
        dirs /= np.linalg.norm(dirs, axis=1)[:, None]
        novelty = np.ones(len(visible))
        for view in scene.active_views:
            old = scene.stage.grid - view.camera_poses[-1][:3, 3]
            old /= np.linalg.norm(old, axis=1)[:, None]
            # 방향 차이의 대용 지표. 미관측 부분이 반드시 보인다고 가정하지 않는다.
            novelty = np.minimum(novelty, np.clip(1. - np.sum(dirs*old, axis=1), 0., 1.))
        expected = float(np.sum(weights * visible * (.2 + novelty)) / len(visible))
        cost_reason = "joint_route_cost"
        if c.target_joints is None:
            if not geometric_only:
                rejected.append({"candidate": c.candidate_id, "reason": "joint_cost_unavailable"})
                continue
            # 전체 후보의 IK를 풀지 않는 선별 단계. 관절 부담을 안다고 표시하지 않는다.
            from scipy.spatial.transform import Rotation
            span = max(1., float(np.linalg.norm(scene.stage.corners[2]-scene.stage.corners[0])))
            translation = float(np.linalg.norm(c.camera_pose[:3,3]-current.camera_pose[:3,3])) / span
            rotation = Rotation.from_matrix(current.camera_pose[:3,:3].T@c.camera_pose[:3,:3]).magnitude() / math.pi
            movement = translation + float(rotation)
            cost_reason = "camera_displacement_proxy_not_joint_cost"
        else:
            route = [np.asarray(current.joints, float), *(np.asarray(j, float) for j in c.via_joints),
                     np.asarray(c.target_joints, float)]
            if any(j.shape != (6,) or not np.isfinite(j).all() for j in route):
                raise ValueError("후보/경유 관절값 오류")
            movement = sum(float(np.max(np.abs(b-a))) for a, b in zip(route, route[1:])) / 180.
        penalty = (0. if occlusion is None else occlusion) + (p.unknown_gripper_penalty
                   if occlusion is None or not c.gripper_source else 0.)
        score = expected - p.movement_weight*movement - penalty
        ranked.append(Ranked(c, score, expected, movement, occlusion, evidence,
                             ("geometric_expected_gain_not_probability", cost_reason, "gripper_unverified"
                              if occlusion is None or not c.gripper_source else "gripper_mask_used")))
        unique.append(c.camera_pose)
    return tuple(sorted(ranked, key=lambda r: (-r.score, r.candidate.candidate_id))), tuple(rejected)
