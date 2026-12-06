"""JSON+NPZ 원자료 보관/재생. pickle/DB/ROS를 사용하지 않는다."""
from dataclasses import asdict
import json
from pathlib import Path
import numpy as np
from .types import Candidate, Current, Detection, Feasibility, Frame, Intrinsics


def frame_dict(frame, arrays, prefix):
    def put(name, value):
        if value is None:
            return None
        key = f"{prefix}_{name}"
        arrays[key] = np.asarray(value)
        return key
    return {"frame_id": frame.frame_id, "captured_at": frame.captured_at,
            "capture_interval": frame.capture_interval, "pose_at": frame.pose_at,
            "flange_pose": frame.flange_pose, "intrinsics": asdict(frame.intrinsics),
            "stationary": frame.stationary, "exposure_sync_verified": frame.exposure_sync_verified, "timestamp_source": frame.timestamp_source, "depth_mm": put("depth", frame.depth_mm),
            "gripper_mask": put("gripper", frame.gripper_mask), "gripper_source": frame.gripper_source,
            "interpolated_mask": put("interpolated", frame.interpolated_mask), "rgb": put("rgb", frame.rgb),
            "raw_detections": [{"local_id":d.local_id,"label":d.label,"confidence":d.confidence,
                                "mask":put(f"raw_mask_{i}",d.mask)} for i,d in enumerate(frame.raw_detections)],
            "detection_decisions":frame.detection_decisions,"scan_settings":frame.scan_settings,
            "sensor_metadata":frame.sensor_metadata,
            "detections": [{"local_id": d.local_id, "label": d.label, "confidence": d.confidence,
                            "mask": put(f"mask_{i}", d.mask)} for i, d in enumerate(frame.detections)]}


def read_frame(data, arrays):
    def get(name):
        key = data.get(name)
        return None if key is None else arrays[key].copy()
    return Frame(data["frame_id"], data["captured_at"], tuple(data["capture_interval"]), data["pose_at"],
                 tuple(data["flange_pose"]), Intrinsics(**data["intrinsics"]), get("depth_mm"),
                 tuple(Detection(d["local_id"], d["label"], arrays[d["mask"]].copy(), d["confidence"])
                       for d in data["detections"]), data["stationary"], get("gripper_mask"),
                 data.get("gripper_source", ""), get("interpolated_mask"), get("rgb"), data.get("exposure_sync_verified", False),
                 data.get("timestamp_source", "unspecified"),
                 tuple(Detection(d["local_id"],d["label"],arrays[d["mask"]].copy(),d["confidence"])
                       for d in data.get("raw_detections",())),
                 tuple(tuple(d) for d in data.get("detection_decisions",())),data.get("scan_settings",{}),
                 data.get("sensor_metadata",{}))


class Writer:
    def __init__(self, directory):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=False)  # 사용자 원자료 덮어쓰기 금지

    def event(self, event):
        with (self.directory / "events.jsonl").open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(event, ensure_ascii=False, allow_nan=False)+"\n")

    def view(self, view):
        arrays = {}
        frames = [frame_dict(f, arrays, f"frame_{i}") for i, f in enumerate(view.frames)]
        for i, (camera, points, valid) in enumerate(zip(view.camera_poses, view.points_base, view.valid_depth)):
            arrays[f"camera_{i}"] = camera
            arrays[f"points_base_{i}"] = points
            arrays[f"valid_depth_{i}"] = valid
        data = {"schema": "lockerbot-stage-view-v1", "observation_id": view.observation_id,
                "candidate_id": view.candidate_id, "frames": frames, "settings": view.settings,
                "calibration_source": view.calibration_source, "issues": view.issues,
                "cells": view.cells, "heights_mm": view.heights_mm, "relations": view.relations,
                "relations_known": view.relations_known}
        # 외부 관측 ID를 파일 경로로 해석하지 않는다.
        stem = f"observation-{len(list(self.directory.glob('observation-*.json')))+1:03d}"
        np.savez_compressed(self.directory / (stem+".npz"), **arrays)
        (self.directory / (stem+".json")).write_text(json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2), encoding="utf-8")


class Replay:
    """원래 monotonic 시각으로 가상 재생한다. 현재 시각으로 덮어쓰지 않는다.

    이동/검사 표기는 재생 자료 선택용이며 실물 도달성을 증명하지 않는다.
    """
    offline = True

    def __init__(self, candidates, views, *, start=None, phase="observing"):
        self.views = views
        self.candidates = {c.candidate_id: c for c in candidates}
        self.position = candidates[0]
        stamps = [f.captured_at for records in views.values() for f in records]
        if not stamps:
            raise ValueError("재생할 촬영 자료가 없습니다.")
        self.now = min(stamps) if start is None else start
        self.phase = phase
        self.moves = []
        self.captures = []
        self.scene_change = ""

    def clock(self):
        return self.now

    def current(self):
        return Current(self.position.camera_pose, self.position.target_joints or (0.,)*6, self.now, self.phase)

    def evaluate(self, candidate, current, now):
        available = (candidate.candidate_id in self.views and
                     self.views[candidate.candidate_id][0].captured_at >= self.now)
        checks = {k: available for k in ("ik", "fk", "joint_limits", "continuity", "wrist", "swept_path", "exit_path", "tool_clearance")}
        return Feasibility(current.joints, now, checks, "offline replay only, not robot validation",
                           "" if available else "no_recorded_view", offline_only=True, candidate_id=candidate.candidate_id,
                           start_camera_pose=current.camera_pose.copy(), target_camera_pose=candidate.camera_pose.copy(),
                           target_joints=candidate.target_joints, via_joints=candidate.via_joints)

    def move(self, candidate, evidence, deadline):
        self.position = candidate
        self.moves.append(candidate.candidate_id)

    def capture(self, candidate, timeout):
        frames = self.views[candidate.candidate_id]
        if frames[0].captured_at < self.now:
            raise ValueError("선택한 기록 시점이 재생 현재 시각보다 오래됐습니다.")
        self.now = max(self.now, frames[-1].captured_at)
        self.captures.append(candidate.candidate_id)
        return frames

    def changed(self):
        return self.scene_change


def summary(result, now):
    scene = result.scene
    _, metrics = scene.readiness(now)
    return {"status": result.status.value, "reason": result.reason,
            "visits_including_baseline": result.visits, "additional_visits": max(0, result.visits-1),
            "baseline_visits": min(1,result.visits),
            "capture_attempts": sum(e["event"] == "capture_attempt" for e in result.events),
            "failed_capture_attempts": sum(e["event"] == "capture_error" for e in result.events),
            "elapsed_seconds": result.events[-1].get("elapsed_seconds"),
            "raw_views": len(scene.views), "live_valid_views": result.valid_views,
            "metrics": metrics, "requires_pregrasp_recheck": result.requires_pregrasp_recheck,
            "operating_area_source": scene.stage.source,
            "path_reference_mm": scene.stage.observation_center.tolist(),
            "geometric_center_mm": scene.stage.geometric_center.tolist(),
            "physical_boundary_confirmed": scene.stage.physical_boundary_confirmed,
            "representatives": [{"track_id": t.track_id, "label": t.label,
                                  "ambiguous_identity": t.ambiguous, "face_conflict": t.face_conflict,
                                  "observation_id": None if t.representative is None else t.representative[0],
                                  "frame_id": None if t.representative is None else t.representative[1].frame_id,
                                  "captured_at": None if t.representative is None else t.representative[1].observed_at,
                                  "age_seconds": None if t.representative is None else now-t.representative[1].observed_at,
                                  "normal_base": None if t.representative is None else t.representative[1].normal.tolist(),
                                  "depth_fraction": None if t.representative is None else t.representative[1].depth_fraction,
                                  "rms_mm": None if t.representative is None else t.representative[1].rms_mm,
                                  "inclination_deg": None if t.representative is None else float(np.degrees(np.arccos(np.clip(t.representative[1].normal@scene.stage.basis[:,2],-1.,1.)))),
                                  "surrounding_observation": scene.context(t),
                                  "reason": t.selection_reason} for t in scene.tracks.values()]}
