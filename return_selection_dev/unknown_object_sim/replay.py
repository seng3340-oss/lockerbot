"""Map the checked scan and placement poses to a continuous display timeline."""

from bisect import bisect_right
from dataclasses import dataclass

import numpy as np

from .orbit import SCAN_WIDTH_M


CAPTURE_NAMES = {"overview": "Tray overview", "orbit": "Arc scan", "extra": "Additional view"}
MOTION_NAMES = {
    "transit_to_pregrasp": "Move to pre-grasp",
    "approach_down": "Approach the object",
    "lift": "Lift",
    "transfer": "Carry to storage zone",
    "lower": "Lower to storage zone",
    "release_retreat": "Retract",
}


@dataclass(frozen=True)
class Step:
    time: float
    joints_deg: np.ndarray
    width_m: float
    label: str
    object_state: str = "tray"
    frame: object | None = None


def build_timeline(frames, selected=None, placement=None):
    if not frames:
        return []
    steps = [Step(0.0, frames[0].q_true_deg, SCAN_WIDTH_M, CAPTURE_NAMES[frames[0].kind], frame=frames[0])]

    def append(q, width, label, *, duration=None, state="tray", frame=None):
        previous = steps[-1]
        if duration is None:
            duration = max(0.04, float(np.max(np.abs(q - previous.joints_deg))) / 35.0)
        steps.append(Step(previous.time + duration, q, width, label, state, frame))

    append(steps[0].joints_deg, SCAN_WIDTH_M, steps[0].label, duration=1.3)
    for previous, frame in zip(frames, frames[1:]):
        duration = max(0.04, frame.t - previous.t) if previous.kind == frame.kind == "orbit" else None
        append(frame.q_true_deg, SCAN_WIDTH_M, CAPTURE_NAMES[frame.kind], duration=duration, frame=frame)
        if frame.kind == "extra":
            append(frame.q_true_deg, SCAN_WIDTH_M, "Additional view captured", duration=0.5)

    append(steps[-1].joints_deg, SCAN_WIDTH_M, "Scan result", duration=1.2)
    if selected is None or placement is None or not placement.success:
        return steps

    for phase, path in placement.joint_paths.items():
        width = selected.open_width_m
        state = "tray"
        if phase == "lift":
            append(steps[-1].joints_deg, width, "Close RG2", duration=0.25)
            append(path[0], selected.grip_width_m, "Object grasped", duration=0.45, state="held")
        if phase in {"lift", "transfer", "lower"}:
            state, width = "held", selected.grip_width_m
        elif phase == "release_retreat":
            append(steps[-1].joints_deg, width, "Release object", duration=0.5, state="placed")
            state = "placed"
        for q in path:
            append(q, width, MOTION_NAMES[phase], state=state)
    return steps


def sample(steps, elapsed):
    """Interpolate joint angles and jaw opening and return the last reached step index."""
    index = max(0, bisect_right(steps, elapsed, key=lambda step: step.time) - 1)
    start = steps[index]
    if index == len(steps) - 1:
        return index, start.joints_deg, start.width_m
    end = steps[index + 1]
    weight = np.clip((elapsed - start.time) / (end.time - start.time), 0.0, 1.0)
    q = start.joints_deg + weight * (end.joints_deg - start.joints_deg)
    width = start.width_m + weight * (end.width_m - start.width_m)
    return index, q, float(width)
