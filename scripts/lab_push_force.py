"""External-force guard for the wall push (pure logic, no ROS; the robot side lives in lab_entry.LabMotion).

The Doosan controller estimates the force on the tool from its joint torque sensors (get_tool_force). Before a
push the force at rest is averaged as a baseline (tool weight, cable pull); while the tool moves, the change from
that baseline is compared with the limits. Contact with a light item is small; pressing the tool into the drawer
floor or walls is what must never happen (pushing the 2nd-level drawer down hard breaks it), so a push is
stopped as soon as the change in force passes a limit on two consecutive readings.
"""

from __future__ import annotations

import math
import statistics

PUSH_FORCE_LIMIT_N = 10.  # sideways (horizontal) force change that stops the push
DOWN_FORCE_RATIO = 0.7  # the vertical limit is this fraction of the sideways one (pressing into the floor is worse)
CONTACT_N = 2.  # a sideways change this large means the tool really touched something
BASELINE_NOISE_LIMIT_N = 3.  # at rest the readings must agree within this, else the sensor is not trusted
BASELINE_SAMPLES = 8
DEBOUNCE_READINGS = 2


class PushForceExceeded(RuntimeError):
    """The external force on the tool passed the limit; the move was stopped."""


class MoveStoppedShort(RuntimeError):
    """The robot stopped by itself before the target (the controller's own contact stop), without our force limit
    being reached. During a descent onto something this means it touched the surface."""


class SlideRecovered(RuntimeError):
    """A drag failed, but the arm reached the drawer safe pose and the gripper was reset."""


class ForceMonitor:
    def __init__(self, limit_n=PUSH_FORCE_LIMIT_N, *, down_ratio=DOWN_FORCE_RATIO, debounce=DEBOUNCE_READINGS):
        if not (limit_n > 0 and math.isfinite(limit_n)):
            raise ValueError("외력 한계는 0보다 큰 값이어야 합니다.")
        self.limit_xy = float(limit_n)
        self.limit_z = float(limit_n) * down_ratio
        self.debounce = debounce
        self.baseline = None
        self.streak = 0
        self.peak_xy = 0.
        self.peak_z = 0.

    def calibrate(self, samples):
        """Baseline = per-axis median of readings taken while the tool is still."""
        rows = [[float(v) for v in sample[:3]] for sample in samples]
        if len(rows) < 3 or any(not math.isfinite(v) for row in rows for v in row):
            raise ValueError("정지 상태 외력 값을 충분히 읽지 못했습니다.")
        spread = max(max(col) - min(col) for col in zip(*rows))
        if spread > BASELINE_NOISE_LIMIT_N:
            raise ValueError(f"정지 상태 외력 값이 불안정합니다(흔들림 {spread:.1f} N > {BASELINE_NOISE_LIMIT_N:g} N).")
        self.baseline = [statistics.median(col) for col in zip(*rows)]
        self.streak = 0

    def update(self, force):
        """Feed one reading; returns a reason string when the push must stop, else None."""
        if self.baseline is None:
            raise RuntimeError("외력 기준값이 없습니다.")
        values = [float(v) for v in force[:3]]
        if any(not math.isfinite(v) for v in values):
            return "외력 값을 읽지 못했습니다"
        delta = [v - b for v, b in zip(values, self.baseline)]
        horizontal, vertical = math.hypot(delta[0], delta[1]), abs(delta[2])
        self.peak_xy, self.peak_z = max(self.peak_xy, horizontal), max(self.peak_z, vertical)
        over = horizontal > self.limit_xy or vertical > self.limit_z
        self.streak = self.streak + 1 if over else 0
        if self.streak >= self.debounce:
            return (f"외력 한계 초과: 수평 {horizontal:.1f} N(한계 {self.limit_xy:g}), "
                    f"수직 {vertical:.1f} N(한계 {self.limit_z:g})")
        return None

    @property
    def touched(self):
        return self.peak_xy >= CONTACT_N
