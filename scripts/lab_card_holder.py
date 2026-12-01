"""Taught card-holder poses (teaching pendant): insert a card into the owner's holder, and the matching pick poses.

The values come from ``return_selection_dev/config/card_holder_poses.yaml`` exactly as the operator measured them.
Nothing here estimates a pose: a user without all required poses simply cannot use the holder.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

DEFAULT_PATH = Path(__file__).resolve().parents[1] / "return_selection_dev/config/card_holder_poses.yaml"
USER_BY_NAME = {"유지환": "jihwan", "소호진": "hojin", "이소은": "soeun", "강승묵": "seungmuk"}
MIN_APPROACH_MM = 15.  # pre-place must be at least this far above the place pose
MAX_LATERAL_MM = 6.  # ... and nearly straight above it
MAX_TILT_DEG = 3.  # ... with the same gripper orientation
JOINT_LIMIT_DEG = (360., 360., 150., 360., 360., 360.)


class CardHolderError(RuntimeError):
    """The taught card-holder file is missing or not usable."""


@dataclass(frozen=True)
class Pose:
    posx: tuple  # grip TCP in BASE [X, Y, Z, A, B, C] mm / deg (ZYZ)
    posj: tuple  # joints [J1..J6] deg
    gripper_state: str


@dataclass(frozen=True)
class CardSlot:
    user: str
    name: str  # the operator's name for the holder, e.g. 유지환
    pre_place: Pose
    place: Pose
    pre_pick: Pose
    pick: Pose


@dataclass(frozen=True)
class CardHolder:
    view: Pose
    slots: dict

    def slot(self, user):
        if user not in self.slots:
            raise CardHolderError(f"{user} 의 카드 꽂이 자세가 교시 파일에 없습니다. 교시된 사용자: {sorted(self.slots)}")
        return self.slots[user]


def _pose(entry, where):
    try:
        posx = tuple(float(v) for v in entry["posx"])
        posj = tuple(float(v) for v in entry["posj"])
        state = str(entry.get("gripper_state", "unspecified"))
    except (KeyError, TypeError, ValueError) as error:
        raise CardHolderError(f"{where}: posx/posj 값을 읽을 수 없습니다 ({error}).") from error
    if len(posx) != 6 or len(posj) != 6 or not all(math.isfinite(v) for v in (*posx, *posj)):
        raise CardHolderError(f"{where}: posx·posj 는 유한한 숫자 6개씩이어야 합니다.")
    if any(abs(j) > limit for j, limit in zip(posj, JOINT_LIMIT_DEG)):
        raise CardHolderError(f"{where}: 관절각이 M0609 범위를 벗어났습니다.")
    return Pose(posx, posj, state)


def load_card_holder(path=DEFAULT_PATH):
    path = Path(path)
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as error:
        raise CardHolderError(f"카드 꽂이 교시 파일을 읽을 수 없습니다: {path} ({error})") from error
    if (not isinstance(data, dict) or data.get("source") != "user_taught" or data.get("reference_frame") != "BASE"
            or data.get("tcp_name") != "grip" or data.get("posx_orientation_convention") != "ZYZ"):
        raise CardHolderError(f"{path}: 사용자가 교시한 BASE 기준 grip TCP(ZYZ) 파일이 아닙니다.")
    poses = data.get("poses") or {}
    view = _pose(poses.get("card_holder_view", {}), "card_holder_view")
    slots = {}
    for name, user in USER_BY_NAME.items():
        parts = {}
        for key in ("card_pre_place", "card_place", "card_pre_pick", "card_pick"):
            entry = (poses.get(key) or {}).get(name)
            if entry is None:
                break
            parts[key] = _pose(entry, f"{key}/{name}")
        else:
            above, place = np.array(parts["card_pre_place"].posx), np.array(parts["card_place"].posx)
            tilt = math.degrees((Rotation.from_euler("ZYZ", above[3:], degrees=True).inv()
                                 * Rotation.from_euler("ZYZ", place[3:], degrees=True)).magnitude())
            if (above[2] - place[2] < MIN_APPROACH_MM or math.hypot(*(above[:2] - place[:2])) > MAX_LATERAL_MM
                    or tilt > MAX_TILT_DEG):
                raise CardHolderError(f"{name}: 카드 놓기 전 상공 자세가 놓기 자세의 바로 위가 아닙니다"
                                      f"(높이차 {above[2] - place[2]:.1f} mm, 옆 {math.hypot(*(above[:2] - place[:2])):.1f} mm, 자세차 {tilt:.1f}°).")
            slots[user] = CardSlot(user, name, parts["card_pre_place"], parts["card_place"], parts["card_pre_pick"], parts["card_pick"])
    if not slots:
        raise CardHolderError(f"{path}: 사용할 수 있는 카드 꽂이 자세가 하나도 없습니다.")
    return CardHolder(view, slots)
