"""Generate classroom demo poses from the modeled cell and taught drawer handle."""

import numpy as np
from scipy.spatial.transform import Rotation


TABLE_CENTER = (325., 0., 0.)
TABLE_PICK_CORNERS = ((195., -125., 0.), (535., 125., 0.))
REFERENCE_UPPER_GRIP = (43., -461.7, 69.9)
VIRTUAL_UPPER_HANDLE = (17., -475., 94.)
DRAWER_STROKE_MM = 155.


def camera_centered_pose(center, card_view, current_tcp, flange, calibration, distance):
    """Translate the tool so its camera ray meets center at the taught card angle."""
    flange_rotation = Rotation.from_euler("ZYZ", flange[3:], degrees=True)
    grip_rotation = Rotation.from_euler("ZYZ", current_tcp[3:], degrees=True)
    card_rotation = Rotation.from_euler("ZYZ", card_view[3:], degrees=True)
    flange_to_grip = flange_rotation.inv().apply(np.subtract(current_tcp[:3], flange[:3]))
    target_flange_rotation = card_rotation * (flange_rotation.inv() * grip_rotation).inv()
    optical = target_flange_rotation.apply(calibration[:3, 2])
    if optical[2] >= -0.2:
        raise ValueError("카드 관측 자세에서 카메라가 테이블 쪽을 보지 않습니다.")
    camera_from_grip = target_flange_rotation.apply(calibration[:3, 3] - flange_to_grip)
    target = np.asarray(center) - distance * optical - camera_from_grip
    if not np.isfinite(target).all() or target[2] < center[2] + 75.:
        raise ValueError("테이블 관측 목표의 높이 여유가 부족합니다.")
    return [*target.tolist(), *card_view[3:]]


def shifted_card_view(card_view, current_tcp, flange, calibration, *, dx_mm, tilt_deg):
    """Card-view pose with the camera moved dx_mm along BASE +X and its axis tilted toward vertical.

    The camera origin (flange + hand-eye) is rotated about BASE +Y by tilt_deg and then translated,
    so only the viewing angle and X position change; the hand-eye and grip TCP offsets are kept.
    """
    flange_rotation = Rotation.from_euler("ZYZ", flange[3:], degrees=True)
    grip_rotation = Rotation.from_euler("ZYZ", current_tcp[3:], degrees=True)
    flange_to_grip = flange_rotation.inv().apply(np.subtract(current_tcp[:3], flange[:3]))
    grip_in_flange = flange_rotation.inv() * grip_rotation
    view_rotation = Rotation.from_euler("ZYZ", card_view[3:], degrees=True)

    def camera_from_grip(grip):
        return (grip * grip_in_flange.inv()).apply(calibration[:3, 3] - flange_to_grip)

    camera = np.asarray(card_view[:3]) + camera_from_grip(view_rotation)
    tilted = Rotation.from_euler("y", tilt_deg, degrees=True) * view_rotation
    target = camera + [dx_mm, 0., 0.] - camera_from_grip(tilted)
    if not np.isfinite(target).all():
        raise ValueError("카드 관측 자세를 계산하지 못했습니다.")
    return [*target.tolist(), *tilted.as_euler("ZYZ", degrees=True).tolist()]


def cabinet_positions(handle):
    """Approximate top/drop points from RViz dimensions, anchored at closed upper handle."""
    # The modeled handle center differs from the taught grip TCP. Align
    # live FK to the reference grip computed from the taught joint point.
    x, y, z = np.add(VIRTUAL_UPPER_HANDLE, np.subtract(handle[:3], REFERENCE_UPPER_GRIP)).tolist()
    # The RViz front-to-cabinet-center distance is 147 mm. Its top
    # surface is 66 mm above the handle. The real taught rail extends 155 mm.
    # A badge held by its short edge can hang below the TCP when the
    # wrist points down. Reserve the full badge length plus clearance.
    top = [x - 147., y, z + 66. + 100.]
    # Start near the exposed center, biased 25 mm toward the open side.
    # Release above the modeled rim, without entering the drawer cavity.
    drawer = [x - 147. + DRAWER_STROKE_MM + 25., y, z + 90.]
    return {
        "card_drop_above": {"tcp": [top[0], top[1], top[2] + 70., 0., 180., 0.]},
        "card_drop_release": {"tcp": [*top, 0., 180., 0.]},
        "drawer_center_above": {"tcp": [drawer[0], drawer[1], drawer[2] + 70., 0., 180., 0.], "level": 2},
        "drawer_center_place": {"tcp": [*drawer, 0., 180., 0.], "level": 2},
        "tray_pick_axis": {"tcp": [*TABLE_CENTER, 0., 180., 0.]},
        "tray_corner_a": {"tcp": [*TABLE_PICK_CORNERS[0], 0., 180., 0.]},
        "tray_corner_b": {"tcp": [*TABLE_PICK_CORNERS[1], 0., 180., 0.]},
    }
