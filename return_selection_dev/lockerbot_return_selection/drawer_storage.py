"""Drawer interior geometry and an adapter to existing STORE_ITEM placement slots.

No motion or DB writes. A floor anchor is independent of a handle grasp.
Supports a confirmed centered, vertical grasp. Drawer axes are parallel to BASE:
outward +X, lateral +Y, up +Z.
Depth into the open drawer therefore subtracts BASE X.
"""
from dataclasses import dataclass
import math

from .drawer_recording import vector
from .perception import Pose
from .selection import require_time, require_text
from .store_planning import PlacementSlot
from .teaching_conversion import teaching_entry_from_dsr


@dataclass(frozen=True)
class DrawerPlacement:
    level: int
    location_id: str
    base_frame: str | None
    tcp_name: str
    floor_anchor_m: tuple | None
    local_item_bottom_m: tuple
    place_tcp_base_m: tuple | None
    approach_tcp_base_m: tuple | None
    orientation_xyzw: tuple
    required_transfer_clearance_m: float | None
    allowed_depth_center_m: tuple
    allowed_lateral_center_m: tuple
    blockers: tuple[str, ...]

    @property
    def geometry_ready(self):
        return not self.blockers


def _positive(value, name, *, zero=False):
    if type(value) not in (int, float) or not math.isfinite(value) or (value < 0 if zero else value <= 0):
        raise ValueError(f'{name}: 유효한 양수 값이 필요합니다.')
    return value / 1000


def plan_drawer_placement(config, *, level, item, depth_mm=None, lateral_mm=0.):
    if type(level) is not int or level not in (1, 2):
        raise ValueError('서랍 층은 1 또는 2입니다.')
    if config.get('schema_version') != 1 or type(config['schema_version']) is not int:
        raise ValueError('schema_version은 1이어야 합니다.')
    if config.get('command_extension_mm') != 155 or config.get('recorded_command_extension_mm') != 155:
        raise ValueError('서랍은 원본 ±155mm 명령을 사용하세요. 과거 160mm 설정은 다시 사용하지 않습니다.')
    drawer = config['drawers'][str(level)]
    dimensions = config['items'][item]
    width = _positive(drawer['interior_width_mm'], 'drawer width')
    depth = _positive(drawer['interior_depth_mm'], 'drawer depth')
    height = _positive(drawer['interior_height_mm'], 'drawer height')
    margin = _positive(drawer['edge_margin_mm'], 'edge margin', zero=True)
    uncertainty = _positive(drawer['position_uncertainty_mm'], 'position uncertainty', zero=True)
    tool = config['tool']
    item_width = _positive(dimensions['width_mm'], 'item width')
    item_depth = _positive(dimensions['depth_mm'], 'item depth')
    item_height = _positive(dimensions['height_mm'], 'item height')
    tool_width = _positive(tool['width_along_drawer_width_mm'], 'tool width')
    tool_depth = _positive(tool['depth_along_drawer_depth_mm'], 'tool depth')
    lowest = _positive(tool['lowest_point_below_tcp_mm'], 'lowest below TCP', zero=True)
    gap = _positive(config['release_gap_mm'], 'release gap', zero=True)
    rim_clearance = _positive(config['rim_clearance_mm'], 'rim clearance')
    # Include both held object and fingers, plus independent localization margin.
    half_width = max(item_width, tool_width)/2 + margin + uncertainty
    half_depth = max(item_depth, tool_depth)/2 + margin + uncertainty
    depth_range = (half_depth, depth-half_depth)
    lateral_range = (-width/2+half_width, width/2-half_width)
    if depth_range[0] > depth_range[1] or lateral_range[0] > lateral_range[1]:
        raise ValueError('물품·개방 그리퍼와 위치 오차를 포함하면 서랍 안에 들어가지 않습니다.')
    if item_height + gap + uncertainty > height:
        raise ValueError('수납한 물품의 높이·놓기 여유가 서랍 내부 높이를 넘습니다.')
    selected_depth = depth/2 if depth_mm is None else vector([depth_mm], 1)[0]/1000
    lateral = vector([lateral_mm], 1)[0]/1000
    if not depth_range[0] <= selected_depth <= depth_range[1] or not lateral_range[0] <= lateral <= lateral_range[1]:
        raise ValueError('수납 중심이 물품·그리퍼의 벽 여유 범위를 벗어났습니다.')
    blockers = []
    if not config.get('base_frame'):
        blockers.append('base_frame')
    require_text(config['controller_tcp'], 'controller_tcp')
    checks = ((config.get('recording_tcp_confirmed'), 'recording_tcp_confirmed'),
              (config.get('model_fk_checked_against_controller'), 'model_fk_checked_against_controller'),
              (drawer.get('floor_anchor_confirmed'), f'drawers.{level}.floor_anchor_confirmed'),
              (drawer.get('top_access_confirmed'), f'drawers.{level}.top_access_confirmed'),
              (drawer.get('opening_profile_confirmed'), f'drawers.{level}.opening_profile_confirmed'),
              (tool.get('geometry_confirmed'), 'tool.geometry_confirmed'),
              (config['held_item'].get('centered_grasp_confirmed'), 'held_item.centered_grasp_confirmed'),
              (config['held_item'].get('item_label') == item, 'held_item.item_label'),
              (config['held_item'].get('confirmed'), 'held_item.confirmed'))
    blockers.extend(name for value, name in checks if value is not True)
    if drawer.get('floor_anchor_opening_command_mm') != config['command_extension_mm']:
        blockers.append(f'drawers.{level}.floor_anchor_opening_command_mm')
    anchor = drawer['open_front_floor_center_base_mm']
    if anchor is None:
        blockers.append(f'drawers.{level}.open_front_floor_center_base_mm')
    else:
        anchor = tuple(v/1000 for v in vector(anchor, 3))
    above = config['held_item']['tcp_above_item_bottom_mm']
    if above is None:
        blockers.append('held_item.tcp_above_item_bottom_mm')
    else:
        above = _positive(above, 'TCP above item bottom', zero=True)
        if above + gap - lowest < margin:
            raise ValueError('놓기 자세에서 그리퍼가 서랍 바닥과 간섭합니다.')
    place, approach, clearance = None, None, None
    if anchor is not None and above is not None:
        # The stored slot is a TCP pose. Never add 250mm to a BASE object point.
        place = (anchor[0]-selected_depth, anchor[1]+lateral, anchor[2]+above+gap)
        approach_z = anchor[2]+height+rim_clearance+max(above, lowest)
        approach = (*place[:2], max(place[2], approach_z))
        clearance = approach[2]-place[2]
    orientation = teaching_entry_from_dsr([0, 0, 0, -90, 180, 0], space='task',
        mode='absolute', reference='base')['orientation']  # jaw X along BASE Y, tool Z down
    return DrawerPlacement(level, f'drawer:main:level:{level}', config.get('base_frame'), config['controller_tcp'], anchor,
        (-selected_depth, lateral, gap), place, approach, tuple(orientation), clearance,
        depth_range, lateral_range, tuple(blockers))


def placement_slot(plan, *, slot_id, frame_id, now, valid_until, verified_empty,
                   open_drawer_locations, transfer_clearance_m, controller_tcp_name):
    """Connect a validated geometry result to the existing ItemTransferExecutor.

    Empty evidence and open state must come from the live integrator. This does
    not enable execution, certify an IK path or mark a storage result successful.
    """
    if not isinstance(plan, DrawerPlacement) or not plan.geometry_ready:
        raise ValueError('바닥·TCP·그리퍼·파지 높이 확인이 완료된 수납 계획이 필요합니다.')
    require_text(slot_id, 'slot_id'); require_text(frame_id, 'frame_id')
    if frame_id != plan.base_frame or controller_tcp_name != plan.tcp_name:
        raise ValueError('실제 BASE 프레임과 활성 TCP가 수납 계획과 다릅니다.')
    require_time(now, 'now'); require_time(valid_until, 'valid_until')
    if valid_until <= now or verified_empty is not True or plan.location_id not in open_drawer_locations:
        raise ValueError('열린 해당 층과 유효한 빈 공간 관측이 필요합니다.')
    if (type(transfer_clearance_m) not in (int, float) or not math.isfinite(transfer_clearance_m)
            or transfer_clearance_m < plan.required_transfer_clearance_m):
        raise ValueError('기존 ItemTransfer 정책의 clearance_m이 서랍 테두리 이탈 높이보다 작습니다.')
    pose = Pose(frame_id, now, plan.place_tcp_base_m, plan.orientation_xyzw)
    return PlacementSlot(slot_id, plan.location_id, pose, True, valid_until)


def held_tcp_height_mm(tcp_pose_mm_zyz, support_plane_base_z_mm, *, grip_detected, busy, at_pick_contact):
    """Read the hold datum immediately after gripping and BEFORE lifting.

    This numerical helper does not certify a centered grip or change settings.
    The support plane is the source object's bottom plane, not its top/depth.
    """
    from .doosan_driver import rotation_from_zyz
    pose = vector(tcp_pose_mm_zyz, 6)
    support, = vector([support_plane_base_z_mm], 1)
    if grip_detected is not True or busy is not False or at_pick_contact is not True:
        raise ValueError('들기 전 접촉 자세에서 Busy=0, Grip=1 피드백이 필요합니다.')
    if rotation_from_zyz(pose[3:])[2][2] > -math.cos(math.radians(5)):
        raise ValueError('확인한 수직 파지 자세가 필요합니다.')
    height = pose[2]-support
    if not 0 <= height <= 110:
        raise ValueError('TCP와 물품 바닥의 높이 기준을 확인하세요.')
    return height
