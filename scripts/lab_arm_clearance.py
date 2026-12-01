"""Offline M0609 + RG2 height check for joint-space moves (no ROS, no controller calls).

Forward kinematics use the nominal URDF of m0609_rg2_bringup and the grip TCP offset measured
from one taught joints/TCP pair (home_v3.json). BASE z=0 is the tabletop of the modeled cell.
The controller interpolates MoveJ linearly in joint space, so sampled joint vectors between the
start and target approximate where the arm and gripper sweep.
"""

import numpy as np

TABLE_CLEARANCE_MM = 60.
TCP_FROM_TOOL0_MM = (249.3, -2.6, -1.1)  # in the URDF tool0 frame
# (xyz m, rpy rad) of joint_1..joint_6 and the fixed link_6 -> tool0 transform
_CHAIN = (
    ((0., 0., 0.1345), (0., 0., 0.)),
    ((0., 0.0062, 0.), (0., -1.571, -1.571)),
    ((0.411, 0., 0.), (0., 0., 1.571)),
    ((0., -0.368, 0.), (1.571, 0., 0.)),
    ((0., 0., 0.), (-1.571, 0., 0.)),
    ((0., -0.121, 0.), (1.571, 0., 0.)),
)
_TOOL0 = ((0., 0., 0.), (3.1415926535, -1.570796327, 0.))


def _transform(xyz, rpy):
    roll, pitch, yaw = rpy
    rx = np.array([[1, 0, 0], [0, np.cos(roll), -np.sin(roll)], [0, np.sin(roll), np.cos(roll)]])
    ry = np.array([[np.cos(pitch), 0, np.sin(pitch)], [0, 1, 0], [-np.sin(pitch), 0, np.cos(pitch)]])
    rz = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
    matrix = np.eye(4)
    matrix[:3, :3] = rz @ ry @ rx
    matrix[:3, 3] = xyz
    return matrix


def arm_points(joints_deg):
    """BASE mm positions of the elbow, wrist, flange, gripper middle and grip TCP."""
    pose = np.eye(4)
    frames = []
    for index, (xyz, rpy) in enumerate(_CHAIN):
        pose = pose @ _transform(xyz, rpy)
        angle = np.radians(float(joints_deg[index]))
        rotation = np.eye(4)
        rotation[:2, :2] = [[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]]
        pose = pose @ rotation
        frames.append(pose.copy())
    tool0 = frames[-1] @ _transform(*_TOOL0)
    tcp = tool0[:3, 3] + tool0[:3, :3] @ (np.array(TCP_FROM_TOOL0_MM) / 1000.)
    middle = (tool0[:3, 3] + tcp) / 2.
    return {
        "elbow": frames[2][:3, 3] * 1000., "wrist": frames[4][:3, 3] * 1000.,
        "flange": tool0[:3, 3] * 1000., "gripper": middle * 1000., "tcp": tcp * 1000.,
    }


def path_problem(start, target, *, minimum_z=TABLE_CLEARANCE_MM, samples=48):
    """Return a Korean message if the linear joint sweep drops below minimum_z, else None."""
    start, target = np.asarray(start, float), np.asarray(target, float)
    lowest = (np.inf, "", 0.)
    for step in range(samples + 1):
        fraction = step / samples
        for name, point in arm_points(start + (target - start) * fraction).items():
            if point[2] < lowest[0]:
                lowest = (float(point[2]), name, fraction)
    if lowest[0] < minimum_z:
        names = {"elbow": "팔꿈치", "wrist": "손목", "flange": "플랜지", "gripper": "그리퍼 몸체", "tcp": "손끝"}
        return (f"관절 이동 중 {names[lowest[1]]}이 테이블 위 {lowest[0]:.0f} mm까지 내려갑니다"
                f"(이동 {lowest[2] * 100:.0f}% 지점, 기준 {minimum_z:.0f} mm)")
    return None
