"""Play the simulated M0609 scan, progressive TSDF, and checked placement in RViz."""

import argparse
import os
from pathlib import Path
import random
import subprocess
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image, PointCloud2, PointField
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from . import experiment, geometry, objects, robot
from .fusion import TsdfFusion
from .replay import build_timeline, sample


BASE = "lockerbot_replay_base"
TOPIC = "/lockerbot_replay"
CONFIG = Path(__file__).with_name("unknown_object_replay.rviz")
COLORS = {
    "main_table": (0.56, 0.61, 0.65, 1.0),
    "drawer_table": (0.51, 0.56, 0.60, 1.0),
    "cabinet": (0.35, 0.44, 0.55, 1.0),
    "drawer": (0.58, 0.66, 0.72, 1.0),
    "tray": (0.15, 0.50, 0.30, 1.0),
}


def marker(kind, group, index, color, size=(1., 1., 1.)):
    msg = Marker(header=Header(frame_id=BASE), ns=group, id=index, type=kind)
    msg.color.r, msg.color.g, msg.color.b, msg.color.a = color
    msg.scale.x, msg.scale.y, msg.scale.z = size
    msg.pose.orientation.w = 1.
    return msg


def put_pose(msg, transform):
    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, transform[:3, 3])
    quaternion = Rotation.from_matrix(transform[:3, :3]).as_quat()
    msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = map(float, quaternion)
    return msg


def mesh_marker(path, index, color, scale=1., materials=False):
    msg = marker(Marker.MESH_RESOURCE, "robot", index, color, (scale,) * 3)
    msg.mesh_resource = path.resolve().as_uri()
    msg.mesh_use_embedded_materials = materials
    return msg


def as_points(vertices):
    return [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in vertices]


def point_cloud(xyz):
    data = np.asarray(xyz, dtype="<f4").reshape(-1, 3)
    fields = [PointField(name=axis, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, axis in enumerate("xyz")]
    return PointCloud2(header=Header(frame_id=BASE), height=1, width=len(data), fields=fields,
                       point_step=12, row_step=data.nbytes, is_dense=True, data=data.tobytes())


def scene_markers(workcell):
    result = []
    for i, (center, size, group) in enumerate(workcell.boxes().values()):
        cube = marker(Marker.CUBE, "workcell", i, COLORS[group], tuple(map(float, size)))
        result.append(put_pose(cube, geometry.make_transform(translation=center)))
    for i, mesh in enumerate(workcell.zone_meshes().values()):
        plate = marker(Marker.TRIANGLE_LIST, "placement surface", i, (0.43, 0.52, 0.55, 1.0))
        plate.points = as_points(np.asarray(mesh.vertices)[np.asarray(mesh.triangles)].reshape(-1, 3))
        result.append(plate)
    zone = workcell.zone
    stripe = marker(Marker.LINE_STRIP, "storage zone", 0, (0.19, 0.91, 0.41, 1.0), (0.005, 0., 0.))
    stripe.points = as_points([(*xy, zone.z + 0.002) for xy in [*zone.corners_xy(), zone.corners_xy()[0]]])
    return MarkerArray(markers=[*result, stripe])


class WorkcellDisplay:
    def __init__(self, node, workcell):
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node = node
        self.tf = StaticTransformBroadcaster(node)
        base = TransformStamped()
        base.header.frame_id = "world"
        base.child_frame_id = BASE
        base.transform.rotation.w = 1.
        self.tf.sendTransform(base)
        self.scene_pub = node.create_publisher(MarkerArray, TOPIC + "/scene", latched)
        self.motion_pub = node.create_publisher(MarkerArray, TOPIC + "/motion", latched)
        self.cloud_pub = node.create_publisher(PointCloud2, TOPIC + "/cloud", latched)
        self.depth_pub = node.create_publisher(Image, TOPIC + "/depth", latched)
        self.scene_pub.publish(scene_markers(workcell))
        self.arm = []
        visual = robot.DESCRIPTION.with_name("m0609_blue")
        for index, names in robot.LINK_MESHES.items():
            for name in names:
                msg = mesh_marker(visual / f"{name}.dae", len(self.arm), (0.40, 0.60, 0.78, 1.0), 0.001, True)
                self.arm.append((index, msg))
        self.bracket = mesh_marker(robot.BRACKET_STL, len(self.arm), (0.3, 0.32, 0.34, 1.0), 0.001)
        self.fingers = {}
        for index, key in enumerate(robot.rg2_part_transforms(0.060)):
            part = key.split(":")[1]
            color = (0.20, 0.23, 0.27, 1.) if part == "inner_finger" else (0.69, 0.74, 0.80, 1.)
            self.fingers[key] = mesh_marker(robot.RG2_MESHES / f"{part}.stl", len(self.arm) + 1 + index, color)
        self.camera = marker(Marker.CUBE, "camera", 0, (0.84, 0.88, 0.89, 1.), (0.09, 0.025, 0.025))
        self.frustum = marker(Marker.LINE_LIST, "camera", 1, (0.27, 0.72, 1., 0.78), (0.002, 0., 0.))
        self.stage = marker(Marker.TEXT_VIEW_FACING, "status", 0, (0.93, 0.95, 0.97, 1.), (0., 0., 0.023))
        self.stage.pose.position.x, self.stage.pose.position.y, self.stage.pose.position.z = (0.63, 0.15, 0.30)
        self.fixtures = []

    def set_objects(self, world):
        self.fixtures = []
        for index, mesh in enumerate(world.object_meshes().values()):
            msg = marker(Marker.TRIANGLE_LIST, "object", index, (0.94, 0.60, 0.19, 0.45))
            msg.points = as_points(np.asarray(mesh.vertices)[np.asarray(mesh.triangles)].reshape(-1, 3))
            self.fixtures.append(msg)

    def publish_depth(self, depth):
        # Closer surfaces are brighter; invalid pixels remain black.
        pixels = np.where(depth > 0, np.clip((950. - depth) / 3.0, 18, 255), 0).astype(np.uint8)
        height, width = pixels.shape
        self.depth_pub.publish(Image(header=Header(frame_id=BASE), height=height, width=width,
                                     encoding="mono8", step=width, data=pixels.tobytes()))

    def arm_markers(self, q, width, mount):
        transforms = robot.link_frames(q)
        flange = transforms[-1]
        markers = [put_pose(msg, transforms[link]) for link, msg in self.arm]
        markers.append(put_pose(self.bracket, flange @ robot._TOOL0 @ robot._BRACKET))
        grip = robot.rg2_base_pose(flange)
        markers.extend(put_pose(self.fingers[name], grip @ transform)
                       for name, transform in robot.rg2_part_transforms(width).items())
        cam = flange @ mount
        markers.append(put_pose(self.camera, cam @ geometry.make_transform(translation=(0., 0., -0.0125))))
        local = np.array([[-0.08, -0.045, 0.14], [0.08, -0.045, 0.14], [0.08, 0.045, 0.14], [-0.08, 0.045, 0.14]])
        corners = geometry.apply(cam, local)
        edges = [point for corner, nxt in zip(corners, np.roll(corners, -1, axis=0))
                 for point in (cam[:3, 3], corner, corner, nxt)]
        self.frustum.points = as_points(edges)
        return [*markers, self.frustum]


class Display(WorkcellDisplay):
    def __init__(self, node, scanner, report, selected, placement):
        super().__init__(node, scanner.workcell)
        self.set_objects(scanner.world)
        self.scanner, self.report, self.selected = scanner, report, selected
        self.steps = build_timeline(scanner.frames, selected, placement)
        self.last_step, self.frame_count = -1, 0
        self.cloud = np.empty((0, 3))
        self.cloud_dirty = True
        self.last_object_state = "tray"
        self.volume = None
        if hasattr(scanner, "tsdf"):
            volume = scanner.tsdf
            self.volume = TsdfFusion(volume.camera, volume.center, volume.radius, (volume.normal, volume.d),
                                     voxel_m=volume.voxel, trunc_m=volume.trunc, height_max_m=volume.height_max)
        self.grasp = marker(Marker.LINE_LIST, "grasp", 0, (1.0, 0.44, 0.14, 1.0), (0.0025, 0., 0.))
        if selected is not None:
            self.grasp.points = as_points([
                point for patch in selected.pad_patches for a, b in zip(patch, np.roll(patch, -1, axis=0))
                for point in (a, b)
            ])
        self.release = np.eye(4)
        self.grasp_anchor = None
        if placement is not None and placement.success:
            self.grasp_anchor = geometry.invert(robot.flange_pose(placement.joint_paths["lift"][0]))
            self.release = placement.place_flange @ self.grasp_anchor
            self.release[2, 3] -= placement.evidence["release"]["release_gap_mm"] / 1000.

    def capture(self, frame):
        if frame is None:
            return
        self.frame_count += 1
        self.publish_depth(frame.depth_mm)
        if self.volume is not None and frame.used_for_fusion:
            self.volume.integrate(frame.depth_mm, frame.T_est)
            self.cloud, _ = self.volume.object_cloud()
            self.cloud_dirty = True

    def tick(self, elapsed):
        if not self.steps:
            self.stage.text = self.report["status"]
            self.motion_pub.publish(MarkerArray(markers=[self.stage, *self.fixtures]))
            return True
        index, q, width = sample(self.steps, elapsed)
        for step in self.steps[self.last_step + 1:index + 1]:
            self.capture(step.frame)
        step = self.steps[index]
        self.last_step = index
        markers = self.arm_markers(q, width, self.scanner.cal.T_flange_cam_true)
        object_pose = np.eye(4)
        if step.object_state == "held":
            object_pose = robot.flange_pose(q) @ self.grasp_anchor
        elif step.object_state == "placed":
            object_pose = self.release
        markers.extend(put_pose(msg, object_pose) for msg in self.fixtures)
        grasp_visible = self.selected is not None and self.frame_count == len(self.scanner.frames) and step.object_state == "tray"
        if self.selected is not None:
            self.grasp.action = Marker.ADD if grasp_visible else Marker.DELETE
            markers.append(self.grasp)
        done = elapsed >= self.steps[-1].time
        label = self.report["status"] if done else step.label
        self.stage.text = f"{label}\nDepth {self.frame_count}/{len(self.scanner.frames)} | TSDF {len(self.cloud):,} points"
        self.motion_pub.publish(MarkerArray(markers=[*markers, self.stage]))
        if self.cloud_dirty or step.object_state == "held" or step.object_state != self.last_object_state:
            self.cloud_pub.publish(point_cloud(geometry.apply(object_pose, self.cloud)))
            self.cloud_dirty = False
        self.last_object_state = step.object_state
        return done


def open_rviz():
    rviz_env = os.environ.copy()
    # OpenCV wheels can inject Qt plugins built against a different Qt than RViz.
    for key in ("QT_QPA_PLATFORM_PLUGIN_PATH", "QT_QPA_FONTDIR"):
        if "cv2" in Path(rviz_env.get(key, "")).parts:
            rviz_env.pop(key)
    return subprocess.Popen(["rviz2", "-d", str(CONFIG)], env=rviz_env)


def close_rviz(process):
    if process is not None and process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=4)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def main(argv=None):
    parser = argparse.ArgumentParser(description="RViz로 가상 원호 스캔과 점군 복원을 재생합니다.")
    parser.add_argument("--shape", choices=("random", *objects.KINDS, "empty"), default="random")
    parser.add_argument("--seed", type=int, help="형상·배치를 재현할 시드")
    parser.add_argument("--speed", type=float, default=1.0, help="재생 속도 배율 (0.25–4)")
    parser.add_argument("--scan-only", action="store_true", help="점군 복원까지 재생")
    args = parser.parse_args(argv)
    if not 0.25 <= args.speed <= 4.0 or (args.seed is not None and args.seed < 0):
        parser.error("speed 0.25–4, seed 0 이상을 사용하세요.")
    seed = args.seed if args.seed is not None else random.SystemRandom().randrange(2**31)
    shape = random.Random(seed).choice(("pebble", "two_lobe", "mushroom")) if args.shape == "random" else args.shape
    config = dict(experiment.DEFAULTS, seed=seed)
    print(f"가상 경로와 깊이 프레임을 준비합니다. shape={shape}, seed={seed}", flush=True)
    scanner, report, _, selected, placement = experiment.run(shape, seed, config, args.scan_only)
    print(f"{report['status']} · 점군 {report.get('point_count', 0):,}점 · RViz를 엽니다.", flush=True)

    rclpy.init(args=[])
    node = rclpy.create_node("lockerbot_offline_replay")
    process = None
    try:
        display = Display(node, scanner, report, selected, placement)
        process = open_rviz()
        deadline = time.monotonic() + 12.
        while process.poll() is None and rclpy.ok() and time.monotonic() < deadline:
            if display.motion_pub.get_subscription_count() and display.cloud_pub.get_subscription_count():
                break
            rclpy.spin_once(node, timeout_sec=0.1)
        start = time.monotonic()
        done = False
        while process.poll() is None and rclpy.ok():
            if not done:
                done = display.tick((time.monotonic() - start) * args.speed)
                if done:
                    print("재생이 끝났습니다. RViz에서 점군을 돌려 볼 수 있습니다.", flush=True)
            rclpy.spin_once(node, timeout_sec=0.06 if not done else 0.25)
        return process.returncode if process.returncode is not None else 0
    except (KeyboardInterrupt, ExternalShutdownException):
        return 0
    finally:
        close_rviz(process)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
