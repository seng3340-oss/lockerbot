"""Legacy LockerBot work cell (two tables, drawer cabinet, transfer tray) rebuilt from ``legacy_workcell.json``.

The optional taught inner placement region is modelled at its measured elevation on the drawer side.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np
import open3d as o3d

from . import geometry as geo

FIXTURE = Path(__file__).with_name("legacy_workcell.json")
PLATE_THICKNESS_M = 0.015


@dataclass(frozen=True)
class Zone:
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z: float
    name: str = "zone"
    taught_xy: tuple = ()

    def corners_xy(self):
        if self.taught_xy:
            return np.array(self.taught_xy)
        return np.array([[self.x_min, self.y_min], [self.x_max, self.y_min], [self.x_max, self.y_max], [self.x_min, self.y_max]])

    def edge_clearance(self, points_xy):
        """Signed minimum inward distance to the convex quadrilateral's edges."""
        corners = self.corners_xy()
        edges = np.roll(corners, -1, axis=0) - corners
        inward = np.column_stack((-edges[:, 1], edges[:, 0]))
        if np.dot(corners.mean(axis=0) - corners[0], inward[0]) < 0:
            inward = -inward
        offsets = np.atleast_2d(points_xy)[:, None, :] - corners
        return (np.sum(offsets * inward, axis=-1) / np.linalg.norm(edges, axis=1)).min(axis=1)

    def contains_xy(self, points_xy, margin=0.0):
        return self.edge_clearance(points_xy) >= margin - 1e-12

    def center(self):
        return np.array([*self.corners_xy().mean(axis=0), self.z])


class Workcell:
    def __init__(self, fixture_path=FIXTURE):
        fixture_path = Path(fixture_path)
        self.data = json.loads(fixture_path.read_text())
        d = self.data
        self.table_top_z = d["main_table"]["top_z"]
        self.support_top_z = d["drawer_table"]["support_top_z"]
        tray = d["transfer_tray"]
        self.tray_center = np.array(tray["center"], float)
        self.tray_size = np.array(tray["size"], float)
        self.tray_top_z = float(self.tray_center[2] + self.tray_size[2] / 2.)
        self.tray_xy_min = self.tray_center[:2] - self.tray_size[:2] / 2.
        self.tray_xy_max = self.tray_center[:2] + self.tray_size[:2] / 2.
        z = d["placement_zone"]
        self.zone = Zone(z["x_range"][0], z["x_range"][1], z["y_range"][0], z["y_range"][1], z["z"], z["name"])
        if "teaching_file" in z:
            teaching = (fixture_path.parent / z["teaching_file"]).resolve()
            if teaching.is_file():
                record = json.loads(teaching.read_text())
                corners = np.asarray(record["corners_base_mm"], float) / 1000.
                if record.get("tcp_name") != "grip" or corners.shape != (4, 3) or not np.isfinite(corners).all():
                    raise ValueError(f"grip TCP로 기록한 적재 구역 모서리 네 점이 필요합니다. {teaching}")
                xy = corners[:, :2]
                edges = np.roll(xy, -1, axis=0) - xy
                nxt = np.roll(edges, -1, axis=0)
                turns = edges[:, 0] * nxt[:, 1] - edges[:, 1] * nxt[:, 0]
                if not (np.all(turns > 0) or np.all(turns < 0)):
                    raise ValueError(f"적재 구역의 모서리 네 점을 둘레 순서로 교시하세요. {teaching}")
                self.zone = Zone(xy[:, 0].min(), xy[:, 0].max(), xy[:, 1].min(), xy[:, 1].max(),
                                 corners[:, 2].mean(), "taught_unknown_object_zone", tuple(map(tuple, xy)))
        support = d["drawer_table"]["boxes"]["locker_support"]
        self.support_xy_min = np.array(support["center"][:2]) - np.array(support["size"][:2]) / 2.
        self.support_xy_max = np.array(support["center"][:2]) + np.array(support["size"][:2]) / 2.

    # ---------------------------------------------------------------- boxes and meshes
    def boxes(self, drawer_open_m=(0., 0.)):
        """name -> (center, size, group). Drawer fronts/handles move along +X by ``drawer_open_m`` per level."""
        d = self.data
        out = {}
        for name, box in d["main_table"]["boxes"].items():
            out[name] = (np.array(box["center"]), np.array(box["size"]), "main_table")
        for name, box in d["drawer_table"]["boxes"].items():
            out[name] = (np.array(box["center"]), np.array(box["size"]), "drawer_table")
        cab = d["drawer_table"]["cabinet"]["box"]
        out["locker_cabinet"] = (np.array(cab["center"]), np.array(cab["size"]), "cabinet")
        for index, (level, drawer) in enumerate(sorted(d["drawer_table"]["drawers"].items())):
            slide = np.array(d["drawer_table"]["drawer_slide_axis"], float) * drawer_open_m[index]
            front = np.array(drawer["closed_front_center"]) + slide
            out[f"drawer_{level}_front"] = (front, np.array(drawer["front_size"]), "drawer")
            out[f"drawer_{level}_handle"] = (front + np.array(drawer["handle_offset"]), np.array(drawer["handle_size"]), "drawer")
        badge = d["drawer_table"]["badge_holder"]
        out["badge_holder"] = (np.array(badge["center"]), np.array(badge["size"]), "cabinet")
        out["transfer_tray"] = (self.tray_center, self.tray_size, "tray")
        return out

    def box_meshes(self, groups=None, drawer_open_m=(0., 0.)):
        return {name: geo.box_mesh(size, center) for name, (center, size, group) in self.boxes(drawer_open_m).items()
                if groups is None or group in groups}

    def zone_mesh(self):
        if not self.zone.taught_xy:
            return None
        xy = self.zone.corners_xy()
        a, b = xy[1] - xy[0], xy[2] - xy[1]
        if a[0] * b[1] - a[1] * b[0] < 0:
            xy = xy[::-1]
        top = np.column_stack((xy, np.full(4, self.zone.z)))
        vertices = np.vstack((top - [0., 0., PLATE_THICKNESS_M], top))
        faces = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7)]
        for i in range(4):
            j = (i + 1) % 4
            faces.extend(((i, j, j + 4), (i, j + 4, i + 4)))
        return o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(vertices), o3d.utility.Vector3iVector(faces))

    def zone_meshes(self):
        mesh = self.zone_mesh()
        return {} if mesh is None else {self.zone.name: mesh}

    def drawer_sweep_xy(self, travel_m=None):
        """XY rectangle (xmin, xmax, ymin, ymax) swept by drawer fronts + handles over the full opening travel."""
        d = self.data["drawer_table"]
        travel = max(d["model_travel_m"], d["recorded_command_travel_m"]) if travel_m is None else travel_m
        rects = []
        for drawer in d["drawers"].values():
            front = np.array(drawer["closed_front_center"])
            for center, size in ((front, drawer["front_size"]), (front + drawer["handle_offset"], drawer["handle_size"])):
                half = np.array(size) / 2.
                rects.append((center[0] - half[0], center[0] + travel + half[0], center[1] - half[1], center[1] + half[1]))
        rects = np.array(rects)
        x_max = max(rects[:, 1].max(), d["measured_open_floor_x_max_m"])
        return (float(rects[:, 0].min()), float(x_max), float(rects[:, 2].min()), float(rects[:, 3].max()))
