"""Small geometry helpers shared by the simulation modules (SI units: metres, radians, BASE frame)."""

from __future__ import annotations

from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import open3d as o3d
from scipy.spatial.transform import Rotation


def rotation_z(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def make_transform(rotation=None, translation=(0., 0., 0.)):
    transform = np.eye(4)
    if rotation is not None:
        transform[:3, :3] = rotation
    transform[:3, 3] = translation
    return transform


def invert(transform):
    inverse = np.eye(4)
    inverse[:3, :3] = transform[:3, :3].T
    inverse[:3, 3] = -transform[:3, :3].T @ transform[:3, 3]
    return inverse


def apply(transform, points):
    points = np.asarray(points, dtype=float)
    return points @ transform[:3, :3].T + transform[:3, 3]


def rotation_angle(rotation_a, rotation_b):
    """Angle in radians between two rotation matrices."""
    return float(Rotation.from_matrix(rotation_a.T @ rotation_b).magnitude())


def look_at_rotation(forward, up_hint=(0., 0., 1.), roll=0.):
    """Camera optical rotation (columns x right, y down, z forward) looking along ``forward``.

    ``roll`` turns the camera about its optical axis (radians, positive = counter-clockwise seen from behind).
    """
    z = np.asarray(forward, float)
    z = z / np.linalg.norm(z)
    up = np.asarray(up_hint, float)
    if abs(np.dot(z, up)) > 0.999:  # straight down: pick a stable horizontal hint
        up = np.array([1., 0., 0.])
    x = np.cross(z, up)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    rotation = np.column_stack((x, y, z))
    if roll:
        rotation = rotation @ Rotation.from_rotvec([0., 0., roll]).as_matrix()
    return rotation


def box_mesh(size, center=(0., 0., 0.), rotation=None):
    """Closed triangle mesh of an axis-aligned (optionally rotated) box."""
    mesh = o3d.geometry.TriangleMesh.create_box(*size)
    mesh.translate(-np.asarray(size, float) / 2.)
    mesh.compute_triangle_normals()
    return transform_mesh(mesh, make_transform(rotation, center))


def transform_mesh(mesh, transform):
    out = o3d.geometry.TriangleMesh(mesh)
    out.transform(transform)
    return out


def merge_meshes(meshes):
    vertices, triangles, offset = [], [], 0
    for mesh in meshes:
        v = np.asarray(mesh.vertices)
        t = np.asarray(mesh.triangles)
        vertices.append(v)
        triangles.append(t + offset)
        offset += len(v)
    merged = o3d.geometry.TriangleMesh()
    merged.vertices = o3d.utility.Vector3dVector(np.vstack(vertices))
    merged.triangles = o3d.utility.Vector3iVector(np.vstack(triangles))
    return merged


def read_mesh(path, scale=1.0):
    """STL/PLY/OBJ via Open3D, COLLADA (.dae) via the small parser below. ``scale`` multiplies vertices."""
    path = Path(path)
    if path.suffix.lower() == ".dae":
        mesh = read_dae(path)
    else:
        mesh = o3d.io.read_triangle_mesh(str(path))
    if len(mesh.triangles) == 0:
        raise ValueError(f"{path} 에서 삼각형을 읽지 못했습니다.")
    if scale != 1.0:
        mesh.scale(scale, center=(0., 0., 0.))
    return mesh


def read_dae(path):
    """Triangle soup from a COLLADA file written by Blender (``<triangles>``/``<polylist>`` with node matrix)."""
    ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
    root = ET.parse(path).getroot()
    node_matrix = {}
    for node in root.iterfind(".//c:library_visual_scenes//c:node", ns):
        instance = node.find("c:instance_geometry", ns)
        matrix = node.find("c:matrix", ns)
        if instance is not None:
            key = instance.get("url", "").lstrip("#")
            node_matrix[key] = (np.array(matrix.text.split(), float).reshape(4, 4)
                                if matrix is not None else np.eye(4))
    vertices_all, triangles_all, offset = [], [], 0
    for geometry in root.iterfind(".//c:library_geometries/c:geometry", ns):
        mesh = geometry.find("c:mesh", ns)
        if mesh is None:
            continue
        sources = {}
        for source in mesh.iterfind("c:source", ns):
            array = source.find("c:float_array", ns)
            if array is not None:
                sources[source.get("id")] = np.array(array.text.split(), float)
        vertex_input = {v.get("id"): v.find("c:input[@semantic='POSITION']", ns).get("source").lstrip("#")
                        for v in mesh.iterfind("c:vertices", ns)}
        for primitive in list(mesh.iterfind("c:triangles", ns)) + list(mesh.iterfind("c:polylist", ns)):
            inputs = primitive.findall("c:input", ns)
            vertex = next(i for i in inputs if i.get("semantic") == "VERTEX")
            stride = max(int(i.get("offset")) for i in inputs) + 1
            positions = sources[vertex_input[vertex.get("source").lstrip("#")]].reshape(-1, 3)
            indices = np.array(primitive.find("c:p", ns).text.split(), int).reshape(-1, stride)[:, int(vertex.get("offset"))]
            if primitive.tag.endswith("polylist"):
                counts = np.array(primitive.find("c:vcount", ns).text.split(), int)
                if not np.all(counts == 3):
                    raise ValueError("polylist 에 삼각형이 아닌 면이 있습니다.")
            triangles = indices.reshape(-1, 3)
            matrix = node_matrix.get(geometry.get("id"), np.eye(4))
            vertices_all.append(apply(matrix, positions))
            triangles_all.append(triangles + offset)
            offset += len(positions)
    if not vertices_all:
        return o3d.geometry.TriangleMesh()
    out = o3d.geometry.TriangleMesh()
    out.vertices = o3d.utility.Vector3dVector(np.vstack(vertices_all))
    out.triangles = o3d.utility.Vector3iVector(np.vstack(triangles_all))
    return out


def sample_surface(mesh, count, seed=0):
    """Area-weighted surface samples (seeded, deterministic)."""
    vertices = np.asarray(mesh.vertices)
    triangles = np.asarray(mesh.triangles)
    a, b, c = (vertices[triangles[:, i]] for i in range(3))
    area = np.linalg.norm(np.cross(b - a, c - a), axis=1) / 2.
    rng = np.random.default_rng(seed)
    pick = rng.choice(len(triangles), size=count, p=area / area.sum())
    u, v = rng.random((2, count))
    flip = u + v > 1
    u[flip], v[flip] = 1 - u[flip], 1 - v[flip]
    return a[pick] + u[:, None] * (b[pick] - a[pick]) + v[:, None] * (c[pick] - a[pick])



def polygon_contains(polygon_xy, points_xy):
    """Even-odd test of points against a polygon (N x 2 arrays)."""
    polygon_xy = np.asarray(polygon_xy, float)
    points_xy = np.atleast_2d(points_xy)
    x, y = points_xy[:, 0], points_xy[:, 1]
    inside = np.zeros(len(points_xy), bool)
    j = len(polygon_xy) - 1
    for i in range(len(polygon_xy)):
        xi, yi = polygon_xy[i]
        xj, yj = polygon_xy[j]
        crosses = (yi > y) != (yj > y)
        with np.errstate(divide="ignore", invalid="ignore"):
            slope = (xj - xi) * (y - yi) / (yj - yi) + xi
        inside ^= crosses & (x < slope)
        j = i
    return inside
