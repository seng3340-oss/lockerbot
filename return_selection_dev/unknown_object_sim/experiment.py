"""Run the simulated scan, grasp and marked-table placement as a reproducible experiment."""

from __future__ import annotations

import argparse
import time
import json
from pathlib import Path

import numpy as np
import open3d as o3d

from . import collision, nbs, objects, orbit, pipeline, robot, scene
from . import robot as rb

DEFAULTS = {
    "tilt_deg": 35.0,
    "distance_m": 0.34,
    "frames_per_segment": 2,
    "arc_step_deg": orbit.ARC_STEP_DEG,
    "arc_half_span_deg": orbit.ARC_HALF_SPAN_DEG,
    "camera_speed_mps": 0.04,
    "tsdf_voxel_m": 0.002,
    "coverage_voxel_m": 0.0025,
    "min_roi_valid_ratio": 0.45,
    "keyframe_min_move_m": 0.010,
    "keyframe_min_azimuth_deg": 5.0,
    "coverage_target": 0.80,
    "min_surface_gain": 0.015,
    "extra_views": 2,
}


def coverage_sufficient(report, target):
    """Use the observable shell proxy and check that big missing regions are not hidden by the mean."""
    if report.coverage < target:
        return False
    minimum_faces = max(15, int(sum(x["faces"] for x in report.sectors.values()) * 0.05))
    return all(x["coverage"] >= 0.55 for x in report.sectors.values() if x["faces"] >= minimum_faces)


def capture_extra_views(scanner, report, base_azimuth):
    """Next-Best-Scan loop after Kriegel (2015), chapter 4 -- see nbs.py for the method and its deviations."""
    cfg = scanner.cfg
    p = dict(nbs.PARAMS, **cfg.get("nbs", {}))
    d_s = cfg["distance_m"]
    tsdf, coverage = scanner.tsdf, scanner.coverage
    center, radius, height = scanner.target_center, scanner.target_radius, scanner.object_height
    floor_z = center[2] - 0.5 * height
    ring = np.linspace(0, 2 * np.pi, 24, endpoint=False)
    roi_points = np.vstack([np.column_stack((center[0] + radius * np.cos(ring), center[1] + radius * np.sin(ring),
                                              np.full(24, z))) for z in (floor_z, floor_z + height)])
    mode, previous, n_scans, tried = "boundary", None, 1, []
    reason = "N_ABORT"
    # Kriegel (Sec. 4.5.2): scan paths must be collision-free with the robot, the static cell *and the unknown area*.
    # The planner world so far only knows the fixed cell; add the object's non-free envelope (seen + still unknown
    # voxels) as a box so fingers, camera and bracket keep the clearance margin to the object as well.
    cell_world = scanner.world_planner
    solid = coverage.domain & ~coverage.free_mask()
    if solid.any():
        idx = np.argwhere(solid)
        lo = coverage.lo + idx.min(axis=0) * coverage.voxel
        hi = coverage.lo + (idx.max(axis=0) + 1) * coverage.voxel
        world = collision.MeshWorld(boxes={**{n: (c, sz) for n, c, sz in scanner.world_planner.boxes},
                                           "scan_object_envelope": ((lo + hi) / 2, hi - lo)})
        scanner.world_planner = world
        scanner.planner.world = world
        scanner.object_world = world      # kept for the return move (pipeline.Scanner.return_path)
        scanner.log("nbs", "OBJECT_OBSTACLE", size_mm=[round(float(x) * 1000, 1) for x in hi - lo])
    for iteration in range(p["n_abort"] + 1):
        vertices, triangles = tsdf.object_mesh()
        if not len(triangles):
            reason = "NO_MESH"
            break
        info = nbs.mesh_info(vertices, triangles, tsdf, 0.003 + 1.5 * tsdf.voxel)
        comps, by_vertex = nbs.border_components(info)
        c_m, filled, empty, holes = nbs.coverage_estimate(info, comps, by_vertex)
        d_m = float(np.mean(np.clip(info.weight / p["weight_full"], 0, 1)))
        scanner.log("nbs", "MODEL", iteration=iteration, mode=mode, mesh_coverage=round(c_m, 4),
                    filled_cm2=round(filled * 1e4, 2), empty_cm2=round(empty * 1e4, 2), density=round(d_m, 3),
                    border_components=len(comps))
        if c_m >= p["coverage_target"] and d_m >= p["density_target"]:
            reason = "COVERAGE_SUFFICIENT"
            break
        if iteration == p["n_abort"]:
            reason = "N_ABORT"
            break
        if mode == "boundary" and previous is not None and c_m - previous < p["stagnation"]:
            mode = "hole"
            scanner.log("nbs", "SWITCH_TO_HOLE_RESCAN", gain=round(c_m - previous, 4))
        previous = c_m
        scanner.progress("next_view")
        extent = float(np.max(vertices.max(axis=0) - vertices.min(axis=0)))
        chosen = None
        for attempt_mode in ([mode, "hole"] if mode == "boundary" else [mode, "boundary"]):
            if attempt_mode == "boundary":
                boundaries = nbs.detect_boundaries(info, comps, by_vertex, p)
                candidates = nbs.boundary_candidates(info, boundaries, tsdf, coverage, scanner.cal.camera_cal,
                                                     roi_points, p, d_s, extent)
            else:
                candidates = nbs.hole_candidates(info, holes, coverage, p, d_s, center)
            candidates = [c for c in candidates
                          if not any(np.linalg.norm(c.target - t) < 0.004 and c.T_cam[:3, 2] @ z > 0.95 for t, z in tried)]
            feats = nbs.voxel_features(info, p)
            # Morrison et al., eq. 6, subtracts travel from expected information.
            cam_now = (rb.flange_pose(scanner.q_current) @ scanner.cal.T_flange_cam_cal)[:3, 3]
            scored = nbs.rank_candidates(candidates, scanner.cal.camera_cal, coverage, feats, p, d_s, n_scans, cam_now)
            scanner.log("nbs", "CANDIDATES", mode=attempt_mode, generated=len(candidates), scored=len(scored),
                        best=[{"utility": round(v, 4), "kind": c.kind, **parts} for v, c, _, parts in scored[:3]])
            deadline = time.monotonic() + p["plan_time_s"]
            for value, c, variants, parts in scored[:p["max_replanned_candidates"]]:
                if time.monotonic() > deadline:
                    scanner.log("nbs", "PLAN_TIME_LIMIT", seconds=p["plan_time_s"])
                    break
                for T_v, bx, by, visible in variants[:p["max_variants_ik"]]:
                    if time.monotonic() > deadline:
                        break
                    view = scanner.planner.solve_camera_pose(T_v, scanner.q_current, c.target, 0.01)
                    if view is None or not view.ok:
                        continue
                    ok, clearance, where = collision.path_clearance(
                        scanner.world_planner, scanner.geometry, scanner.q_current, view.q_deg, orbit.SCAN_WIDTH_M,
                        scanner.cal.T_flange_cam_cal, margin_m=scanner.planner.margin)
                    if not ok:
                        continue
                    chosen = (view, c, value, parts, bx, by, visible, clearance)
                    break
                if chosen:
                    break
                scanner.log("nbs", "REJECTED", kind=c.kind, reason="UNREACHABLE_OR_COLLISION", **_brief(c))
            if chosen:
                mode = attempt_mode
                break
        if chosen is None:
            reason = "NO_REACHABLE_SCAN_CANDIDATE"
            break
        view, c, value, parts, bx, by, visible, clearance = chosen
        tried.append((c.target, view.T_base_cam[:3, 2]))
        scanner.log("nbs", "SELECTED", kind=c.kind, utility=round(value, 4), rot_x_deg=bx, rot_y_deg=by,
                    visible=round(visible, 2), roll=view.reason, clearance_mm=round(clearance * 1000, 1),
                    **parts, **_brief(c))
        scanner.q_current = view.q_deg
        q_rec = scanner.recorded_q(view.q_deg, np.zeros(6))
        frame = scanner.capture(view.q_deg, q_rec, "extra", scanner.frames[-1].t + 1.0,
                                view.spec.azimuth_deg, view.spec.tilt_deg, f"next-best-scan ({c.kind})")
        ratio = scanner.roi_valid_ratio(frame)
        if ratio < cfg["min_roi_valid_ratio"] * 0.5:
            scanner.log("extra_capture", "INSUFFICIENT_DEPTH", roi_valid_ratio=round(ratio, 3))
            continue
        scanner.integrate(frame)
        n_scans += 1
    # the envelope is only for the view search: grasping must be able to put the fingers around the object,
    # it checks the object itself with the reconstructed surface (grasp.py)
    scanner.world_planner = cell_world
    scanner.planner.world = cell_world
    report = coverage.report()
    return report, reason


def _brief(c):
    return {"target_mm": [round(float(x) * 1000, 1) for x in c.target],
            **{k: v for k, v in c.info.items() if k != "d_b"}}

def make_world(shape, seed):
    workcell = scene.Workcell()
    truth = [] if shape == "empty" else [(objects.generate_object(shape, seed), None, None)]
    return pipeline.World(workcell, pipeline.place_objects(workcell, truth, seed))


def make_scanner(world, seed, config, **observers):
    geometry = robot.RobotGeometry()
    return pipeline.Scanner(world, geometry, pipeline.make_calibration(seed), config, np.random.default_rng(seed),
                            **observers)


def run(shape, seed, config, scan_only=False, *, world=None, on_progress=None, on_move=None, on_frame=None):
    world = make_world(shape, seed) if world is None else world
    workcell = world.workcell
    scanner = make_scanner(world, seed, config, on_progress=on_progress, on_move=on_move, on_frame=on_frame)
    result = {
        "shape": shape,
        "seed": seed,
        "config": config,
        "status": "SCAN_FAILED",
        "events": scanner.events,
        "calibration": scanner.cal.description,
        "placement_zone": {"corners_xy_m": workcell.zone.corners_xy().tolist(), "z_m": workcell.zone.z},
        "drawer_sweep_xy_m": workcell.drawer_sweep_xy(),
        "model": "Offline, rendered depth + sampled geometry/kinematics",
    }
    empty = np.empty((0, 3))
    scanner.progress("overview")
    detection, base_azimuth = scanner.overview()
    if detection is None or detection.status not in ("OK", "EMPTY"):
        return scanner, result, empty, None, None
    unknown = [candidate for candidate in detection.candidates if candidate.label == "UNKNOWN"]
    if not unknown:
        result["status"] = "NO_UNKNOWN_OBJECT"
        return scanner, result, empty, None, None
    if len(unknown) != 1:
        result["status"] = "AMBIGUOUS_UNKNOWN_OBJECTS"
        return scanner, result, empty, None, None
    target = unknown[0]
    scanner.progress("planning")
    if not scanner.orbit(target, detection, base_azimuth):
        return scanner, result, empty, None, None
    scanner.progress("coverage")
    report = scanner.coverage.report()
    result["initial_coverage"] = report.summary()
    report, reason = capture_extra_views(scanner, report, base_azimuth)
    result["final_coverage"] = report.summary()
    result["scan_stop"] = reason
    result["extra_views_captured"] = sum(frame.kind == "extra" for frame in scanner.frames)
    scanner.log("scan_stop", reason, **report.summary())
    cloud, normals = scanner.tsdf.object_cloud()
    result["point_count"] = len(cloud)
    if not len(cloud):
        result["status"] = "NO_RECONSTRUCTED_SURFACE"
        return scanner, result, cloud, None, None
    # The generator mesh is used only to evaluate the output, after reconstruction.
    distance_mm = collision.MeshWorld(world.object_meshes(), signed=False).distance(cloud) * 1000.0
    result["cloud_to_fixture_surface_mm"] = {"median": round(float(np.median(distance_mm)), 2),
                                             "p95": round(float(np.percentile(distance_mm, 95)), 2)}
    if scan_only:
        result["status"] = "SCAN_RECORDED"
        return scanner, result, cloud, None, None
    from . import grasp, place

    stats = {}
    selected = grasp.plan_grasp(scanner, cloud, normals, stats=stats)
    result["grasp_search"] = stats
    if selected is None:
        result["status"] = "NO_FEASIBLE_GRASP"
        return scanner, result, cloud, None, None
    result["grasp"] = selected.summary()
    placement = place.simulate_place(scanner, selected, cloud)
    result["placement"] = placement.summary()
    result["placement"]["tcp_path_by_phase_m"] = placement.paths
    result["status"] = "PLACED" if placement.success else "PLACEMENT_REJECTED"
    return scanner, result, cloud, selected, placement


def save_cloud(path, points):
    cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points))
    if not o3d.io.write_point_cloud(str(path), cloud):
        raise RuntimeError(f"점군을 저장하지 못했습니다. {path}")


def main(argv=None):
    parser = argparse.ArgumentParser(description="LockerBot 미확인 물체 원호 스캔 가상 검증 (로봇 연결 없음)")
    parser.add_argument("--shape", choices=(*objects.KINDS, "empty"), default="pebble")
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--arc-half-span", type=float, default=DEFAULTS["arc_half_span_deg"],
                        help="첫 원호의 좌우 최대 범위 (deg)")
    parser.add_argument("--extra-views", type=int, default=DEFAULTS["extra_views"])
    parser.add_argument("--scan-only", action="store_true", help="파지 전까지 실행")
    parser.add_argument("--output", type=Path, help="결과용 새 디렉터리")
    args = parser.parse_args(argv)
    if not 24 <= args.arc_half_span <= 120 or not 0 <= args.extra_views <= 5 or args.seed < 0:
        parser.error("arc-half-span 24~120°, extra-views 0~5, seed 0 이상을 사용하세요.")
    output = args.output or Path("log/unknown-object-orbit") / f"{args.shape}-{args.seed}"
    try:
        output.mkdir(parents=True, exist_ok=True)
        if any(output.iterdir()):
            parser.error(f"빈 결과 디렉터리를 지정하세요. {output}")
    except OSError as error:
        parser.error(str(error))
    config = dict(DEFAULTS, seed=args.seed, arc_half_span_deg=args.arc_half_span, extra_views=args.extra_views)
    scanner, report, cloud, selected, placement = run(args.shape, args.seed, config, args.scan_only)
    (output / "result.json").write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    if len(cloud):
        save_cloud(output / "object.ply", cloud)
    from .viewer import write_viewer

    write_viewer(output / "simulation.html", scanner, report, cloud, selected, placement)
    print(f'{report["status"]} | {output.resolve()}')
    return 0 if report["status"] in {"PLACED", "SCAN_RECORDED", "NO_UNKNOWN_OBJECT"} else 1
