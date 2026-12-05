"""Export a self-contained interactive view of the experiment assets."""

from __future__ import annotations

from html import escape

import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots

from . import robot


COLORS = {
    "main_table": "#9a8e7a",
    "drawer_table": "#a09380",
    "cabinet": "#687a8c",
    "drawer": "#a9b5bd",
    "tray": "#419377",
}
MOTION_NAMES = {
    "transit_to_pregrasp": "스캔 후 파지 준비",
    "approach_down": "파지 접근",
    "lift": "들어 올리기",
    "transfer": "상판 이동",
    "lower": "놓기 접근",
    "release_retreat": "놓은 뒤 후퇴",
}


def mesh_trace(mesh, name, color, *, opacity=0.8, showlegend=False):
    points = np.asarray(mesh.vertices)
    triangles = np.asarray(mesh.triangles)
    return go.Mesh3d(x=points[:, 0], y=points[:, 1], z=points[:, 2],
                     i=triangles[:, 0], j=triangles[:, 1], k=triangles[:, 2],
                     color=color, opacity=opacity, name=name, showlegend=showlegend, hoverinfo="skip")


def point_trace(points, name, *, color="#00a6a6", size=2, mode="markers", showlegend=True):
    points = np.asarray(points).reshape(-1, 3)
    return go.Scatter3d(x=points[:, 0], y=points[:, 1], z=points[:, 2], name=name, mode=mode,
                        marker={"color": color, "size": size}, line={"color": color, "width": 4},
                        showlegend=showlegend, hovertemplate="X %{x:.3f}, Y %{y:.3f}, Z %{z:.3f} m<extra>%{fullData.name}</extra>")


def add_grasp(fig, selected):
    if selected is None:
        return
    fig.add_trace(point_trace(selected.contact_centers, "예상 패드 접촉점", color="#f28424", size=6,
                              mode="lines+markers"), row=1, col=2)
    for index, patch in enumerate(selected.pad_patches):
        perimeter = np.vstack((patch, patch[0]))
        fig.add_trace(point_trace(perimeter, "RG2 패드 접촉면", color="#a8470b", mode="lines",
                                  showlegend=index == 0), row=1, col=2)
    center = selected.contact_centers.mean(axis=0)
    fig.add_trace(point_trace([center], "계산된 파지 중심", color="#b12768", size=6), row=1, col=2)

    direction = selected.T_flange[:3, 2]
    approach = np.vstack((center - 0.025 * direction, center))
    fig.add_trace(point_trace(approach, "접근 방향 (+툴 Z)", color="#53668a", mode="lines"), row=1, col=2)


def write_viewer(path, scanner, report, cloud, selected, placement):
    fig = make_subplots(rows=1, cols=2, specs=[[{"type": "scene"}, {"type": "scene"}]],
                        subplot_titles=("가상 작업대 · 촬영 경로 · 적재 구역", "복원 점군과 계산된 파지"), horizontal_spacing=0.045)
    workcell = scanner.workcell
    groups = workcell.boxes()
    for name, mesh in workcell.box_meshes().items():
        group = groups[name][2]
        opacity = 0.25 if name.startswith("Table_Body_") else 0.78
        fig.add_trace(mesh_trace(mesh, name, COLORS[group], opacity=opacity), row=1, col=1)
    for mesh in workcell.zone_meshes().values():
        fig.add_trace(mesh_trace(mesh, "타공판 내 교시 구역", "#718486", opacity=0.85), row=1, col=1)
    zone = workcell.zone
    corners = zone.corners_xy()
    outline = np.column_stack((np.vstack((corners, corners[0])), np.full(5, zone.z + 0.001)))
    fig.add_trace(point_trace(outline, "적재 구역 경계", color="#167d45", mode="lines"), row=1, col=1)
    frames = [frame for frame in scanner.frames if frame.kind == "orbit"]
    if frames:
        fig.add_trace(point_trace([frame.T_true[:3, 3] for frame in frames], "카메라 원호",
                                  color="#2964bd", size=3, mode="lines+markers"), row=1, col=1)
    extra_frames = [frame.T_true[:3, 3] for frame in scanner.frames if frame.kind == "extra"]
    if extra_frames:
        fig.add_trace(point_trace(extra_frames, "추가 촬영 시점", color="#a655bb", size=5), row=1, col=1)
    if scanner.frames:
        q = scanner.frames[-1].q_true_deg
        arm = [pose[:3, 3] for pose in robot.link_frames(q)] + [robot.tcp_pose(q)[:3, 3]]
        fig.add_trace(point_trace(arm, "마지막 촬영 시 로봇 관절", color="#263b53", mode="lines+markers"), row=1, col=1)
    if len(cloud):
        fig.add_trace(point_trace(cloud, "트레이 복원 점군", showlegend=False), row=1, col=1)
        fig.add_trace(point_trace(cloud, "복원된 3D 점군", size=3), row=1, col=2)
    add_grasp(fig, selected)
    if placement is not None:
        for phase, coordinates in placement.paths.items():
            fig.add_trace(point_trace(coordinates, MOTION_NAMES.get(phase, phase), color="#ca702e", mode="lines",
                                      showlegend=phase == "transfer"), row=1, col=1)
    if placement is not None and placement.success:
        final = getattr(placement, "placed_cloud", None)
        if final is not None and len(final):
            fig.add_trace(point_trace(final, "가상 적재된 점군", color="#16874e", size=3), row=1, col=1)
    for column in (1, 2):
        fig.update_scenes(xaxis_title="BASE X (m)", yaxis_title="BASE Y (m)", zaxis_title="BASE Z (m)",
                          aspectmode="data", row=1, col=column)
    fig.update_scenes(camera={"eye": {"x": 1.6, "y": -1.65, "z": 1.7}}, row=1, col=1)
    fig.update_scenes(camera={"eye": {"x": 1.85, "y": 1.75, "z": 1.5}}, row=1, col=2)
    fig.update_layout(
        height=680,
        margin={"l": 8, "r": 8, "t": 45, "b": 48},
        legend={"orientation": "h", "x": 0.0, "y": -0.03},
        font={"family": "system-ui, sans-serif", "color": "#24364b"},
        template="plotly_white",
    )
    if not len(cloud):
        fig.add_annotation(x=0.76, y=0.5, xref="paper", yref="paper", showarrow=False, text="표시할 복원 점군이 없습니다")
    header = (
        "<!doctype html><html lang='ko'><meta charset='utf-8'><meta name='viewport' content='width=device-width'>"
        "<title>LockerBot 원호 스캔 가상 검증</title><body style='margin:20px;font-family:system-ui,sans-serif'>"
        "<h1 style='font-size:22px;margin:0 0 8px'>LockerBot 원호 스캔 가상 검증</h1>"
        f"<p>{escape(report['shape'])} · 시드 {report['seed']} · {escape(report['status'])}"
        f" · 점군 {len(cloud):,}점 · 추가 촬영 {report.get('extra_views_captured', 0)}회</p>"
    )
    if "scan_stop" in report:
        coverage = report["final_coverage"]["coverage"]
        stop = "복원 기준 충족" if report["scan_stop"] == "COVERAGE_SUFFICIENT" else "부분 복원"
        header += f"<p>{stop} · 상부·측면 관측 추정 {coverage:.1%} · {escape(report['scan_stop'])}</p>"
    if "grasp" in report:
        grasp = report["grasp"]
        width, area = grasp["grip_width_mm"], grasp["pad_contact_area_mm2"]
        header += f"<p>파지 폭 {width:.1f} mm · 예상 접촉 면적 {area['left']:.0f} / {area['right']:.0f} mm²</p>"
    if "placement" in report:
        outcome = escape(report["placement"]["status"])
        header += f"<p>가상 적재 판정 {outcome}</p>"
    # Keep the viewer usable by opening the file directly, including on an offline lab network.
    graph = fig.to_html(full_html=False, include_plotlyjs=True, config={"displaylogo": False, "responsive": True})
    path.write_text(header + graph + "</body></html>", encoding="utf-8")
