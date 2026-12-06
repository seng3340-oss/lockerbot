"use strict";

const mesh = document.querySelector("#mesh");
const cloud = document.querySelector("#cloud");
const surface = document.querySelector("#surface");
const filled = document.querySelector("#filled");
const views = [mesh, cloud, surface, filled];
const newButton = document.querySelector("#new-object");
const inspectButton = document.querySelector("#inspect-object");
const scanButton = document.querySelector("#start-scan");
const liftButton = document.querySelector("#lift-object");
const rgb = document.querySelector("#rgb-crop");
const statusText = document.querySelector("#run-status");
const phaseText = document.querySelector("#phase");
const dot = document.querySelector("#state-dot");
const framesText = document.querySelector("#frames");
const objectLabel = document.querySelector("#object-label");
const pointsText = document.querySelector("#point-count");
const emptyNote = document.querySelector("#cloud-empty");
const facesText = document.querySelector("#face-count");
const surfaceNote = document.querySelector("#surface-empty");
const filledText = document.querySelector("#filled-count");
const filledNote = document.querySelector("#filled-empty");
const errorText = document.querySelector("#error");

const shapes = { pebble: "조약돌형", two_lobe: "두 덩어리형", mushroom: "나사(버섯형)", bolt: "육각 볼트", battery: "건전지", tape_roll: "테이프 롤", cup: "손잡이 컵", mouse: "마우스", glasses_case: "안경집", marker_pen: "마커펜" };
const labels = { ready: "스캔 대기", scanning: "스캔 중", complete: "스캔 완료", failed: "스캔 중단" };
const phases = {
  ready: "물체를 확인하고 스캔을 시작하세요.",
  overview: "트레이를 관측하고 있어요.",
  planning: "카메라가 이동할 원호를 계산하고 있어요.",
  approach: "카메라가 원호의 시작 위치로 이동하고 있어요.",
  orbit: "원호에서 촬영한 깊이 프레임을 합치고 있어요.",
  coverage: "복원된 표면이 충분한지 확인하고 있어요.",
  next_view: "추가로 관측할 시점을 찾고 있어요.",
  extra: "추가 촬영 위치로 이동하고 깊이 프레임을 합치고 있어요.",
  returning: "점군 복원을 마치고 트레이 스캔 자세로 돌아가고 있어요.",
  grasp_planning: "복원한 표면에서 RG2 파지 축을 계산하고 있어요.",
};
const graspReasons = {
  NO_FEASIBLE_GRASP: "간섭 없이 잡을 수 있는 파지를 찾지 못했어요",
  NO_RECONSTRUCTED_SURFACE: "파지를 계산할 표면이 없어요",
  GRASP_ERROR: "파지 계산 중 오류가 났어요",
};
const errors = {
  SCAN_FAILED: "관측 또는 원호 계획을 완료하지 못했어요.",
  NO_UNKNOWN_OBJECT: "트레이에서 스캔할 물체를 찾지 못했어요.",
  AMBIGUOUS_UNKNOWN_OBJECTS: "스캔 대상 하나를 확정하지 못했어요.",
  NO_RECONSTRUCTED_SURFACE: "깊이 영상에서 표면 점군을 복원하지 못했어요.",
};
const chartOptions = {
  displaylogo: false,
  displayModeBar: false,
  responsive: true,
  scrollZoom: true,
};
const position = ["x", "y", "z"];
let state = null;
let pending = false;
let requestVersion = 0;
let syncing = false;
let plotsReady = false;

function setText(element, value) {
  if (element.textContent !== value) element.textContent = value;
}

function coordinates(points) {
  return Object.fromEntries(position.map((key, axis) => [key, points.map(point => point[axis])]));
}

function meshData(model) {
  const faces = model?.triangles || [];
  const [i, j, k] = [0, 1, 2].map(index => faces.map(face => face[index]));
  return {...coordinates(model?.vertices || []), i, j, k};
}

function meshTrace(model, color, flatshading) {
  return {
    type: "mesh3d", ...meshData(model), color, flatshading, hoverinfo: "skip",
    lighting: {ambient: 0.54, diffuse: 0.78, specular: 0.22, roughness: 0.65},
  };
}

// measured faces in the surface purple, estimated faces in a lighter purple
function filledTrace(model) {
  const flags = model?.estimated || [];
  return {
    ...meshTrace(model, "#b8a8ff", false),
    color: undefined,
    facecolor: flags.map(flag => (flag ? "#e2b8ff" : "#b8a8ff")),
  };
}

// The selected RG2 grasp, drawn on every view: closing axis (red), the two pad patches (white outlines, contact
// centres as dots) and the vertical approach of the tool (yellow, from 70 mm above down to the TCP).
const GRASP_TRACES = 4;
function graspTraces(g) {
  const ok = g && g.ok;
  const line = (points, color, width, name) => ({
    type: "scatter3d", mode: "lines", name, hoverinfo: "skip", showlegend: false,
    ...coordinates(ok ? points : []), line: {color, width},
  });
  const pads = ok ? g.pads.flatMap((patch, index) => (index ? [[null, null, null], ...patch] : patch)) : [];
  return [
    line(ok ? g.closing_axis : [], "#ff4d5e", 7, "closing axis"),
    line(pads, "#ffffff", 5, "pads"),
    line(ok ? g.approach : [], "#ffd34d", 6, "approach"),
    {type: "scatter3d", mode: "markers", hoverinfo: "skip", showlegend: false,
     ...coordinates(ok ? g.contacts : []), marker: {color: "#ff4d5e", size: 5, line: {color: "#ffffff", width: 1}}},
  ];
}

function graspRestyle(g) {
  const traces = graspTraces(g);
  const update = {x: [], y: [], z: []};
  traces.forEach(trace => { update.x.push(trace.x); update.y.push(trace.y); update.z.push(trace.z); });
  return update;
}

const graspIndices = base => Array.from({length: GRASP_TRACES}, (_, i) => base + i);

function layout(vertices, revision) {
  const ranges = position.map((_, axis) => {
    const values = vertices.map(vertex => vertex[axis]);
    // the vertical axis keeps extra room above the object for the approach arrow of the grasp overlay
    return [Math.min(...values) - 8, Math.max(...values) + (axis === 2 ? 26 : 8)];
  });
  const axisStyle = {
    color: "#a7c3c2",
    gridcolor: "#325258",
    zerolinecolor: "#466d71",
    backgroundcolor: "#192f35",
    showbackground: true,
    nticks: 4,
  };
  return {
    autosize: true,
    showlegend: false,
    margin: {l: 0, r: 0, t: 0, b: 0},
    paper_bgcolor: "#14282c",
    uirevision: String(revision),
    scene: {
      xaxis: {...axisStyle, title: {text: "X (mm)"}, range: ranges[0]},
      yaxis: {...axisStyle, title: {text: "Y (mm)"}, range: ranges[1]},
      zaxis: {...axisStyle, title: {text: "Z (mm)"}, range: ranges[2]},
      camera: {eye: {x: 1.55, y: -1.75, z: 1.10}},
      aspectmode: "data",
    },
  };
}

function syncCamera(source, linked) {
  source.on("plotly_relayout", change => {
    const camera = change["scene.camera"];
    if (!camera || syncing) return;
    syncing = true;
    Promise.all(linked.filter(view => view !== source).map(view =>
      Plotly.relayout(view, {"scene.camera": camera})
    )).finally(() => { syncing = false; });
  });
}

async function render(next) {
  const freshObject = !plotsReady || state?.object_id !== next.object_id;
  const freshScan = freshObject || state?.frames !== next.frames || state?.status !== next.status ||
    Boolean(state?.grasp) !== Boolean(next.grasp);
  state = next;
  const real = next.mode === "real";
  if (real) {
    document.title = "LockerBot · 실기 트레이 스캔";
    setText(document.querySelector("h1"), "실기 트레이 스캔");
    const caption = document.querySelector("#mesh-title").lastChild;
    if (caption.textContent !== "미확인 물체 사진") caption.textContent = "미확인 물체 사진";
    document.querySelector("#rgb-panel").hidden = false;
    document.querySelector(".comparison-note").lastElementChild.textContent = "3D 화면의 시점이 함께 이동해요 · 추정 메움은 표시용이에요";
    mesh.hidden = true;
    rgb.hidden = !next.crop;
    document.querySelector("#rgb-empty").hidden = Boolean(next.crop);
    if (next.crop && rgb.getAttribute("src") !== next.crop) rgb.src = next.crop;
    if (!next.crop) rgb.removeAttribute("src");
  }

  dot.dataset.state = next.status;
  setText(statusText, labels[next.status]);
  let detail = phases[next.phase] || "";
  if (next.status === "complete") {
    const coverage = next.coverage === null ? "" : " · 관측 추정 " + (next.coverage * 100).toFixed(1) + "%";
    detail = (next.stop_reason === "COVERAGE_SUFFICIENT" ? "복원 기준 충족" : "부분 복원" ) + coverage;
    const g = next.grasp;
    if (g && g.ok) {
      detail += ` · 파지: 닫힘축 ${g.yaw_deg}° · 잡는 폭 ${g.grip_width_mm} mm · 패드 접촉 ${g.pad_area_mm2} mm²`;
    } else if (g) {
      detail += " · " + (graspReasons[g.reason] || "파지를 찾지 못했어요");
    }
  } else if (next.status === "failed") {
    detail = errors[next.result] || "스캔을 완료하지 못했어요. 다시 시작할 수 있어요.";
  }
  setText(phaseText, real ? next.message : detail);
  setText(framesText, "융합 " + next.frames.toLocaleString("ko-KR") + "프레임");
  setText(objectLabel, real ? (next.classification || "D435i 컬러") : (shapes[next.shape] || next.shape) + " · 시드 " + next.seed);
  setText(pointsText, next.cloud.length.toLocaleString("ko-KR") + "점");
  const faceCount = next.surface?.triangles.length || 0;
  setText(facesText, faceCount.toLocaleString("ko-KR") + "면");
  setText(emptyNote, next.status === "scanning" ? "첫 점군을 기다리는 중…" :
    next.status === "ready" ? "스캔을 시작하면 점군이 표시돼요." : "표시할 점군이 없어요.");
  emptyNote.hidden = next.cloud.length > 0;
  surfaceNote.hidden = faceCount > 0;
  const estimatedCount = (next.filled?.estimated || []).reduce((sum, flag) => sum + flag, 0);
  setText(filledText, "추정 " + estimatedCount.toLocaleString("ko-KR") + "면");
  filledNote.hidden = (next.filled?.triangles.length || 0) > 0;
  updateControls();

  if (freshObject) {
    const model = next.object || {vertices: [[-80, -80, -55], [80, 80, 70]]};
    await Promise.all([
      !real && Plotly.react(mesh, [meshTrace(model, "#e4a35c", true), ...graspTraces(next.grasp)],
        layout(model.vertices, next.object_id), chartOptions),
      Plotly.react(cloud, [{
        type: "scatter3d", mode: "markers", ...coordinates(next.cloud), hoverinfo: "skip",
        marker: {color: "#56e6cf", size: 2.7, opacity: 0.96},
      }, ...graspTraces(next.grasp)], layout(model.vertices, next.object_id), chartOptions),
      Plotly.react(surface, [meshTrace(next.surface, "#b8a8ff", false), ...graspTraces(next.grasp)],
        layout(model.vertices, next.object_id), chartOptions),
      Plotly.react(filled, [filledTrace(next.filled), ...graspTraces(next.grasp)],
        layout(model.vertices, next.object_id), chartOptions),
    ]);
    if (!plotsReady) {
      const linked = real ? [cloud, surface, filled] : views;
      linked.forEach(view => syncCamera(view, linked));
      plotsReady = true;
      updateControls();
    }
  } else if (freshScan) {
    const data = coordinates(next.cloud);
    const surfaceData = Object.fromEntries(Object.entries(meshData(next.surface)).map(([key, value]) => [key, [value]]));
    await Promise.all([
      Plotly.restyle(cloud, {x: [data.x], y: [data.y], z: [data.z]}, [0]),
      Plotly.restyle(surface, surfaceData, [0]),
      Plotly.react(filled, [filledTrace(next.filled), ...graspTraces(next.grasp)], filled.layout, chartOptions),
      ...(real ? [cloud, surface] : [mesh, cloud, surface]).map(view =>
        Plotly.restyle(view, graspRestyle(next.grasp), graspIndices(1))),
    ]);
  }
}

function updateControls() {
  const locked = pending || !plotsReady || !state || state.status === "scanning";
  const real = state?.mode === "real";
  newButton.hidden = real;
  newButton.disabled = locked;
  inspectButton.hidden = !real;
  inspectButton.disabled = locked || Boolean(state?.lift_started);
  scanButton.disabled = locked || Boolean(state?.lift_started) || (real && !state?.can_scan);
  liftButton.hidden = !real;
  liftButton.disabled = locked || !state?.can_lift;
}

async function request(path, method = "GET") {
  const response = await fetch(path, {method, cache: "no-store"});
  if (!response.ok) {
    const body = await response.json().catch(() => ({}));
    throw new Error(body.error || "웹 스캔 서버에 연결하지 못했어요.");
  }
  return response.json();
}

function showError(error) {
  setText(errorText, error.message);
  errorText.hidden = false;
}

async function act(path) {
  pending = true;
  requestVersion++;
  updateControls();
  errorText.hidden = true;
  try {
    await render(await request(path, "POST"));
  } catch (error) {
    showError(error);
  } finally {
    pending = false;
    updateControls();
  }
}

async function poll() {
  const version = requestVersion;
  try {
    if (!pending) {
      const snapshot = await request("/api/state");
      if (!pending && version === requestVersion) {
        errorText.hidden = true;
        await render(snapshot);
      }
    }
  } catch (error) {
    if (!pending && version === requestVersion) showError(error);
  } finally {
    setTimeout(poll, state?.status === "scanning" ? 220 : 900);
  }
}

newButton.addEventListener("click", () => act("/api/object"));
inspectButton.addEventListener("click", () => act("/api/inspect"));
scanButton.addEventListener("click", () => act("/api/scan"));
liftButton.addEventListener("click", () => act("/api/lift"));
poll();
