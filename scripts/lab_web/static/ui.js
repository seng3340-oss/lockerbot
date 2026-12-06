"use strict";
/* LockerBot 출입 단말(/)과 관리자 HMI(/admin). 화면 상태는 /api/state에서 읽는다. */
const $ = id => document.getElementById(id);
const IS_ADMIN = location.pathname === "/admin";
const SUFFIX = IS_ADMIN ? "?admin=1" : "";
const LABEL = {in: "출근", out: "외출", off: "퇴근", na: "기록 없음"};
const STATUS = {present: "in", away: "out", off: "off", unknown: "na"};
const CAMERA_PHASES = ["waking", "face", "intent", "card", "consent", "card_pose", "card_retry"];
const BOX_PHASES = ["face", "card", "card_retry"];
const ROBOT = {starting: "준비 중", idle: "호출 대기", waking: "얼굴 확인", face: "얼굴 확인", intent: "용건 확인", card: "출입증 확인",
  consent: "출입증 확인", card_pose: "출입증 확인", card_retry: "출입증 재탐지", working: "작업 중", done: "작업 완료", unsupported: "호출 대기", error: "점검 필요"};
const DRAWER = {idle: "대기", unavailable: "사용 중", opening: "여는 중", viewing: "내부 확인 중", inspecting: "물품 살펴보기 중", closing: "닫는 중", fault: "점검 필요"};
// const TASK_LABEL = {CHECK_IN: "출근", RETURN: "복귀"};
const TASK_LABEL = {CHECK_IN: "출근", RETURN: "복귀", GO_OUT: "외출", CHECK_OUT: "퇴근", RETRIEVE_ITEMS: "물품 반환"};

const ICON = {
  mic: '<rect x="9" y="2" width="6" height="12" rx="3"/><path d="M19 10v1a7 7 0 0 1-14 0v-1M12 18v4"/>',
  cam: '<path d="M14.5 4h-5L7 7H4a2 2 0 0 0-2 2v9a2 2 0 0 0 2 2h16a2 2 0 0 0 2-2V9a2 2 0 0 0-2-2h-3z"/><circle cx="12" cy="13" r="3"/>',
  lock: '<rect x="3" y="11" width="18" height="11" rx="2"/><path d="M7 11V7a5 5 0 0 1 10 0v4"/>',
  unlock: '<rect x="3" y="11" width="18" height="11" rx="2"/><path d="M7 11V7a5 5 0 0 1 9.9-1"/>',
  check: '<path d="M20 6 9 17l-5-5"/>',
  x: '<path d="M18 6 6 18M6 6l12 12"/>',
  arrow: '<path d="M5 12h14M13 6l6 6-6 6"/>',
  inbox: '<path d="M12 3v12M7 10l5 5 5-5M4 20h16"/>',
  scan: '<path d="M3 7V5a2 2 0 0 1 2-2h2M17 3h2a2 2 0 0 1 2 2v2M21 17v2a2 2 0 0 1-2 2h-2M7 21H5a2 2 0 0 1-2-2v-2M7 12h10"/>',
  box: '<rect x="2" y="3" width="20" height="5" rx="1"/><path d="M4 8v11a2 2 0 0 0 2 2h12a2 2 0 0 0 2-2V8M10 12h4"/>',
  robot: '<rect x="4" y="8" width="16" height="12" rx="3"/><path d="M12 4v4M9 14h.01M15 14h.01"/>'
};
/* 상태 표식: 채움 = 출근, 반쪽 = 외출, 링 = 퇴근, 점선 링 = 기록 없음 (색만으로 구분하지 않는다) */
const MARK = {
  in: '<circle cx="8" cy="8" r="5.5" fill="currentColor"/>',
  out: '<circle cx="8" cy="8" r="5" fill="none" stroke="currentColor" stroke-width="1.5"/><path d="M8 2.5a5.5 5.5 0 0 0 0 11z" fill="currentColor"/>',
  off: '<circle cx="8" cy="8" r="5" fill="none" stroke="currentColor" stroke-width="1.75"/>',
  na: '<circle cx="8" cy="8" r="5" fill="none" stroke="currentColor" stroke-width="1.5" stroke-dasharray="2.4 2.2"/>'
};

function h(tag, props, ...kids) {
  const node = document.createElement(tag);
  for (const [key, value] of Object.entries(props || {})) {
    if (value == null || value === false) continue;
    if (key === "class") node.className = value;
    else if (key.startsWith("on")) node[key] = value;
    else node.setAttribute(key, value === true ? "" : value);
  }
  for (const kid of kids.flat()) if (kid != null && kid !== false) node.append(kid.nodeType ? kid : document.createTextNode(String(kid)));
  return node;
}
function svg(viewBox, className, inner) {
  const wrap = document.createElement("template");  // inner is one of the constants above, never data
  wrap.innerHTML = `<svg class="${className}" viewBox="${viewBox}" aria-hidden="true">${inner}</svg>`;
  return wrap.content.firstChild;
}
const ic = (name, extra = "") => svg("0 0 24 24", ("i " + extra).trim(), ICON[name]);
const mk = status => svg("0 0 16 16", "mk", MARK[status]);
const tone = status => h("span", {class: "tone", "data-s": status}, mk(status), LABEL[status]);
const hm = date => String(date.getHours()).padStart(2, "0") + ":" + String(date.getMinutes()).padStart(2, "0");

/* ---------------- runtime state ---------------- */
let model = null;          // last /api/state
let online = false;
let mic = null, micBusy = false, micError = "";
const LOCAL_MIC = () => model?.mic === "local";
let spokenNotice = null;
let speechPlayback = null;
const sigs = {};           // per-view render signatures: rebuild the DOM only when the data changed
const changed = {};        // person id -> expiry time of the "just changed" outline
let lastPeople = null;
let sessionFrom = null;    // attendance status when the current visitor was recognised
const local = {
  floor: null, closed: false, log: [], prev: null, note: "",
  unknownId: null, cloudCam: {yaw: 0.65, pitch: 0.45, zoom: 1.0}, cloudPoints: [],
};

const same = (key, value) => {
  const next = JSON.stringify(value);
  if (sigs[key] === next) return true;
  sigs[key] = next;
  return false;
};
const personOf = (m, id) => (m.people || []).find(p => p.id === id);

function steps(list, at) {
  if (same("steps", [list, at])) return;
  $("flow").replaceChildren(...list.map((title, i) => h("li", {class: i < at ? "done" : i === at ? "on" : "", "aria-current": i === at ? "step" : null},
    h("span", {class: "n"}, i < at ? ic("check") : String(i + 1)), title)));
}

/* ---------------- shared pieces ---------------- */
function badge(person, opts = {}) {
  const status = STATUS[person.status] || "na";
  const photo = h("div", {class: "ph"});
  const initial = () => photo.replaceChildren(h("span", {class: "init"}, person.name.slice(0, 1)));
  if (person.photo) {
    const img = h("img", {alt: person.name + " 출입증 사진", src: "/portraits/" + person.id + ".jpg", width: 258, height: 344});
    img.onerror = initial;
    photo.append(img);
  } else initial();
  return h("article", {class: "badge" + (opts.mini ? " mini" : "") + (opts.changed ? " changed" : ""), "data-s": status},
    h("span", {class: "slit"}), photo,
    h("div", {class: "nm"}, h("b", {}, person.name)),
    h("div", {class: "band"}, mk(status), h("span", {}, LABEL[status]), person.time ? h("time", {}, person.time) : null));
}

function renderRoster(m) {
  const people = m.people || [];
  const now = Date.now();
  if (lastPeople) for (const p of people) {
    const before = lastPeople.find(q => q.id === p.id);
    if (before && (before.status !== p.status || before.time !== p.time)) changed[p.id] = now + 4000;
  }
  lastPeople = people;
  const marked = people.filter(p => changed[p.id] > now).map(p => p.id);
  if (!same("roster", [people, marked, m.records])) {
    $("roster").replaceChildren(...people.map(p => h("li", {}, badge(p, {changed: marked.includes(p.id)}))));
    const count = {in: 0, out: 0, off: 0, na: 0};
    people.forEach(p => count[STATUS[p.status] || "na"]++);
    $("counts").replaceChildren(...["in", "out", "off", "na"].filter(k => k !== "na" || count.na)
      .map(k => h("span", {"data-s": k}, mk(k), `${LABEL[k]} ${count[k]}`)));
  }
  if (marked.length) setTimeout(() => render(), 4100);
}

/* ---------------- header ---------------- */
function renderHeader(m) {
  const chips = [];
  if (!online) chips.push(h("span", {class: "chip off"}, "연결 끊김"));
  const drawer = m.drawer;
  if (m.level && ["opening", "viewing", "closing", "inspecting"].includes(drawer)) {
    const label = m.level === "unknown"
      ? (drawer === "inspecting" ? "미인증 물품 살펴보기 중" : drawer === "opening" ? "미인증 보관함 이동 중" : drawer === "closing" ? "복귀 중" : "미인증 보관함 확인 중")
      : `보관함 ${m.level}층 ${drawer === "opening" ? "여는 중" : drawer === "closing" ? "닫는 중" : "열림"}`;
    chips.push(h("span", {class: "chip warn"}, ic("unlock"), label));
  }
  if (!same("stat", chips.map(c => c.textContent))) $("stat").replaceChildren(...chips);
  $("warnDot").classList.toggle("on", Boolean(m.level) && ["opening", "viewing", "closing", "inspecting"].includes(drawer));
}

/* ---------------- wait ---------------- */
function renderWait(m) {
  steps(["호출", "얼굴 확인", "용건·출입증 확인", "수납"], 0);
  const listening = Boolean(mic) && online && m.phase === "idle";
  const phase = m.phase;
  $("bars").classList.toggle("idle", !listening);
  const status = !online ? "실행 노트북과의 연결을 확인해 주세요."
    : phase === "error" ? "운영 프로그램을 다시 시작해 주세요."
    : phase === "starting" ? (mic ? "로봇이 준비 중이에요. 준비되면 호출을 들어요." : "로봇이 준비 중이에요.")
    : mic ? "" : micError || (LOCAL_MIC() ? "소리를 켜면 호출을 기다려요." : "마이크를 켜면 호출을 기다려요.");
  const text = $("mic-status");
  text.textContent = status;
  text.hidden = !status;
  text.className = !online || !mic ? "warn" : "";
  const button = $("microphone");
  button.hidden = Boolean(mic);
  button.textContent = LOCAL_MIC() ? "소리 켜기" : "마이크 켜기";
  button.disabled = micBusy || !online || phase === "error";

  const rows = [LOCAL_MIC() ? ["노트북 마이크", ic("mic"), mic ? "듣는 중" : "소리 꺼짐", !mic]
      : ["마이크", ic("mic"), mic ? "켜짐" : "꺼짐", !mic],
    ["실행 노트북", ic("robot"), online ? "연결됨" : "끊김", !online],
    ["로키", ic("robot"), ROBOT[phase] || phase, phase === "error"]];
  if (m.drawer && m.drawer !== "unavailable") for (const level of [1, 2]) {
    const state = m.drawer === "fault" ? "점검 필요" : m.level === level && ["opening", "viewing", "closing"].includes(m.drawer)
      ? (m.drawer === "opening" ? "여는 중" : m.drawer === "closing" ? "닫는 중" : "열림") : "닫힘";
    rows.push([`보관함 ${level}층`, ic(state === "열림" || state === "여는 중" ? "unlock" : "lock"), state, state === "점검 필요"]);
  }
  if (!same("devs", [rows.map(r => r.filter(x => typeof x === "string")), online])) {
    $("devs").replaceChildren(...rows.map(([name, icon, value, warn]) => h("div", {}, h("dt", {}, name), h("dd", {class: warn ? "warn" : ""}, icon, value))));
  }
  const cap = $("log-cap");
  cap.textContent = m.records === "ok" ? "출입 기록 기준" : "";
  if (!same("log", [m.log, m.records])) {
    const note = text => h("tr", {class: "none"}, h("td", {colspan: 3}, text));
    $("logt").replaceChildren(...((m.log || []).length ? m.log.map(r => h("tr", {}, h("td", {}, r.t), h("td", {}, r.name), h("td", {}, tone(STATUS[r.status] || "na"))))
      : [note(m.records === "none" ? "출입 기록 파일이 아직 없어요." : m.records === "error" ? "출입 기록을 읽지 못했어요. 확인할 수 없어요." : "오늘 처리한 내역이 없어요.")]));
  }
}

/* ---------------- camera ---------------- */
// const frames = {tablet: null, drawer: null};
const frames = {tablet: null, drawer: null, task: null, inspect: null, hand: null};
const frameUrls = {tablet: null, drawer: null, task: null, inspect: null, hand: null};
function revokeFrame(slot) {
  if (frameUrls[slot]) { URL.revokeObjectURL(frameUrls[slot]); frameUrls[slot] = null; }
}
function coverBoxes(img, host, boxes) {
  const cw = host.clientWidth, ch = host.clientHeight, nw = img.naturalWidth, nh = img.naturalHeight;
  // const scale = Math.max(cw / nw, ch / nh), width = nw * scale, height = nh * scale;
  // 서랍 점검 영상은 object-fit:contain(전체가 보임), 단말 영상은 cover(꽉 채움)
  const fit = host.dataset.fit === "contain" ? Math.min : Math.max;
  const scale = fit(cw / nw, ch / nh), width = nw * scale, height = nh * scale;
  const left = (cw - width) / 2, top = (ch - height) / 2;
  // host.replaceChildren(...boxes.map(({name, known, xyxy: [x1, y1, x2, y2]}) => {
  //   const box = h("div", {class: "facebox", "data-f": known ? "ok" : "scan"},
  //     h("span", {class: "tag"}, known ? ic("check") : null, known ? name : "인식 중"));
  host.replaceChildren(...boxes.map(({name, known, kind, xyxy: [x1, y1, x2, y2]}) => {
    const item = kind === "item";  // 물품 인식 박스: 이름과 신뢰도만
    const box = h("div", {class: "facebox", "data-f": item ? "item" : known ? "ok" : "scan"},
      h("span", {class: "tag"}, known && !item ? ic("check") : null, known ? name : "인식 중"));
    Object.assign(box.style, {left: left + width * x1 + "px", top: top + height * y1 + "px", width: width * (x2 - x1) + "px", height: height * (y2 - y1) + "px"});
    return box;
  }));
}
/* 이미지를 먼저 해독한 뒤 영상과 박스를 함께 바꿔 둘이 어긋나지 않게 한다. */
function showFrame(slot, key, url, imgId, hostId, boxes, onState) {
  const img = $(imgId);
  if (!img) { frames[slot] = null; revokeFrame(slot); onState(false); return; }  // the picture element exists only while a floor is open
  if (!key) {
    frames[slot] = null;
    if (!img.hidden) { img.hidden = true; img.removeAttribute("src"); }
    revokeFrame(slot);
    if (hostId) $(hostId).replaceChildren();
    onState(false);
    return;
  }
  if (frames[slot] === key) {
    if (hostId && !img.hidden && img.naturalWidth) coverBoxes(img, $(hostId), boxes);
    return;
  }
  frames[slot] = key;
  fetch(url).then(response => {
    if (!response.ok) throw new Error("frame");
    return response.blob();
  }).then(blob => {
    if (frames[slot] !== key) return;
    const objUrl = URL.createObjectURL(blob);
    const next = new Image();
    next.onload = () => {
      if (frames[slot] !== key) { URL.revokeObjectURL(objUrl); return; }
      revokeFrame(slot);
      frameUrls[slot] = objUrl;
      img.src = objUrl;
      img.hidden = false;
      if (hostId) coverBoxes(next, $(hostId), boxes);
      onState(true, next);
    };
    next.onerror = () => {
      URL.revokeObjectURL(objUrl);
      if (frames[slot] === key) { frames[slot] = null; onState(false); }
    };
    next.src = objUrl;
  }).catch(() => { if (frames[slot] === key) { frames[slot] = null; onState(false); } });
}

function renderFeed(m) {
  const phase = m.phase, person = personOf(m, m.user), name = person ? person.name : "";
  const cardFlow = m.task !== "RETURN";
  const at = {waking: 1, face: 1, intent: 2, card: 2, consent: 2, card_pose: 2, card_retry: 2}[phase];
  steps(["호출", "얼굴 확인", "용건·출입증 확인", "수납"], at);
  if (m.user && sessionFrom === null) sessionFrom = person ? STATUS[person.status] : "na";

  const cam = $("cam");
  const drawBoxes = BOX_PHASES.includes(phase);
  cam.dataset.boxKind = phase === "face" ? "face" : "card";
  const key = m.camera ? String(m.frame) : null;
  const url = "/api/frame?frame=" + key;
  showFrame("tablet", key, url, "shot", "faceHost", drawBoxes ? m.boxes : [], (ok, img) => {
    cam.dataset.has = String(ok);
    $("camLive").hidden = !ok;
    $("camInfo").textContent = ok && img ? `로봇 카메라 ${img.naturalWidth}×${img.naturalHeight}` : "로봇 카메라";
  });
  if (!drawBoxes) $("faceHost").replaceChildren();
  $("cam-empty").textContent = phase === "waking" ? "카메라를 켜는 중" : "카메라 영상 연결 중";
  $("camCap").textContent = {waking: "카메라를 켜는 중", face: "얼굴 확인 중", intent: "얼굴 확인 완료", card: "출입증을 기다리는 중",
    consent: "출입증 확인 완료", card_pose: "출입증을 고정하는 중", card_retry: "출입증을 다시 찾는 중"}[phase];

  const msg = {
    waking: ["카메라를 바라봐 주세요", "카메라가 켜지고 있어요"],
    face: ["얼굴을 확인하는 중", "잠시 그대로 계세요"],
    intent: [`${name} 님으로 확인했습니다`, "어떤 일로 오셨는지 말씀해 주세요"],
    card: ["출입증을 보여 주세요", "카메라 쪽으로 카드를 들어 주세요"],
    consent: ["출입증이 일치합니다", ""],
    card_pose: ["출입증을 기울여 주세요", "카드를 로봇 방향으로 기울여 고정하고 손을 빼 주세요"],
    card_retry: ["출입증을 다시 보여 주세요", "카드가 보이도록 위치를 조금 바꿔 고정해 주세요"]
  }[phase];
  const spoken = m.message || msg[1] || "";
  $("msg").textContent = msg[0];
  const say = $("say");
  say.hidden = !spoken;
  if (!same("say", spoken)) say.replaceChildren(h("small", {}, "로봇 안내"), spoken);

  const order = CAMERA_PHASES.indexOf(phase);
  const row = (label, state, detail) => ({label, state, detail});
  const rows = [row("얼굴 일치", phase === "waking" ? "wait" : phase === "face" ? "run" : "ok", phase === "waking" ? "대기" : phase === "face" ? "등록 얼굴과 비교" : name)];
  if (order >= CAMERA_PHASES.indexOf("intent")) {
    const spoken = m.task ? TASK_LABEL[m.task] : null;
    rows.push(row("용건 확인", phase === "intent" && !spoken ? "run" : "ok", spoken || "말씀을 듣는 중"));
  }
  if (cardFlow && m.task && order >= CAMERA_PHASES.indexOf("card")) {
    rows.push(row("출입증 일치", phase === "card" ? "run" : "ok", phase === "card" ? "카드를 읽는 중" : name));
    if (order >= CAMERA_PHASES.indexOf("consent")) rows.push(row("보관 동의", phase === "consent" ? "run" : "ok", phase === "consent" ? "답을 듣는 중" : "동의함"));
  }
  if (!same("checks", rows)) {
    $("checks").replaceChildren(...rows.map(r => h("li", {"data-c": r.state}, h("span", {class: "bx"}, ic("check")), h("span", {class: "lb"}, r.label), h("span", {class: "dt"}, r.detail))));
  }

  // speech path: show when the robot is listening, and warn when the tablet microphone is off
  const talk = $("talk");
  const listening = m.listening === "reply";
  // The slot always takes its space (fixed height); only its visibility changes, so nothing below it moves.
  talk.className = "talk" + (listening ? " on" : "") + (listening && !mic ? " warn" : "");
  if (listening && !same("talk", [listening, Boolean(mic)])) {
    talk.replaceChildren(...([h("span", {class: "bars", "aria-hidden": "true"}, ...Array.from({length: 14}, (_, i) => h("i", {style: `--d:${(-(i * .41) % 1.8).toFixed(2)}s`}))),
      h("span", {}, mic ? "지금 말씀하세요" : LOCAL_MIC() ? "‘소리 켜기’를 눌러 주세요" : "‘마이크 켜기’를 눌러 주세요")]));
  }

  // approved list of what can be said in the user's current state; display only — chosen by voice
  if (phase === "intent" && !same("acts", [person && person.status])) {
    const current = person ? STATUS[person.status] : "na";
    const options = current === "in"
      ? [
          {s: "item", icon: () => ic("box"), label: "물품 반환", info: "요청한 물품만 꺼내 드려요"},
          {s: "out", icon: () => mk("out"), label: "외출", info: "말씀한 물품을 꺼내 드려요"},
          {s: "off", icon: () => mk("off"), label: "퇴근", info: "보관한 물품과 출입증을 꺼내 드려요"}
        ]
      : current === "out"
      ? [
          {s: "in", icon: () => mk("in"), label: "복귀", info: "외출 후 복귀 및 물품을 보관해요"},
          {s: "item", icon: () => ic("box"), label: "물품 반환", info: "요청한 물품만 꺼내 드려요"}
        ]
      : [{s: "in", icon: () => mk("in"), label: "출근", info: "출입증과 맡길 물품을 보관해요"}];
    $("acts").replaceChildren(...options.map(o => h("div", {class: "act static", "data-s": o.s}, o.icon(), h("b", {}, o.label), h("small", {}, o.info))));
  } else if (phase !== "intent") { $("acts").replaceChildren(); sigs.acts = null; }
}

/* ---------------- task ---------------- */
const STATIONS = [
  {n: "인수", ico: "inbox", how: "출입증을 받아 카드 꽂이에 보관", wait: "앞 단계가 끝나면 시작합니다", run: "로키가 출입증을 받는 중", done: "출입증을 보관했습니다", now: "출입증을 받는 중이에요", tip: "손을 빼고 잠시 기다려 주세요"},
  {n: "스캔", ico: "scan", how: "트레이의 물품을 카메라로 확인", wait: "앞 단계가 끝나면 시작합니다", run: "트레이를 확인하는 중", done: "물품 확인을 마쳤습니다", now: "트레이를 확인하는 중이에요", tip: "맡길 물품은 트레이에 둔 채 기다려 주세요"},
  {n: "수납", ico: "box", how: "물품을 서랍에 넣기", wait: "앞 단계가 끝나면 시작합니다", run: "로키가 서랍에 넣는 중", done: "수납 단계를 마쳤습니다", now: "로키가 서랍에 넣는 중이에요", tip: "다음 단계는 자동으로 이어집니다"}
];
// 외출·퇴근(물품 반환): 트레이 확인 -> 서랍에서 꺼내기 -> (퇴근) 출입증
const DEPARTURE_STATIONS = [
  {n: "트레이 확인", ico: "scan", how: "물품을 놓을 자리를 카메라로 확인", wait: "앞 단계가 끝나면 시작합니다", run: "트레이를 확인하는 중", done: "트레이 확인을 마쳤습니다", now: "트레이를 확인하는 중이에요", tip: "트레이를 비워 두고 잠시 기다려 주세요"},
  {n: "꺼내기", ico: "box", how: "서랍에서 물품을 꺼내 트레이에 놓기", wait: "앞 단계가 끝나면 시작합니다", run: "로키가 서랍에서 꺼내는 중", done: "물품을 트레이에 놓았습니다", now: "로키가 서랍에서 물품을 꺼내는 중이에요", tip: "로봇이 움직이는 동안 트레이에 손을 넣지 마세요"},
  {n: "출입증", ico: "inbox", how: "카드 꽂이의 출입증을 트레이에 놓기", wait: "앞 단계가 끝나면 시작합니다", run: "로키가 출입증을 꺼내는 중", done: "출입증을 트레이에 놓았습니다", now: "로키가 출입증을 꺼내는 중이에요", tip: "다 끝나면 트레이에서 가져가 주세요"}
];
const DEPARTING = task => task === "GO_OUT" || task === "CHECK_OUT" || task === "RETRIEVE_ITEMS";
function taskIndex(m) {
  if (m.phase === "done") return 3;
  if (DEPARTING(m.task)) return {scan: 0, drawer_open: 1, store: 1, drawer_close: 1, badge: 2}[m.step] ?? 0;
  return {badge: 0, scan: 1, store: 2, drawer_open: 2, drawer_close: 2, unknown_scan: 2, unknown_store: 2}[m.step] ?? (m.task === "RETURN" ? 1 : 0);
}
function renderTask(m) {
  const person = personOf(m, m.user);
  if (!person) return;
  const done = m.phase === "done", at = taskIndex(m), isReturn = m.task === "RETURN";
  const departing = DEPARTING(m.task), ST = departing ? DEPARTURE_STATIONS : STATIONS;
  const work = departing ? 1 : 2;  // 서랍 작업(열기·넣기/꺼내기·닫기)을 보여 주는 단계
  const label = TASK_LABEL[m.task] || "처리";
  // steps(["호출", "얼굴 확인", "용건·출입증 확인", "수납"], done ? 4 : 3);
  // const to = "in";
  steps(departing ? ["호출", "얼굴 확인", "용건 확인", "꺼내기"] : ["호출", "얼굴 확인", "용건·출입증 확인", "수납"], done ? 4 : 3);
  const isRetrieve = m.task === "RETRIEVE_ITEMS";
  const currentStatus = person ? STATUS[person.status] : "na";
  const to = isRetrieve ? (sessionFrom || currentStatus) : ({GO_OUT: "out", CHECK_OUT: "off"}[m.task] || "in");
  const from = sessionFrom;
  const levelText = m.active_level ? m.active_level + "층 " : "";
  // const detail = {drawer_open: `${levelText}서랍을 여는 중`, drawer_close: `${levelText}서랍을 닫는 중`, store: `${levelText}서랍에 넣는 중`}[m.step];
  const detail = {drawer_open: `${levelText}서랍을 여는 중`, drawer_close: `${levelText}서랍을 닫는 중`,
    store: departing ? `${levelText}서랍에서 꺼내는 중` : `${levelText}서랍에 넣는 중`,
    unknown_scan: "미인증 물체 3D 스캔 중", unknown_store: "미인증 물체 별도 보관함에 적재 중"}[m.step];
  // const head = [done, person.name, person.photo, label, from, isReturn];
  const head = [done, person.name, person.photo, label, from, isReturn, m.task];
  if (!same("thead", head)) {
    $("thead").replaceChildren(badge(person, {mini: true}), h("div", {class: "who"}, h("h1", {}, `${person.name} 님 ${label} 처리`),
      // h("p", {}, isReturn ? "물품을 서랍에 보관합니다" : "출입증은 카드 꽂이에, 맡길 물품은 서랍에 보관합니다")),
      h("p", {}, isRetrieve ? "출입 상태 변경 없이 요청하신 물품만 트레이에 꺼내 드립니다"
        : m.task === "GO_OUT" ? "말씀하신 물품을 트레이에 꺼내 드립니다" : m.task === "CHECK_OUT" ? "보관한 물품과 출입증을 트레이에 꺼내 드립니다"
        : isReturn ? "물품을 서랍에 보관합니다" : "출입증은 카드 꽂이에, 맡길 물품은 서랍에 보관합니다")),
      h("div", {class: "chg"}, !isRetrieve && from ? [tone(from), ic("arrow")] : null, tone(to)));
    // $("stns").replaceChildren(...STATIONS.map((s, i) => h("div", {class: "stn", id: "stn" + i},
    $("stns").replaceChildren(...ST.map((s, i) => h("div", {class: "stn", id: "stn" + i},
      h("div", {class: "sh"}, ic(s.ico), h("b", {}, `${i + 1}. ${s.n}`), h("span")), h("p"), h("div", {class: "how"}, s.how), h("div", {class: "bar2"}, h("i")))));
    sigs.stn = null;
  }
  // const states = STATIONS.map((_, i) => isReturn && i === 0 ? "skip" : i < at ? "done" : i === at ? "run" : "wait");
  // if (!same("stn", [states, detail, m.step])) STATIONS.forEach((s, i) => {
  const skipped = i => departing ? (m.task === "GO_OUT" || isRetrieve) && i === 2 : isReturn && i === 0;
  const states = ST.map((_, i) => skipped(i) ? "skip" : i < at ? "done" : i === at ? "run" : "wait");
  if (!same("stn", [states, detail, m.step, m.task])) ST.forEach((s, i) => {
    const el = $("stn" + i), st = states[i];
    el.dataset.s = st;
    el.querySelector(".sh span").textContent = {done: "완료", run: "진행 중", wait: "대기", skip: "생략"}[st];
    // el.querySelector("p").textContent = st === "done" ? s.done : st === "run" ? (i === 2 && detail ? detail : s.run) : st === "skip" ? "복귀는 출입증을 받지 않아요" : s.wait;
    el.querySelector("p").textContent = st === "done" ? s.done : st === "run" ? (i === work && detail ? detail : s.run)
      : st === "skip" ? (isRetrieve ? "물품 반환 때는 출입증을 계속 보관해요" : departing ? "외출 때는 출입증을 계속 보관해요" : "복귀는 출입증을 받지 않아요") : s.wait;
    el.querySelector(".bar2 i").className = st === "run" ? "pulse" : "";
  });
  // 서랍·트레이 관측/스캔 중: 카메라와 물품 박스(m.scan 이 있을 때만, 끝나면 몇 초 뒤 내려감)
  const scanning = !!m.scan && m.camera;
  showFrame("task", scanning ? String(m.frame) : null, "/api/frame?frame=" + m.frame, "tcam-img", "tcam-boxes", m.boxes || [], ok => {
    $("tcam").hidden = !ok;
  });
  $("tcamCap").textContent = {"서랍 관측": "서랍 안을 확인하는 중", "물품 스캔": "물품을 확인하는 중"}[m.scan] || "로봇 카메라";
  const track = document.querySelector(".track");
  const activeSlots = ST.map((_, i) => i).filter(i => !skipped(i));
  const fallbackSlot = activeSlots.length ? activeSlots[activeSlots.length - 1] : 0;
  const slot = activeSlots.includes(at) ? at : at >= ST.length ? fallbackSlot : (activeSlots.find(i => i >= at) ?? fallbackSlot);
  $("tok").style.transform = `translateX(${(((slot + .5) / 3) * track.clientWidth).toFixed(0)}px)`;
  const now = $("now");
  // if (!same("now", [done, at, detail, m.message])) {
  //   const lead = done ? "모두 마쳤습니다" : `${at + 1}/3 ${STATIONS[at].now}`;
  if (!same("now", [done, at, detail, m.message, m.task])) {
    const lead = done ? "모두 마쳤습니다" : `${at + 1}/3 ${ST[at].now}`;
    // the robot's last spoken line is only current before the drawer work starts
    // const line = done ? m.message : at < 2 ? m.message : "";
    // now.replaceChildren(lead, h("small", {}, line || detail || STATIONS[at].tip));
    const line = done ? m.message : at < work ? m.message : "";
    now.replaceChildren(lead, h("small", {}, line || detail || ST[at].tip));
  }
  const ret = $("treturn");
  const sec = done && typeof m.return_in === "number" ? m.return_in : null;
  ret.hidden = !done;
  if (done && !same("treturn", sec)) {
    ret.replaceChildren(...(sec === null ? ["잠시 뒤 처음 화면으로 돌아갑니다"] : [h("b", {}, String(sec)), "초 후 처음 화면으로 돌아갑니다"]));
  } else if (!done) sigs.treturn = null;
  if (!same("tfoot", [done, person.name, person.time, label])) {
    $("tfoot").replaceChildren(h("div", {class: "res"}, done ? `${person.name} 님 ${label} 처리 완료` : `${label} 처리 중`,
      done && !person.time ? null : h("small", {}, done ? `${person.time} 기록` : `${person.name} 님의 요청을 순서대로 처리합니다`)));
  }
}

function renderNote(m) {
  const bad = m.phase === "error";
  steps(["호출", "얼굴 확인", "용건·출입증 확인", "수납"], bad ? 3 : 2);
  $("v-note").className = "view" + (bad ? " bad" : "");
  if (!same("note", [m.phase, m.message])) $("v-note").replaceChildren(
    h("div", {class: "big"}, bad ? "작업이 중단됐어요" : "아직 연결되지 않은 업무예요"),
    h("p", {}, m.message || (bad ? "실행 노트북에서 상태를 확인해 주세요." : "처음 화면으로 돌아갑니다.")));
}

/* ---------------- locker (관리자 HMI) ---------------- */
function targetTitle(target) {
  return target === "unknown" ? "미인증 보관함" : `${target}층`;
}
function drawerReason(m) {
  if (!online) return "실행 노트북과의 연결을 확인해 주세요.";
  if (m.drawer === "fault") return "작업이 멈췄어요. 실제 서랍과 로봇 상태를 확인해 주세요.";
  if (m.drawer === "unavailable") return m.phase === "idle" ? "관리자 기능이 꺼져 있어요. 실행할 때 --ui-admin 을 지정하세요."
    : m.phase === "starting" ? "로봇이 준비 중이에요." : "로봇이 작업 중이라 지금은 점검할 수 없어요.";
  return "";
}
function inventoryView(m, level) {
  const inv = m.inventory;
  const title = h("h2", {}, `${level}층 보관 물품`);
  if (!inv) return h("div", {class: "inventory"}, title, h("p", {class: "inventory-empty"}, "보관 기록을 불러오는 중이에요."));
  if (inv.state !== "ok") return h("div", {class: "inventory"}, title, h("p", {class: "inventory-bad"}, "보관 기록을 확인할 수 없어요",
    h("small", {}, inv.reason === "none" ? "기록 파일이 아직 없어요. 빈 서랍이라는 뜻이 아니에요." : "기록을 읽는 중 오류가 났어요. 빈 서랍이라는 뜻이 아니에요.")));
  return h("div", {class: "inventory"}, title,
    inv.items.length ? h("ul", {}, ...inv.items.map(r => h("li", {class: "inventory-row"}, h("b", {}, r.owner), h("span", {}, r.item),
      h("span", {class: "inventory-state" + (r.status === "unknown" ? " unknown" : "")}, r.status === "unknown" ? "위치 확인 필요" : "보관 중"))))
      : h("p", {class: "inventory-empty"}, "기록상 보관 중인 물품이 없어요."),
    inv.other ? h("p", {class: "inventory-note"}, `층을 알 수 없는 보관 기록 ${inv.other}건은 이 목록에 넣지 않았어요.`) : null);
}
function cameraView(level) {
  const isUnknown = level === "unknown";
  const body = h("div", {class: "drawer-preview"}, h("img", {class: "live-img", id: "drawer-video", alt: isUnknown ? "미인증 물체 보관함 수직 RGB 카메라 영상" : `${level}층 서랍 내부 실시간 영상`, hidden: true}),
    isUnknown ? null : h("div", {class: "drawer-boxes", id: "drawer-boxes", "data-fit": "contain"}),
    h("p", {class: "live-note", id: "drawer-note"}, "카메라 영상 연결 중"));
  return h("figure", {class: "drawer-camera"}, h("figcaption", {}, isUnknown ? "보관함 상공 수직 RGB 카메라" : `${level}층 내부 카메라`,
    h("span", {class: "live", id: "drawer-live", hidden: true}, h("i"), "실시간")), body);
}
function outlineSvg(outlineMm, dimsMm) {
  if (!outlineMm || outlineMm.length < 3) {
    return h("p", {class: "unk-empty"}, "저장된 외곽선 데이터가 없어요.");
  }
  const xs = outlineMm.map(p => p[0]), ys = outlineMm.map(p => p[1]);
  const minX = Math.min(...xs), maxX = Math.max(...xs), minY = Math.min(...ys), maxY = Math.max(...ys);
  const span = Math.max(maxX - minX, maxY - minY, 20);
  const cx = (minX + maxX) / 2, cy = (minY + maxY) / 2;
  const pad = span * 0.22;
  const size = span + pad * 2;
  const mapX = x => ((x - (cx - size / 2)) / size) * 200;
  const mapY = y => 200 - ((y - (cy - size / 2)) / size) * 200;
  const pts = outlineMm.map(([x, y]) => `${mapX(x).toFixed(1)},${mapY(y).toFixed(1)}`).join(" ");
  const ns = "http://www.w3.org/2000/svg";
  const el = (tag, attrs) => {
    const node = document.createElementNS(ns, tag);
    for (const [k, v] of Object.entries(attrs)) node.setAttribute(k, String(v));
    return node;
  };
  const root = el("svg", {class: "unk-outline-svg", viewBox: "0 0 200 200", role: "img", "aria-label": "스캔 물품 2D 외곽선"});
  for (const pos of [40, 100, 160]) {
    root.append(el("line", {x1: pos, y1: 8, x2: pos, y2: 192, stroke: "rgba(31,53,80,.10)", "stroke-width": pos === 100 ? 1.2 : 0.8}));
    root.append(el("line", {x1: 8, y1: pos, x2: 192, y2: pos, stroke: "rgba(31,53,80,.10)", "stroke-width": pos === 100 ? 1.2 : 0.8}));
  }
  root.append(el("polygon", {points: pts, fill: "rgba(33,94,152,.14)", stroke: "#215E98", "stroke-width": 2.4, "stroke-linejoin": "round"}));
  const dimsText = dimsMm && dimsMm.length >= 2 ? `${dimsMm[0]} × ${dimsMm[1]} mm` : "";
  return h("div", {class: "unk-outline-wrap"}, root, dimsText ? h("span", {class: "unk-dim-tag"}, dimsText) : null);
}
function drawPointCloud3D(canvas, points) {
  if (!canvas) return;
  const rect = canvas.getBoundingClientRect();
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = Math.max(180, Math.round(rect.width || canvas.clientWidth || 260));
  const hgt = Math.max(140, Math.round(rect.height || canvas.clientHeight || 190));
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(hgt * dpr)) {
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(hgt * dpr);
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.fillStyle = "#162630";
  ctx.fillRect(0, 0, w, hgt);
  if (!points || !points.length) {
    ctx.fillStyle = "#9bb3c2";
    ctx.font = "13px sans-serif";
    ctx.textAlign = "center";
    ctx.fillText("저장된 3D 점군이 없어요", w / 2, hgt / 2);
    return;
  }
  let cx = 0, cy = 0, cz = 0, minZ = Infinity, maxZ = -Infinity;
  for (const p of points) { cx += p[0]; cy += p[1]; cz += p[2]; if (p[2] < minZ) minZ = p[2]; if (p[2] > maxZ) maxZ = p[2]; }
  cx /= points.length; cy /= points.length; cz /= points.length;
  let radius = 15;
  for (const p of points) {
    const r = Math.hypot(p[0] - cx, p[1] - cy, p[2] - cz);
    if (r > radius) radius = r;
  }
  const {yaw, pitch, zoom} = local.cloudCam;
  const cyaw = Math.cos(yaw), syaw = Math.sin(yaw);
  const cp = Math.cos(pitch), sp = Math.sin(pitch);
  const scale = (Math.min(w, hgt) * 0.42 * zoom) / radius;
  const project = (x, y, z) => {
    const dx = x - cx, dy = y - cy, dz = z - cz;
    const rx = dx * cyaw - dy * syaw;
    const ry = dx * syaw + dy * cyaw;
    const rz = dz * cp - ry * sp;
    const depth = ry * cp + dz * sp;
    const persp = 1 / (1 - Math.max(-0.45, Math.min(0.45, depth / (radius * 5.2))));
    return {sx: w / 2 + rx * scale * persp, sy: hgt / 2 - rz * scale * persp, depth};
  };
  // Draw subtle XYZ axes
  const axisLen = radius * 0.72;
  const origin = project(cx, cy, minZ);
  for (const [vec, col, lbl] of [[[axisLen, 0, 0], "#f26b6b", "X"], [[0, axisLen, 0], "#5cd68d", "Y"], [[0, 0, axisLen], "#6bb8ff", "Z"]]) {
    const tip = project(cx + vec[0], cy + vec[1], minZ + vec[2]);
    ctx.strokeStyle = col; ctx.lineWidth = 1.3;
    ctx.beginPath(); ctx.moveTo(origin.sx, origin.sy); ctx.lineTo(tip.sx, tip.sy); ctx.stroke();
    ctx.fillStyle = col; ctx.font = "11px sans-serif"; ctx.fillText(lbl, tip.sx + 3, tip.sy + 3);
  }
  const projected = points.map(p => {
    const pr = project(p[0], p[1], p[2]);
    const t = maxZ > minZ ? (p[2] - minZ) / (maxZ - minZ) : 0.5;
    return {...pr, t};
  });
  projected.sort((a, b) => a.depth - b.depth);
  for (const pt of projected) {
    const r = Math.round(52 + 80 * pt.t);
    const g = Math.round(188 + 56 * pt.t);
    const b = Math.round(210 + 40 * (1 - pt.t));
    ctx.fillStyle = `rgb(${r},${g},${b})`;
    ctx.fillRect(pt.sx - 1.4, pt.sy - 1.4, 2.8, 2.8);
  }
}
function bindCloudCanvas(canvas) {
  if (!canvas || canvas.dataset.bound) return;
  canvas.dataset.bound = "1";
  let dragging = false, lastX = 0, lastY = 0;
  canvas.addEventListener("pointerdown", e => {
    dragging = true; lastX = e.clientX; lastY = e.clientY;
    canvas.setPointerCapture?.(e.pointerId);
  });
  canvas.addEventListener("pointermove", e => {
    if (!dragging) return;
    local.cloudCam.yaw += (e.clientX - lastX) * 0.012;
    local.cloudCam.pitch = Math.max(-1.35, Math.min(1.35, local.cloudCam.pitch + (e.clientY - lastY) * 0.012));
    lastX = e.clientX; lastY = e.clientY;
    drawPointCloud3D(canvas, local.cloudPoints);
  });
  const stop = () => { dragging = false; };
  canvas.addEventListener("pointerup", stop);
  canvas.addEventListener("pointercancel", stop);
  canvas.addEventListener("wheel", e => {
    e.preventDefault();
    local.cloudCam.zoom = Math.max(0.5, Math.min(2.6, local.cloudCam.zoom * (e.deltaY < 0 ? 1.1 : 0.91)));
    drawPointCloud3D(canvas, local.cloudPoints);
  }, {passive: false});
}
function unknownBinDetailView(m) {
  const inv = m.unknown_inventory;
  const items = inv?.items || [];
  let selected = items.find(item => item.item_id === local.unknownId) || items[0] || null;
  local.unknownId = selected ? selected.item_id : null;
  local.cloudPoints = selected?.cloud_mm || [];

  const meta = h("div", {class: "inventory unknown-meta"},
    h("div", {class: "unk-head"}, h("h2", {}, "미인증 물체 보관함"),
      h("span", {class: "unk-count"}, `보관 중 ${inv ? inv.count : 0}개`)),
    !inv ? h("p", {class: "inventory-empty"}, "보관 기록을 불러오는 중이에요.")
      : inv.state !== "ok" ? h("p", {class: "inventory-bad"}, "미인증 보관함 기록을 읽지 못했어요.")
      : items.length ? h("ul", {class: "unk-list"}, ...items.map(it => {
          const isSel = selected && it.item_id === selected.item_id;
          const taskTxt = TASK_LABEL[it.task] || it.task || "";
          const dimTxt = it.dimensions_mm && it.dimensions_mm.length === 3
            ? `${it.dimensions_mm[0]}×${it.dimensions_mm[1]}×${it.dimensions_mm[2]} mm` : "";
          return h("li", {},
            h("button", {type: "button", class: "unk-row" + (isSel ? " sel" : ""), "data-act": "unk-select", "data-v": it.item_id},
              h("div", {class: "unk-row-top"}, h("b", {}, it.owner_name || it.owner_id),
                taskTxt ? h("span", {class: "unk-task"}, taskTxt) : null),
              h("div", {class: "unk-row-sub"}, h("time", {}, it.stored_at_text || it.stored_at),
                dimTxt ? h("span", {}, dimTxt) : null)));
        }))
      : h("p", {class: "inventory-empty"}, "현재 보관 중인 미인증 물체가 없어요."),
    selected ? h("div", {class: "unk-actions"},
      h("button", {type: "button", class: "btn sm primary", "data-act": "unk-inspect", "data-v": selected.item_id,
        disabled: (!selected.has_grasp_plan || m.drawer !== "viewing") || null},
        ic("cam"), "선택 물품 살펴보기")) : null);

  const viz = h("div", {class: "unknown-viz"},
    h("section", {class: "unk-card"},
      h("header", {}, h("h3", {}, "물품 외곽선 (XY)"), h("span", {}, selected ? `${(selected.outline_mm || []).length}점` : "")),
      outlineSvg(selected?.outline_mm, selected?.dimensions_mm)),
    h("section", {class: "unk-card"},
      h("header", {}, h("h3", {}, "스캔 3D 점군"), h("span", {}, selected ? `${(selected.cloud_mm || []).length}점 · 드래그 회전` : "")),
      h("div", {class: "unk-cloud-box"}, h("canvas", {id: "unk-cloud-canvas", class: "unk-cloud-canvas"}))));

  return h("div", {class: "unknown-detail"},
    h("div", {class: "unknown-top"}, cameraView("unknown"), meta),
    viz);
}
function unknownInspectView(m) {
  const ins = m.inspect || {};
  return h("div", {class: "inspect-detail"},
    h("figure", {class: "drawer-camera inspect-main"},
      h("figcaption", {}, "바닥 검사 카메라 (실시간 살펴보기)",
        h("span", {class: "live", id: "inspect-live", hidden: true}, h("i"), "실시간")),
      h("div", {class: "drawer-preview"},
        h("img", {class: "live-img", id: "inspect-video", alt: "바닥 검사 카메라 영상", hidden: true}),
        h("p", {class: "live-note", id: "inspect-note"}, "검사 카메라 영상을 기다리는 중"))),
    h("div", {class: "inspect-side"},
      h("figure", {class: "drawer-camera inspect-hand"},
        h("figcaption", {}, "노트북 웹캠 · 손 관절 추적",
          h("span", {class: "ins-pill", id: "ins-clutch"}, "핀치 OFF")),
        h("div", {class: "drawer-preview"},
          h("img", {class: "live-img", id: "hand-video", alt: "손 관절 추적 영상", hidden: true}),
          h("p", {class: "live-note", id: "hand-note"}, "웹캠 손 관절 추적 대기 중"))),
      h("div", {class: "inspect-hud"},
        h("div", {class: "ins-yrp", id: "ins-yrp"},
          h("span", {}, "Yaw 0.0°"), h("span", {}, "Roll 0.0°"), h("span", {}, "Pitch 0.0°")),
        h("p", {class: "ins-msg", id: "ins-msg"}, ins.message || "엄지-검지를 오므린 상태로 회전하면 로봇이 따라 움직입니다."),
        h("div", {class: "ins-btns"},
          h("button", {type: "button", class: "btn sm", "data-act": "unk-reset"}, "자세 초기화"),
          h("button", {type: "button", class: "btn sm primary", "data-act": "unk-finish"}, ic("lock"), "확인 완료 · 복귀")))));
}
function updateInspectHud(m) {
  const ins = m.inspect;
  if (!ins) return;
  const pill = $("ins-clutch");
  if (pill) {
    pill.textContent = ins.engaged ? "핀치 ON · 조작 중" : ins.hand_detected ? "핀치 OFF · 정지" : "손 미검출";
    pill.className = "ins-pill" + (ins.engaged ? " on" : "") + (ins.limit_hit ? " warn" : "");
  }
  const yrpEl = $("ins-yrp");
  if (yrpEl && Array.isArray(ins.yrp_deg) && ins.yrp_deg.length === 3) {
    const [y, r, p] = ins.yrp_deg;
    yrpEl.replaceChildren(
      h("span", {}, `Yaw ${Number(y).toFixed(1)}°`),
      h("span", {}, `Roll ${Number(r).toFixed(1)}°`),
      h("span", {}, `Pitch ${Number(p).toFixed(1)}°`),
    );
  }
  const msgEl = $("ins-msg");
  if (msgEl) {
    msgEl.textContent = ins.message || "";
    msgEl.className = "ins-msg" + (ins.limit_hit ? " warn" : "");
  }
}
function renderLocker(m) {
  const drawer = m.drawer, level = m.level, active = ["opening", "viewing", "closing", "inspecting"].includes(drawer);
  const idle = online && drawer === "idle";
  if (active) { local.floor = level; local.closed = false; }
  if (drawer === "unavailable" || drawer === "fault") { local.floor = null; local.closed = false; }  // robot busy: start over
  // record real transitions for the small log under the steps
  const stamp = `${drawer}:${level}`;
  if (local.prev !== null && local.prev !== stamp) {
    const [was, wasLevel] = local.prev.split(":");
    const lvlName = targetTitle(level);
    const wasName = targetTitle(wasLevel === "unknown" ? "unknown" : Number(wasLevel));
    const say = drawer === "inspecting" ? "미인증 물품 살펴보기 시작"
      : drawer === "viewing" ? (level === "unknown" ? "미인증 보관함 상공 확인" : `${lvlName} 열고 내부 확인`)
      : drawer === "idle" && (was === "closing" || was === "inspecting") ? (wasLevel === "unknown" ? "미인증 보관함 복귀 완료" : `${wasName} 닫음`)
      : drawer === "fault" ? "점검 필요: 서랍·로봇 상태 확인" : null;
    if (say) local.log.unshift({t: hm(new Date()), text: say});
    if (drawer === "idle" && (was === "closing" || was === "inspecting")) local.closed = true;
  }
  local.prev = stamp;
  const floor = local.floor;
  const lstep = active ? 2 : local.closed ? 3 : floor ? 1 : 0;
  steps(["보관함 선택", "열고 내부 확인", "확인 종료"], lstep);

  const structure = [drawer, level, floor, online, local.closed, m.phase, m.unknown_count, local.unknownId, m.inspect?.item_id];
  const inv = m.inventory;
  const unkInv = m.unknown_inventory;
  if (!same("locker", [structure, inv, unkInv, local.log])) {
    const bays = [2, 1, "unknown"].map(f => {
      const isUnknown = f === "unknown";
      if (isUnknown && drawer === "inspecting") {
        return h("div", {class: "bay sel open unk-open"},
          h("div", {class: "plate"}, h("b", {}, "미인증"), h("span", {}, "살펴보기")),
          h("div", {class: "slots"}, unknownInspectView(m)));
      }
      if (drawer === "viewing" && level === f) {
        return h("div", {class: "bay sel open" + (isUnknown ? " unk-open" : "")},
          h("div", {class: "plate"}, h("b", {}, isUnknown ? "미인증" : f + "층"), h("span", {}, isUnknown ? "확인 중" : "열림")),
          h("div", {class: "slots"}, isUnknown ? unknownBinDetailView(m) : h("div", {class: "drawer-detail"}, cameraView(f), inventoryView(m, f))));
      }
      const moving = active && level === f;
      const status = isUnknown
        ? (moving ? (drawer === "opening" ? "이동 중" : "복귀 중") : `${m.unknown_count ?? 0}개 보관`)
        : (moving ? (drawer === "opening" ? "여는 중" : "닫는 중") : "닫힘");
      return h("button", {type: "button", class: "bay" + (floor === f ? " sel" : "") + (moving ? " moving" : "") + (isUnknown ? " unk-bay" : ""), "data-act": "floor", "data-v": String(f),
        disabled: !idle || null, "aria-label": `${targetTitle(f)} ${status}`},
        h("div", {class: "plate"}, h("b", {}, isUnknown ? "미인증" : f + "층"), h("span", {}, status)), h("div", {class: "slots"}),
        h("div", {class: "shutter", "aria-hidden": "true"}, ...[20, 36, 64, 80].map(top => h("i", {class: "rib", style: `top:${top}%`})),
          h("span", {class: "st"}, ic(isUnknown ? "cam" : moving ? "unlock" : "lock"),
            isUnknown ? (moving ? `미인증 보관함 상공으로 ${status}…` : `미인증 물체 보관함 · ${m.unknown_count ?? 0}개`)
              : (moving ? `${f}층 서랍을 ${status}…` : "닫힘")),
          h("small", {}, moving ? "잠시 기다려 주세요" : isUnknown ? "상공 수직 RGB 카메라와 3D 점군·외곽선을 확인합니다" : `${f}층 서랍이 닫혀 있습니다`),
          h("i", {class: "grip"})));
    });
    $("cab").replaceChildren(...bays);
    frames.drawer = null;  // the picture element was rebuilt
    frames.inspect = null;
    frames.hand = null;
    revokeFrame("drawer");
    revokeFrame("inspect");
    revokeFrame("hand");

    const floorBtn = n => {
      const isUnknown = n === "unknown";
      const sub = active && level === n
        ? (isUnknown ? (drawer === "inspecting" ? "살펴보기" : drawer === "opening" ? "이동 중" : drawer === "closing" ? "복귀 중" : "확인 중")
          : (drawer === "opening" ? "여는 중" : drawer === "closing" ? "닫는 중" : "열림"))
        : (isUnknown ? `${m.unknown_count ?? 0}개` : "닫힘");
      return h("button", {type: "button", class: "btn" + (active && level === n ? " isopen" : ""), "data-act": "floor", "data-v": String(n),
        "aria-pressed": String(floor === n), disabled: !idle || null}, h("b", {}, isUnknown ? "미인증" : n + "층"), h("small", {}, sub));
    };
    const reason = drawerReason(m);
    const isUnknownSel = (active ? level : floor) === "unknown";
    const openNote = reason ? reason
      : drawer === "inspecting" ? "엄지-검지를 오므려 회전, 벌리면 정지합니다."
      : drawer === "opening" ? (level === "unknown" ? "로봇 카메라가 미인증 보관함 상공으로 이동 중이에요." : `로봇이 ${level}층 서랍을 여는 중이에요.`)
      : drawer === "viewing" ? (level === "unknown" ? "보관함 수직 RGB 영상과 물품 외곽선·3D 점군을 확인하세요." : `${level}층 내부 영상과 보관 기록을 확인하세요.`)
      : floor ? (floor === "unknown" ? "보관함 상공 수직 카메라로 미인증 물체를 확인하세요." : `${floor}층을 열어 내부를 확인하세요.`) : "확인할 보관함을 선택하세요.";
    const closeNote = drawer === "closing" ? (level === "unknown" ? "대기 자세로 돌아가는 중이에요." : `로봇이 ${level}층 서랍을 닫는 중이에요.`)
      : drawer === "inspecting" ? "확인 완료 시 물체를 보관함에 돌려놓고 복귀해요."
      : local.closed ? "확인을 마치고 대기 자세로 돌아갔어요" : "확인을 마친 뒤 종료해 주세요";
    $("lp").replaceChildren(h("h1", {}, "보관함 점검"), h("div", {class: "steps3"},
      h("div", {class: "st3 " + (lstep === 0 ? "on" : "done")}, h("h2", {}, h("span", {class: "n"}, lstep > 0 ? ic("check") : "1"), "보관함 선택"), h("div", {class: "fl3"}, floorBtn(1), floorBtn(2), floorBtn("unknown"))),
      h("div", {class: "st3 " + (lstep === 1 ? "on" : lstep > 1 ? "done" : "")}, h("h2", {}, h("span", {class: "n"}, lstep > 1 ? ic("check") : "2"), isUnknownSel ? "상공 카메라 확인" : "열고 내부 확인"),
        h("button", {type: "button", class: "btn" + (idle && floor && lstep < 2 ? " primary" : ""), "data-act": "open", disabled: !(idle && floor) || null},
          ic(isUnknownSel ? "cam" : "unlock"), floor ? (floor === "unknown" ? "미인증 보관함 보기" : floor + "층 열기") : "열기"),
        h("p", {class: "note" + (reason ? " bad" : ""), "aria-live": "polite"}, openNote)),
      h("div", {class: "st3 " + (lstep === 2 ? "on" : lstep > 2 ? "done" : "")}, h("h2", {}, h("span", {class: "n"}, lstep > 2 ? ic("check") : "3"), "확인 완료 · 복귀"),
        h("button", {type: "button", class: "btn" + ((drawer === "viewing" || drawer === "inspecting") ? " primary" : ""),
          "data-act": drawer === "inspecting" ? "unk-finish" : "close",
          disabled: !(online && (drawer === "viewing" || drawer === "inspecting")) || null},
          ic("lock"), active ? (drawer === "inspecting" ? "살펴보기 종료 · 복귀" : level === "unknown" ? "확인 종료 · 복귀" : level + "층 닫기") : "닫기"),
        h("p", {class: "note"}, closeNote))),
      h("ul", {class: "lock-log", "aria-label": "보관함 기록"}, ...local.log.slice(0, 3).map(r => h("li", {}, h("time", {}, r.t), r.text))));

    const canvas = $("unk-cloud-canvas");
    if (canvas) {
      bindCloudCanvas(canvas);
      requestAnimationFrame(() => drawPointCloud3D(canvas, local.cloudPoints));
    }
  }
  const viewing = drawer === "viewing" && m.camera;
  showFrame("drawer", viewing ? String(m.frame) : null, "/api/frame?admin=1&frame=" + m.frame, "drawer-video",
    $("drawer-boxes") ? "drawer-boxes" : null, m.boxes || [], ok => {
    const note = $("drawer-note"), live = $("drawer-live");
    if (note) note.hidden = ok;
    if (live) live.hidden = !ok;
  });
  if (drawer === "inspecting") {
    updateInspectHud(m);
    const ikey = m.inspect_frame ? String(m.inspect_frame) : null;
    showFrame("inspect", ikey, "/api/inspect-frame?kind=inspect&frame=" + m.inspect_frame, "inspect-video", null, [], ok => {
      const note = $("inspect-note"), live = $("inspect-live");
      if (note) note.hidden = ok;
      if (live) live.hidden = !ok;
    });
    const hkey = m.hand_frame ? String(m.hand_frame) : null;
    showFrame("hand", hkey, "/api/inspect-frame?kind=hand&frame=" + m.hand_frame, "hand-video", null, [], ok => {
      const note = $("hand-note");
      if (note) note.hidden = ok;
    });
  }
}

async function inspectAction(action, item_id = null) {
  try {
    const body = item_id ? {action, item_id} : {action};
    const response = await fetch("/api/unknown/inspect", {method: "POST", body: JSON.stringify(body)});
    if (!response.ok) local.log.unshift({t: hm(new Date()), text: response.status === 409 ? "지금은 살펴보기를 실행할 수 없어요" : "요청이 거절됐어요"});
  } catch {
    local.log.unshift({t: hm(new Date()), text: "실행 노트북과의 연결을 확인해 주세요"});
  }
  sigs.locker = null;
  await poll();
}
async function drawerAction(action, level) {
  local.note = "";
  try {
    const response = await fetch("/api/drawer", {method: "POST", body: JSON.stringify({level, action})});
    if (!response.ok) local.log.unshift({t: hm(new Date()), text: response.status === 409 ? "지금은 보관함을 조작할 수 없어요" : "요청이 거절됐어요"});
  } catch {
    local.log.unshift({t: hm(new Date()), text: "실행 노트북과의 연결을 확인해 주세요"});
  }
  sigs.locker = null;
  await poll();
}
document.addEventListener("click", event => {
  const control = event.target.closest("[data-act]");
  if (!control || control.disabled || !model) return;
  const {act, v} = control.dataset;
  if (act === "floor" && ["idle"].includes(model.drawer)) {
    local.floor = v === "unknown" ? "unknown" : Number(v);
    local.closed = false; sigs.locker = null; render();
  } else if (act === "unk-select") {
    local.unknownId = v; sigs.locker = null; render();
  } else if (act === "unk-inspect" && v) inspectAction("start", v);
  else if (act === "unk-reset") inspectAction("reset");
  else if (act === "unk-finish") inspectAction("finish");
  else if (act === "open" && local.floor) drawerAction("open", local.floor);
  else if (act === "close" && model.level) drawerAction("close", model.level);
});
for (const button of document.querySelectorAll("[data-go]")) button.onclick = () => { if (location.pathname !== button.dataset.go) location.href = button.dataset.go; };

/* ---------------- speech (tablet only) ---------------- */
function speak(m) {
  if (IS_ADMIN) return;
  if (speechPlayback && (!m.speech || spokenNotice !== m.notice)) {
    speechPlayback.pause();
    speechPlayback = null;
  }
  if (!mic || !m.speech || spokenNotice === m.notice) return;
  spokenNotice = m.notice;
  const player = new Audio(m.speech);
  speechPlayback = player;
  const acknowledge = () => {
    if (speechPlayback !== player) return;
    speechPlayback = null;
    fetch("/api/spoken", {method: "POST", body: String(m.notice)}).catch(() => {});
  };
  player.onended = player.onerror = acknowledge;
  player.play().catch(acknowledge);
}
$("microphone").onclick = async () => {
  if (micBusy || mic) return;
  micBusy = true;
  micError = "";
  $("microphone").disabled = true;
  if (LOCAL_MIC()) {
    // The laptop microphone listens; this tap only unlocks speech playback on the tablet.
    try { const unlock = new AudioContext(); await unlock.resume(); await unlock.close(); } catch {}
    mic = {local: true};
    micBusy = false;
    render();
    return;
  }
  let stream, context;
  try {
    if (!navigator.mediaDevices?.getUserMedia) throw new Error("태블릿 마이크는 신뢰된 HTTPS 주소에서 사용할 수 있어요.");
    stream = await navigator.mediaDevices.getUserMedia({audio: {
      channelCount: 1,
      echoCancellation: false,
      noiseSuppression: false,
      autoGainControl: false,
    }});
    context = new AudioContext({sampleRate: 16000});
    await context.resume();
    if (context.sampleRate !== 16000) throw new Error("이 브라우저에서 16 kHz 마이크 처리를 시작할 수 없어요.");
    await context.audioWorklet.addModule("/mic.js");
    const node = new AudioWorkletNode(context, "locker-mic");
    const pendingAudio = [];
    const maxPendingFrames = 4;
    let audioSending = false;
    let queuedTurn = null;
    const listeningTurn = () => online && model?.listening && !speechPlayback
      ? `${model.listening}:${model.notice}` : null;
    node.port.onmessage = async ({data}) => {
      const turn = listeningTurn();
      if (turn !== queuedTurn) {
        pendingAudio.length = 0;
        queuedTurn = turn;
      }
      if (!turn) return;
      // Keep up to 640 ms while a request is in flight. The server accepts up to four worklet chunks per upload.
      if (pendingAudio.length === maxPendingFrames) pendingAudio.shift();
      pendingAudio.push(data);
      if (audioSending) return;
      audioSending = true;
      try {
        while (pendingAudio.length && queuedTurn === listeningTurn()) {
          const batch = new Blob(pendingAudio.splice(0));
          try { await fetch("/api/audio", {method: "POST", body: batch, signal: AbortSignal.timeout(1000)}); }
          catch { /* 연결이 돌아오면 다음 묶음부터 보낸다. */ }
        }
      } finally {
        if (queuedTurn !== listeningTurn()) pendingAudio.length = 0;
        audioSending = false;
      }
    };
    const mute = context.createGain();
    mute.gain.value = 0;
    context.createMediaStreamSource(stream).connect(node).connect(mute).connect(context.destination);
    mic = {stream, context, node};
  } catch (error) {
    stream?.getTracks().forEach(track => track.stop());
    context?.close();
    micError = error.message;
  } finally {
    micBusy = false;
    render();
  }
};

/* ---------------- frame ---------------- */
function view(m) {
  if (IS_ADMIN) return "locker";
  if (!online) return "wait";
  if (CAMERA_PHASES.includes(m.phase)) return "feed";
  if (["working", "done"].includes(m.phase)) return "task";
  if (["unsupported", "error"].includes(m.phase)) return "note";
  return "wait";
}
function render() {
  if (!model) return;
  const m = model;
  const which = view(m);
  $("stage").dataset.view = which;
  $("stage").dataset.phase = m.phase;
  $("term").dataset.mode = IS_ADMIN ? "locker" : "flow";
  $("seg").hidden = !IS_ADMIN;
  if (!(CAMERA_PHASES.includes(m.phase) || !online)) sessionFrom = ["working", "done"].includes(m.phase) ? sessionFrom : null;
  renderHeader(m);
  if (!IS_ADMIN) renderRoster(m);
  if (which === "wait") renderWait(m);
  else if (which === "feed") renderFeed(m);
  else if (which === "task") renderTask(m);
  else if (which === "note") renderNote(m);
  else renderLocker(m);
  if (!IS_ADMIN && which !== "feed") { showFrame("tablet", null, "", "shot", "faceHost", [], () => {}); $("cam").dataset.has = "false"; }
  if (!IS_ADMIN && which !== "task") { showFrame("task", null, "", "tcam-img", "tcam-boxes", [], () => {}); $("tcam").hidden = true; }
}
async function poll() {
  try {
    const response = await fetch("/api/state" + SUFFIX, {signal: AbortSignal.timeout(1500)});
    if (!response.ok) throw new Error("state");
    model = await response.json();
    online = true;
    speak(model);
  } catch {
    online = false;
  }
  render();
}
function fit() {
  const term = $("term");
  const zoom = Math.min(1, innerWidth / 1200, innerHeight / 790);
  term.style.zoom = zoom < 1 ? String(zoom) : "";
  term.style.width = zoom < 1 ? innerWidth / zoom + "px" : "";
  term.style.height = zoom < 1 ? innerHeight / zoom + "px" : "";
}
function tick() {
  const now = new Date();
  $("time").textContent = [now.getHours(), now.getMinutes(), now.getSeconds()].map(n => String(n).padStart(2, "0")).join(":");
  $("date").textContent = now.toLocaleDateString("ko-KR", {month: "long", day: "numeric", weekday: "short"});
}
$("bars").replaceChildren(...Array.from({length: 28}, (_, i) => h("i", {style: `--d:${(-(i * .41) % 1.8).toFixed(2)}s`})));
addEventListener("resize", () => { fit(); sigs.locker = null; render(); });
fit(); tick(); setInterval(tick, 1000);
(async function refresh() {
  await poll();
  const fast = online && model && (CAMERA_PHASES.includes(model.phase) || model.drawer === "viewing" || model.drawer === "inspecting" || model.scan);
  setTimeout(refresh, fast ? 33 : 240);
})();
