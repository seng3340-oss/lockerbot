(() => {
  const $ = suffix => document.getElementById("scenario-" + suffix);
  const phases = {
    idle: "호출 대기", waking: "호출 감지", face: "얼굴 확인",
    intent: "용건 확인", card: "가상 카드 인증", consent: "수납 동의",
    card_pose: "가상 카드 좌표 계산", working: "모의 작업 중", done: "완료"
  };
  const actionByPhase = {
    idle: ["start", "호출하기"],
    intent: ["check-in", "출근할게요"],
    consent: ["consent", "네, 맡길게요"],
    done: ["reset", "처음으로"]
  };
  const editable = phase => phase === "idle" || phase === "done";
  let state;
  let dirty = false;
  let busy = false;
  let turnSignature = "";
  const options = entries => Object.entries(entries).map(([value, label]) => new Option(label, value));

  function loadSettings() {
    const record = state.people[$("user").value];
    $("caller").value = state.caller;
    $("attendance").value = record.attendance;
    for (const select of $("items").querySelectorAll("select")) {
      const kind = select.dataset.kind;
      select.value = record.stored[kind] || (record.tray.includes(kind) ? "tray" : "");
    }
    dirty = false;
  }

  function init(data) {
    $("caller").replaceChildren(...options(data.callers));
    $("user").replaceChildren(...options(data.names));
    $("attendance").replaceChildren(...options(data.states));
    for (const [kind, name] of Object.entries(data.items)) {
      const row = $("items").insertRow();
      const select = document.createElement("select");
      select.dataset.kind = kind;
      select.setAttribute("aria-label", name + " 위치");
      select.replaceChildren(...options(kind === "badge"
        ? {"": "보관 안 함", card: "카드 수납함"}
        : {"": "보관 안 함", "1": "1층 서랍", "2": "2층 서랍", tray: "트레이 · 맡길 물품"}));
      row.insertCell().textContent = name;
      row.insertCell().append(select);
    }
  }

  async function post(action, data) {
    const response = await fetch("/preview/" + action, {
      method: "POST",
      headers: {"Content-Type": "application/json"},
      body: JSON.stringify(data || {})
    });
    if (!response.ok) throw new Error(response.status === 409
      ? "지금 단계에서는 실행할 수 없어요."
      : (await response.json()).error || "요청을 처리하지 못했어요.");
  }

  function showTurns() {
    const signature = JSON.stringify(state.turns);
    if (signature === turnSignature) return;
    turnSignature = signature;
    $("turns").replaceChildren(...state.turns.map(({text, source, trace, plan}) => {
      const row = document.createElement("article");
      const heard = document.createElement("strong");
      heard.textContent = text;
      const summary = document.createElement("p");
      const stage = trace.stage || "—";
      const quota = trace.stages?.some(step => /insufficient_quota|credit_balance_exhausted/.test(step.error || ""));
      summary.textContent = [source, trace.parsed.intent, stage, plan?.action,
        quota ? "OpenAI 크레딧 소진" : null].filter(Boolean).join(" · ");
      row.append(heard, summary);
      if (plan) {
        const result = document.createElement("p");
        const returned = plan.items.map(item => state.items[item] || item);
        result.textContent = plan.reply + (returned.length ? " 반환 목록: " + returned.join(", ") : "");
        row.append(result);
      }
      const details = document.createElement("details");
      const title = document.createElement("summary");
      title.textContent = "해석 상세";
      const pre = document.createElement("pre");
      pre.textContent = JSON.stringify(trace, null, 2);
      details.append(title, pre);
      row.append(details);
      return row;
    }));
  }

  async function poll() {
    try {
      const response = await fetch("/preview/state");
      if (!response.ok) throw new Error("서버 응답 오류");
      const data = await response.json();
      if (!state) init(data);
      state = data;
      if (!dirty) loadSettings();
      for (const control of $("settings").querySelectorAll("select,button")) {
        control.disabled = !editable(state.phase);
      }
      const action = actionByPhase[state.phase];
      $("action").hidden = !action;
      $("action").disabled = !state.listening;
      if (action) $("action").textContent = action[1];
      const canReset = state.phase === "intent" || state.phase === "consent";
      $("reset").hidden = !canReset;
      $("reset").disabled = !state.listening;
      $("input").querySelector("button").disabled = !state.listening;
      $("mode").textContent = state.phase === "idle" && state.message.startsWith("미등록")
        ? "미등록 사용자" : state.mic && !state.stt_backend && state.phase === "idle"
          ? "음성 모델 준비 중" : phases[state.phase] || state.phase;
      $("message").textContent = state.message;
      $("mic").textContent = state.mic ? "마이크 끄기" : "마이크 켜기";
      $("mic").setAttribute("aria-pressed", String(state.mic));
      $("source").textContent = state.mic_error || (state.mic
        ? [state.mic_label || "마이크 연결 중", state.stt_backend].filter(Boolean).join(" · ")
        : "마이크 꺼짐");
      $("source").textContent += " · 해석 " + state.nlu_mode;
      $("meter").hidden = !state.mic;
      $("meter").value = state.mic_level;
      $("heard").textContent = state.heard ? "마지막 입력 · " + state.heard : "";
      showTurns();
    } catch {
      $("mode").textContent = "서버 연결 끊김";
    }
  }

  async function submit(action, data, feedback = $("mode")) {
    if (busy) return false;
    busy = true;
    try {
      await post(action, data);
      await poll();
      return true;
    } catch (error) {
      feedback.textContent = error.message;
      return false;
    } finally {
      busy = false;
    }
  }

  $("toggle").onclick = () => {
    const drawer = $("drawer");
    drawer.hidden = !drawer.hidden;
    $("toggle").setAttribute("aria-expanded", String(!drawer.hidden));
  };
  $("user").onchange = () => {
    const caller = $("caller").value;
    loadSettings();
    $("caller").value = caller;
    dirty = caller !== state.caller;
    $("save").textContent = "";
  };
  $("settings").onchange = event => {
    if (event.target === $("user")) return;
    dirty = true;
    $("save").textContent = "상황 적용을 누르면 반영돼요.";
  };
  $("settings").onsubmit = async event => {
    event.preventDefault();
    const stored = {}, tray = [];
    for (const select of $("items").querySelectorAll("select")) {
      if (select.value === "tray") tray.push(select.dataset.kind);
      else if (select.value) stored[select.dataset.kind] = select.value;
    }
    if (await submit("configure", {caller: $("caller").value, user: $("user").value,
      attendance: $("attendance").value, stored, tray}, $("save"))) {
      dirty = false;
      $("save").textContent = "적용했습니다.";
    }
  };
  $("input").onsubmit = async event => {
    event.preventDefault();
    if (await submit("text", {text: $("text").value})) $("text").value = "";
  };
  $("mic").onclick = () => {
    if (!state) return;
    const prodBtn = document.getElementById("microphone");
    if (!state.mic && prodBtn && !prodBtn.hidden) {
      prodBtn.click();
      return;
    }
    submit("mic", {enabled: !state.mic});
  };
  $("action").onclick = () => {
    const action = actionByPhase[state?.phase];
    if (action) submit(action[0]);
  };
  $("reset").onclick = () => submit("reset");
  // The production button also unlocks the familiar tablet microphone status display.
  document.getElementById("microphone").addEventListener("click", () => {
    if (state && !state.mic) submit("mic", {enabled: true});
  });
  async function refresh() {
    await poll();
    setTimeout(refresh, 400);
  }
  refresh();
})();
