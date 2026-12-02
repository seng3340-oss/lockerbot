const $ = (id) => document.getElementById(id);
const LABEL = {
  "rules+gpt": "규칙 → GPT", "rules+laya+gpt": "규칙 → Laya → GPT",
  "gpt-v1": "GPT 원본(v1 프롬프트)", "laya-v1": "Laya 원본(v1)", "rules": "규칙만",
};
const DEFAULT_ON = new Set(["rules+gpt", "rules+laya+gpt"]);
const socket = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/nlu`);
let rows = [];
const evalCells = {};

const esc = (s) => String(s ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
const selected = () => [...document.querySelectorAll("#pipelines input:checked")].map((i) => i.value);
const send = (msg) => socket.send(JSON.stringify({ ...msg, pipelines: selected(), threshold: Number($("threshold").value) }));
const parsedText = (p) => {
  if (!p) return "—";
  const parts = [p.intent];
  if (p.scope) parts.push(p.scope);
  if (p.include?.length) parts.push("+" + p.include.join(","));
  if (p.exclude?.length) parts.push("−" + p.exclude.join(","));
  if (p.need) parts.push("need=" + p.need);
  return parts.join(" ");
};
const tokenText = (t) => (t && (t.input || t.output) ? `${t.input} 입력 / ${t.output} 출력${t.cached ? ` (캐시 ${t.cached})` : ""}` : "0 (GPT 미호출)");

socket.onopen = () => { $("status").textContent = "연결됨"; socket.send(JSON.stringify({ type: "meta" })); };
socket.onclose = () => { $("status").textContent = "연결이 끊겼어요. 서버를 확인하고 새로고침하세요."; };
socket.onmessage = (event) => {
  const msg = JSON.parse(event.data);
  if (msg.state === "meta") return showMeta(msg);
  if (msg.state === "compare_result") return showOne(msg);
  if (msg.state === "eval_row") return showRow(msg);
  if (msg.state === "eval_summary") return showSummary(msg);
  if (msg.state === "error") $("status").textContent = "오류: " + msg.text;
};

function showMeta(msg) {
  rows = msg.rows;
  $("pipelines").innerHTML = msg.pipelines.map((p) =>
    `<label><input type="checkbox" value="${p}" ${DEFAULT_ON.has(p) ? "checked" : ""}> ${esc(LABEL[p] || p)}</label>`).join("");
  $("key").innerHTML = msg.gpt_key ? '<span class="ok">GPT 키 있음</span>'
    : '<span class="bad">GPT 키 없음</span> — .env 에 OPENAI_API_KEY 를 넣고 서버를 다시 켜세요 (GPT 단계는 건너뛰고 앞 단계 결과를 씀)';
  $("eval-status").textContent = `${rows.length}문장`;
}

$("one").onsubmit = (event) => {
  event.preventDefault();
  $("one-results").innerHTML = "";
  send({ type: "compare", text: $("text").value, pending: $("pending").value });
};

function showOne(msg) {
  const t = msg.trace;
  const trail = t.stages.map((s) => `${s.stage}${s.confident ? "✓" : "→"}${s.error ? " (오류)" : ""}`).join(" ");
  const errors = t.stages.filter((s) => s.error).map((s) => `<div class="muted">${esc(s.stage)}: ${esc(s.error)}</div>`).join("");
  $("one-results").insertAdjacentHTML("beforeend", `<div class="card"><h3>${esc(LABEL[msg.pipeline] || msg.pipeline)}</h3>
    <dl class="kv"><dt>해석</dt><dd><code>${esc(parsedText(t.parsed))}</code></dd>
    <dt>답한 단계</dt><dd>${esc(t.stage)} <span class="muted">(${esc(trail)})</span></dd>
    <dt>로봇 동작</dt><dd>${esc(msg.plan.kind)} ${esc(msg.plan.task_type)} ${msg.plan.include.length ? "+" + esc(msg.plan.include.join(",")) : ""} ${msg.plan.exclude.length ? "−" + esc(msg.plan.exclude.join(",")) : ""}</dd>
    <dt>안내 문장</dt><dd>${esc(msg.plan.reply)}</dd>
    <dt>GPT 토큰</dt><dd>${tokenText(t.tokens)}</dd><dt>시간</dt><dd>${t.seconds}s</dd></dl>${errors}</div>`);
}

$("run-eval").onclick = () => {
  const names = selected();
  if (!names.length) return;
  $("summaries").innerHTML = "";
  const head = `<tr><th>#</th><th>문장</th><th>정답</th>${names.map((n) => `<th>${esc(LABEL[n] || n)}</th>`).join("")}</tr>`;
  $("eval-table").querySelector("thead").innerHTML = head;
  $("eval-table").querySelector("tbody").innerHTML = rows.map((r, i) => {
    const exp = parsedText({ intent: r.intent, scope: r.scope, include: r.include ? r.include.split(";") : [],
                             exclude: r.exclude ? r.exclude.split(";") : [], need: r.need });
    return `<tr><td>${i + 1}${r.risk === "1" ? " ⚠" : ""}</td><td>${esc(r.text)}${r.pending ? ` <span class="muted">(제안 ${esc(r.pending)})</span>` : ""}</td>
      <td><code>${esc(exp)}</code></td>${names.map((n) => `<td id="c-${n}-${i}" class="muted">…</td>`).join("")}</tr>`;
  }).join("");
  $("eval-status").textContent = "평가 중… (GPT 호출이 많으면 1~2분 걸려요)";
  $("run-eval").disabled = true;
  evalCells.pending = new Set(names);
  send({ type: "eval" });
};

function showRow(msg) {
  const r = msg.row;
  const cell = $(`c-${msg.pipeline}-${r.index}`);
  if (!cell) return;
  const wrong = Object.entries(r.marks).filter(([, ok]) => !ok).map(([k]) => k);
  cell.className = "";
  cell.innerHTML = `<span class="${r.correct ? "ok" : "bad"}">${r.correct ? "O" : "X"}</span> <code>${esc(parsedText(r.parsed))}</code>
    <div class="muted">${esc(r.stage)} · ${r.tokens.input + r.tokens.output}tok · ${r.seconds}s${wrong.length ? " · 틀림: " + esc(wrong.join(",")) : ""}</div>`;
}

function showSummary(msg) {
  const s = msg.summary;
  const by = Object.entries(s.answered_by).map(([k, v]) => `${esc(k)} ${v}`).join(", ");
  $("summaries").insertAdjacentHTML("beforeend", `<div class="card"><h3>${esc(LABEL[s.pipeline] || s.pipeline)}</h3>
    <div class="big">${Math.round(s.accuracy * 100)}%</div>
    <dl class="kv"><dt>용건 정확도</dt><dd>${Math.round(s.intent_accuracy * 100)}%</dd>
    <dt>위험 문장</dt><dd>${Math.round(s.risk_accuracy * 100)}%</dd>
    <dt>GPT 호출</dt><dd>${s.gpt_calls} / ${s.rows}문장</dd>
    <dt>GPT 토큰</dt><dd>${s.tokens.input + s.tokens.output} (문장당 ${s.tokens_per_row})</dd>
    <dt>문장당 시간</dt><dd>${s.seconds_per_row}s</dd><dt>답한 단계</dt><dd>${by}</dd></dl></div>`);
  evalCells.pending.delete(s.pipeline);
  if (!evalCells.pending.size) { $("eval-status").textContent = "완료"; $("run-eval").disabled = false; }
}
