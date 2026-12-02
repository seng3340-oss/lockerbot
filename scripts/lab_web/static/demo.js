/* 시연 전용: `python3 scripts/lab_web.py` (장비 없는 미리보기)에서만 서버가 이 파일을 내려준다.
   실제 실행(--ui)에서는 404 이므로 시연 데이터가 섞이지 않는다. 서버 상태 위에 가짜 진행만 덧씌운다. */
const FACE = {jihwan: [.23, .18, .81, .69], seungmuk: [.19, .21, .83, .71], soeun: [.30, .18, .82, .68], hojin: [.21, .22, .79, .66]};
const SILHOUETTE = "data:image/svg+xml;utf8," + encodeURIComponent('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 258 344"><rect width="258" height="344" fill="#2a3036"/><ellipse cx="129" cy="150" rx="62" ry="78" fill="#4b545c"/><path d="M0 344c8-62 56-84 129-84s121 22 129 84z" fill="#4b545c"/></svg>');
const hm = () => { const d = new Date(); return String(d.getHours()).padStart(2, "0") + ":" + String(d.getMinutes()).padStart(2, "0"); };

export function createDemo({h, render, tray}) {
  let D = {stage: "wait"};
  const patch = {};
  let timers = [];
  const later = (fn, ms) => timers.push(setTimeout(fn, ms));
  const set = values => { D = {...D, ...values}; draw(); render(); };
  const reset = () => { timers.forEach(clearTimeout); timers = []; D = {stage: "wait"}; draw(); render(); };
  let model = null;

  const intro = name => `안녕하세요, ${name}님. 만나서 반가워요. 오늘은 어떤 일로 오셨나요?`;
  function call() { set({stage: "face", phase: "waking", person: null, camera: false}); later(() => set({phase: "face"}), 900); }
  function appear(id) {
    const p = (model.people || []).find(x => x.id === id);
    set({person: id, camera: true, boxes: [{name: "확인 중", known: false, xyxy: FACE[id] || [.24, .2, .76, .68]}], unknown: !p});
    later(() => {
      if (!p) { set({boxes: [], message: "얼굴을 확인하지 못했어요. 고개를 숙이고 기다릴게요. 다시 불러 주세요."}); later(reset, 3200); return; }
      set({boxes: [{name: p.name, known: true, xyxy: FACE[id]}]});
      later(() => set({stage: "intent", phase: "intent", user: id, boxes: [], listening: "reply", message: intro(p.name)}), 900);
    }, 1500);
  }
  function say() { set({stage: "card", phase: "card", task: "CHECK_IN", listening: null, message: "출근을 도와드릴게요. 출입증을 카메라에 보여 주세요."}); }
  function present() {
    set({stage: "auto"});
    later(() => set({phase: "consent", listening: "reply", message: "출입증이 확인됐어요. 출입증과 맡기실 물품을 제가 보관해도 괜찮을까요?"}), 1400);
    later(() => set({phase: "card_pose", listening: null, message: "카드를 로봇 방향으로 기울여 고정하고 손을 빼 주세요."}), 3400);
    const work = [["badge", null, 1700], ["scan", null, 2000], ["store", null, 800], ["drawer_open", 1, 1500], ["store", 1, 1500], ["drawer_close", 1, 1500]];
    let at = 5400;
    work.forEach(([step, level, ms], i) => {
      later(() => set({phase: "working", step, active_level: level, message: i === 1 ? "맡길 물품이 있다면 트레이에 놓아 주세요." : ""}), at);
      at += ms;
    });
    later(() => {
      patch[D.user] = {status: "present", time: hm()};
      set({phase: "done", step: null, message: "모두 마쳤어요. 오늘도 좋은 하루 보내세요!"});
      later(reset, 6000);
    }, at);
  }

  function draw() {
    const button = (label, onclick, opts = {}) => h("button", {type: "button", class: "btn" + (opts.primary ? " primary" : ""), disabled: opts.disabled || null, onclick}, label);
    const names = (model && model.people) || [];
    const list = {
      wait: [button("“헬로 로키” 말하기", call, {primary: true}), h("span", {class: "hint"}, "음성 호출을 대신하는 버튼")],
      face: [...names.map(p => button(p.name, () => appear(p.id), {disabled: D.person})), button("미등록 얼굴", () => appear("unknown"), {disabled: D.person}),
        h("span", {class: "hint"}, "카메라 앞에 설 사람")],
      intent: [button("“출근하러 왔어요” 말하기", say, {primary: true}), h("span", {class: "hint"}, "음성 대답을 대신하는 버튼")],
      card: [button("출입증 보여 주기", present, {primary: true}), h("span", {class: "hint"}, "카드를 든 상황을 대신하는 버튼")],
      auto: [h("span", {class: "hint"}, "이후 단계는 자동으로 진행됩니다")]
    }[D.stage];
    tray.replaceChildren(h("span", {class: "tag"}, "데모 조작"), ...list);
  }
  document.getElementById("cancel").onclick = reset;

  return {
    apply(base) {
      model = base;
      if (!tray.firstChild) draw();
      if (D.stage === "wait") return base;
      const person = (base.people || []).find(p => p.id === D.person);
      const people = (base.people || []).map(p => ({...p, ...(patch[p.id] || {})}));
      return {...base, people, phase: D.phase, user: D.stage === "face" ? null : D.user || null, task: D.task || null, step: D.step || null,
        active_level: D.active_level || null, message: D.message || "", listening: D.listening || null,
        camera: Boolean(D.camera), frame: "demo-" + D.person, boxes: D.boxes || [],
        demoFrame: person && person.photo ? "/portraits/" + person.id + ".jpg" : SILHOUETTE};
    }
  };
}
