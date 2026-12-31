"use strict";
// The places where the driver tapped "that felt wrong" on the map, and the panel that looks for the cause and the solution of a scene (why.py).
const TAP = "#ff4d5e";
const taps = () => ((R && R.events) || []).filter((e) => e.kind === "mark" && R.route === D.route);
const tapPlace = (e) => { const p = D.gps[lower(D.gpsTime ??= D.gps.map((q) => q[0]), e.t - D.t0)]; return [p[2], p[1]]; };

// *** on the map: a flag that stands on the place, over all other marks ***
function drawTaps(g, w, h, label, clock) {
  const list = taps();
  $("map-key-taps").hidden = !list.length;
  for (const e of list) {
    const [x, y] = toScreen(...tapPlace(e), w, h);
    if (x < -20 || y < -4 || x > w + 20 || y > h + 32) continue;
    const open = clip && clip.moment && clip.moment.kind === "mark" && Math.abs(clip.moment.t - e.t) < .06;
    g.save(); g.translate(x, y); if (open) g.scale(1.3, 1.3);
    g.lineJoin = g.lineCap = "round";
    const shape = () => { g.beginPath(); g.moveTo(0, 0); g.lineTo(0, -27); g.lineTo(17, -21); g.lineTo(0, -14); };
    shape(); g.strokeStyle = "#fff"; g.lineWidth = 6; g.stroke();
    shape(); g.strokeStyle = g.fillStyle = TAP; g.lineWidth = 2.5; g.fill(); g.stroke();
    g.beginPath(); g.arc(0, 0, 3.5, 0, 7); g.fillStyle = TAP; g.strokeStyle = "#fff"; g.lineWidth = 1.5; g.fill(); g.stroke();
    g.restore();
    [[22, -36], [-26, -20], [0, 14], [44, -12]].some(([dx, dy]) => label(`이상 ${clock(e.t - D.t0)}`, x + dx, y + dy, 12, "#ff98a2", true));
  }
}
const tapBoxes = (w, h) => taps().map((e) => { const [x, y] = toScreen(...tapPlace(e), w, h); return [x - 5, y - 30, x + 19, y + 5]; });       // no names there
function tapAt(x, y, w, h) {
  const all = taps().map((e) => { const [a, b] = toScreen(...tapPlace(e), w, h), dx = x - a, dy = y - b; return [Math.hypot(dx - 5, dy + 16), e, dx > -8 && dx < 20 && dy > -31 && dy < 7]; });
  const best = all.filter(([, , on]) => on).sort((a, b) => a[0] - b[0])[0];
  return best ? best[1] : null;
}
const tapTip = (e) => [[TAP, "이상하다고 누른 곳", D.start ? wall(D.start, e.t - D.t0) : mmss(e.t - D.t0)], [null, e.text, ""], [null, "누르면 12초 전부터 재생하고 원인을 찾습니다", ""]];
function openTap(e) {
  if (M.big) $("map-big").click();              // the video is under the big map
  playClip(e.from, e.to, "운전자가 이상하다고 표시함", e.text, { kind: "mark", route: D.route, t: e.t, from: e.from, to: e.to });
}

// *** the panel beside the video ***
const SOURCE = { code: "차 코드", setting: "설정", car: "차의 한계", nav: "내비·노면·모델", driver: "운전자의 뜻", unknown: "모름" };
const SURELY = { high: "확실함", middle: "가능성 높음", low: "짐작" };
let why = null, whyTimer = 0;                    // {m: moment, got: /api/why, ask, note, error}

async function showWhy(moment) {
  clearTimeout(whyTimer);
  const kind = moment && (moment.kind || (moment.key || "").split("@")[0]);
  if (!kind) { why = null; $("why").hidden = true; return; }
  const mine = why = { m: { kind, route: moment.route, t: moment.t }, got: null, ask: null, note: "", error: "" };
  drawWhy();
  $("info").scrollTop = 0;
  try { mine.got = await (await get("/api/why?" + new URLSearchParams(mine.m))).json(); mine.ask = mine.got.ask; mine.note = (mine.ask && mine.ask.note) || ""; }
  catch (e) { mine.error = "이 장면의 로그를 읽지 못했습니다: " + e.message; }
  if (why !== mine) return;
  drawWhy();
  followWhy();
}
function followWhy() {
  clearTimeout(whyTimer);
  const mine = why;
  if (!mine || !mine.ask || mine.ask.step !== "run") return;
  whyTimer = setTimeout(async () => {
    try { const ask = await (await get("/api/why/ask?" + new URLSearchParams({ key: mine.got.key }))).json(); if (why !== mine) return; mine.ask = ask || { step: "stopped" }; drawWhy(); }
    catch { /* the program is busy or closed: once more */ }
    if (why === mine) followWhy();
  }, 1500);
}
async function askWhy() {
  const mine = why;
  mine.error = "";
  $("why-go").disabled = true;
  try { mine.ask = await post("/api/why/ask", { ...mine.m, note: mine.note }); } catch (e) { mine.error = e.message; }
  if (why === mine) { drawWhy(); followWhy(); }
}

function drawWhy() {
  const box = $("why"), { got, ask, error } = why, kept = $("why-note"), focus = kept && document.activeElement === kept ? [kept.selectionStart, kept.selectionEnd] : null;
  box.hidden = false;
  const line = (name, text) => el("p", {}, el("i", {}, name), text), parts = [el("header", {}, el("h2", {}, "원인과 해결책"), el("button", { "aria-label": "닫기", onclick: () => showWhy(null) }, "✕"))];
  if (!got) { box.replaceChildren(...parts, error ? el("p", { class: "bad" }, error) : el("p", { role: "status" }, "로그를 살펴보는 중 …")); return; }

  // what the AI found goes first: it has looked further
  const running = ask && ask.step === "run";
  if (ask && ask.step === "done") {
    const note = [ask.note && "운전자가 느낀 것: " + ask.note, "원인 분석: " + ask.cause, ask.fix && "해결책: " + ask.fix, ask.proof && "근거: " + ask.proof].filter(Boolean).join("\n");
    parts.push(el("h3", {}, "AI가 찾은 원인"), el("div", { class: "answer" }, el("div", { class: "row" }, el("span", { class: "case-badge" }, SOURCE[ask.source]), el("span", { class: "case-badge " + ask.sure }, SURELY[ask.sure])),
      el("p", {}, ...rich(ask.cause)), ...(ask.fix ? [el("h4", {}, "해결책"), el("p", { class: "solution" }, ...rich(ask.fix))] : []),
      ...(ask.check ? [el("h4", {}, "확인할 것"), el("p", {}, ...rich(ask.check))] : []), ...(ask.proof ? [el("details", {}, el("summary", {}, "근거"), el("p", {}, ...rich(ask.proof)))] : []),
      el("div", { class: "row" }, ...(got.open ? [el("button", { class: ask.source === "code" ? "main" : "", title: "문제점 화면에서 이 장면을 고르고 분석 내용을 적어 둡니다. 'AI 수정'은 직접 누릅니다", onclick: () => toFix([got.key], note) }, "이 해결책으로 AI 수정 준비")] : [el("small", {}, "이미 고쳤거나 코드로 못 고치는 장면으로 나뉘어 AI 수정은 맡길 수 없습니다.")]))));
  }
  if (running) parts.push(el("h3", {}, `AI가 원인을 찾는 중 … ${mmss(Date.now() / 1000 - ask.began)}`), el("div", { class: "log" }, ask.log.slice(-40).join("\n")), el("div", { class: "row" }, el("button", { onclick: (e) => { e.target.disabled = true; post("/api/why/stop"); } }, "멈추기"), el("small", {}, "다른 장면을 봐도 계속합니다.")));
  if (ask && ask.error && !running) parts.push(el("p", { class: "bad" }, ask.error));
  if (error) parts.push(el("p", { class: "bad", role: "alert" }, error));
  if (!running) {
    const text = el("textarea", { id: "why-note", rows: 2, maxlength: 1000, "aria-label": "무엇이 이상했나요", oninput: (e) => { why.note = e.target.value; }, placeholder: "무엇이 이상했나요? (선택) 예: 앞차가 없는데 속도가 줄었음" });
    text.value = why.note;
    const again = ask && ask.step === "done", form = [text, el("div", { class: "row" }, el("button", { id: "why-go", class: again ? "" : "main", onclick: askWhy }, again ? "다시 찾기" : "AI로 원인 찾기"), el("small", {}, "로그와 코드를 읽기만 합니다. 몇 분 걸립니다."))];
    parts.push(...(again ? [el("details", why.more ? { open: "" } : {}, el("summary", { onclick: () => { why.more = !why.more; } }, "설명을 덧붙여 다시 찾기"), ...form)] : form));
  }

  parts.push(el("h3", {}, "로그에서 바로 보이는 후보"));
  if (!got.found.length) parts.push(el("p", {}, el("small", {}, "기준을 넘거나 가까이 간 값이 없습니다. 무엇이 이상했는지 적고 AI로 찾아 보세요.")));
  parts.push(...got.found.map((x) => el("div", { class: "cause" }, el("b", {}, x.name, el("span", { class: "case-badge" + (x.over ? " over" : ""), title: x.rule }, x.over ? "기준 넘음" : x.over === false ? "기준 미만" : "상태")),
    ...(x.text ? [el("p", {}, x.text)] : []), line("원인", x.cause), line("해결", x.todo), ...(x.count > 1 ? [el("small", {}, `이 주행 ${got.minutes}분에 ${x.count}번 나옴` + (x.count > got.minutes / 2 ? ". 흔해서 이번 원인이 아닐 수 있습니다." : ""))] : []))));
  if (got.found.length) parts.push(el("small", {}, "값은 로그에서 잰 것이고, 원인과 해결은 그 종류에서 흔한 것을 적은 추정입니다."));
  if (got.changes.length) parts.push(el("h3", {}, why.m.kind === "mark" ? "누르기 전에 바뀐 것" : "앞뒤로 바뀐 것"), el("ul", { class: "changes" }, ...got.changes.map(([dt, text]) => el("li", { title: "이 순간으로 이동", onclick: () => seek(why.m.t + dt - .5 - D.t0, playing) }, el("span", {}, `${dt > 0 ? "+" : "−"}${Math.abs(dt).toFixed(1)}초`), el("span", {}, text)))));
  const old = box.querySelector(".log"), end = !old || old.scrollTop + old.clientHeight > old.scrollHeight - 30, at = old ? old.scrollTop : 0;
  box.replaceChildren(...parts);
  const log = box.querySelector(".log");
  if (log) log.scrollTop = end ? log.scrollHeight : at;
  if (focus && $("why-note")) { $("why-note").focus(); $("why-note").setSelectionRange(...focus); }
}
