"use strict";
// One drive as the AI sees it: the indicators it goes by, what it wrote about them, asking it, and handing what it found to the AI fix (analysis.py).
let AN = null, anTimer = 0, anTurn = 0, anNote = "", anError = "", anJobs = "";       // AN: /api/analysis of the open drive. anJobs: the state of its fixes at the last look
const anLook = (s) => () => { returnTo = "analysis"; showView("play"); openAt(AN.facts.route, s.t, s.from == null ? null : { key: s.key, kind: s.kind, route: AN.facts.route, t: s.t, from: s.from, to: s.to, title: s.title, text: s.text }); };
const anTime = (t) => { const f = AN.facts; return f.start && f.t0 != null ? wall(f.start, t - f.t0) : mmss(t - (f.t0 || 0)); };
const day = (t) => { const d = new Date(t * 1000); return `${d.getMonth() + 1}월 ${d.getDate()}일 ${wall(t, 0, false)}`; };

async function loadAnalysis() {
  clearTimeout(anTimer);
  if ($("analysis").hidden || !D) return;
  const route = D.route;
  if (AN && AN.facts.route !== route) { AN = null; anNote = anError = ""; anJobs = ""; $("analysis-jobs").replaceChildren(); }
  if (!AN) $("analysis-head").replaceChildren(el("h2", {}, "AI 분석"), el("p", { role: "status" }, "지표를 모으는 중 …"));
  $("analysis-body").hidden = !AN;
  try { const got = await (await get(`/api/analysis/${route}`)).json(); if (!D || D.route !== route) return; AN = got; }
  catch (e) { $("analysis-head").replaceChildren(el("h2", {}, "AI 분석"), el("p", { class: "bad" }, "이 주행의 지표를 읽지 못했습니다: " + e.message)); anTimer = setTimeout(loadAnalysis, 5000); return; }
  $("analysis-body").hidden = false;
  drawAnalysis();
  followAnalysis();
}
// the running question every 1.5 s, else the fixes of this drive now and then
async function followAnalysis() {
  clearTimeout(anTimer);
  if ($("analysis").hidden || !AN) return;
  const mine = AN, turn = ++anTurn, old = () => AN !== mine || turn !== anTurn, running = () => mine.now && mine.now.step === "run";      // old: another look has begun since
  let live = false;
  try {
    if (running()) {
      mine.now = await (await get(`/api/analysis/${mine.facts.route}/now`)).json();
      if (old()) return;
      if (!running()) return loadAnalysis();
      drawAsk();
    }
    const all = (await (await get("/api/fix")).json()).filter((j) => j.moments.some((m) => m.route === mine.facts.route)), was = anJobs;
    live = all.some((j) => LIVE.includes(j.step));
    const state = all.map((j) => j.id + j.step + (j.commit || "") + (j.error || "")).join(), first = !mine.jobs;
    if (old()) return;
    mine.jobs = all;
    if (live || state !== was) {
      const full = await Promise.all(all.slice(0, 3).map(async (j) => (await get(`/api/fix/${j.id}`)).json()));
      if (old()) return;
      anJobs = state;
      drawAnalysisJobs(full);
      if (was && was !== state) return loadAnalysis();                    // a fix went on: the cases of the scenes are others now
    }
    if (first || state !== was) drawFindings();
  } catch { /* the program is busy or closed: once more */ }
  if (!old()) anTimer = setTimeout(followAnalysis, running() || live ? 1500 : 5000);
}

function drawAnalysis() {
  const f = AN.facts;
  $("analysis-head").replaceChildren(el("h2", {}, `AI 분석 · ${f.label}`), el("p", {}, `${f.km.toFixed(1)}km` + (f.minutes ? ` · ${f.minutes.toFixed(0)}분 · 평균 ${f.speed.toFixed(0)}km/h` : "") + `. 다른 주행은 왼쪽 목록에서 고르세요.`));
  drawFacts(); drawAsk(); drawFindings();
}

// *** the indicators: the same numbers the AI gets ***
function drawFacts() {
  const f = AN.facts, box = $("analysis-facts"), s = f.rating, part = (name, small, ...kids) => el("section", {}, el("h3", {}, name, ...(small ? [el("small", {}, " " + small)] : [])), ...kids);
  const row = (name, ...values) => el("div", { class: "metric" }, el("span", {}, name), el("span", {}, ...values));
  const bars = f.parts.map((p) => { const i = el("i"); i.style.width = (p.points || 0) + "%"; return el("div", { class: "part" }, el("span", {}, p.name), el("div", { class: "bar" }, i), el("b", {}, p.points === null ? "-" : p.points.toFixed(0))); });
  const count = (p) => [...Object.entries(p.aside).map(([k, n]) => chip(k, `${ASIDE.find((x) => x[0] === k)[1]} ${n}`)), ...Object.entries(p.reasons).map(([k, n]) => chip(k, `${AN_WHY[k]} ${n}`))];
  const left = f.problems.reduce((n, p) => n + p.left, 0), more = s && s.compare ? s.compare.rows.filter((r) => r.more) : [];
  const digits = (x) => x >= 10 ? x.toFixed(0) : x >= 1 ? x.toFixed(1) : x.toFixed(2);
  box.replaceChildren(
    part("종합 점수", "평소 주행이 70점", el("div", { class: "an-total" }, el("b", {}, f.total === null ? "-" : f.total.toFixed(0)), f.total === null ? " 2km보다 짧아 점수가 없습니다" : "점"), ...(f.total === null ? [] : bars)),
    part("운전자 평가", "P에서 누른 별", el("div", { class: "an-stars" + (s ? "" : " none") }, s ? starText(s.stars) : "평가하지 않음"),
      ...(s && s.compare ? [el("p", {}, el("small", {}, more.length ? "다른 주행보다 많았던 것: " + more.map((r) => r.name).join(", ") : "다른 주행보다 눈에 띄게 많았던 것이 없습니다."))] : [])),
    part(`문제 ${left}번`, "남은 것", ...f.problems.map((p) => el("div", { class: "an-problem" + (p.left ? "" : " quiet") }, el("span", {}, p.title, ...count(p)), el("span", {}, el("b", {}, `${p.left}번`), ...(p.worst ? [el("small", { class: "low" }, ` 심함 ${p.worst}`)] : [])))),
      ...(f.problems.length ? [] : [el("p", {}, "기준값을 넘은 장면이 없습니다.")])),
    ...(f.hands.length ? [part("운전자가 직접 조작", "크루즈나 조향이 켜진 동안", ...f.hands.map((h) => row(h.name, el("b", {}, `${h.count}번`))))] : []),
    ...(f.metrics.length ? [part("세부 값", f.like ? `/ 비슷한 속도의 주행 ${f.like}개의 가운데 값` : "", ...f.metrics.map((m) => row(m.name, el("b", {}, digits(m.value)), (m.usual == null ? "" : ` / ${digits(m.usual)}`) + ` ${m.unit}`)))] : []),
    el("small", {}, "AI도 이 숫자를 그대로 받습니다. 낮은 점수나 별만으로는 코드를 고치지 않습니다."));
}
const AN_WHY = { force: "조향 힘 한계", slow: "회전 감속 중 가스", driver: "운전자의 뜻", other: "내비·노면·기록" };

// *** asking ***
function drawAsk() {
  const box = $("analysis-ask"), now = AN.now, running = now && now.step === "run", kept = $("analysis-note"), focus = kept && document.activeElement === kept ? [kept.selectionStart, kept.selectionEnd] : null;
  const error = anError || (!running && AN.error) || "", bad = error ? [el("p", { class: "bad", role: "alert" }, error)] : [];
  if (running) {
    const old = box.querySelector(".log"), end = !old || old.scrollTop + old.clientHeight > old.scrollHeight - 30, at = old ? old.scrollTop : 0;
    box.replaceChildren(el("h3", {}, `AI가 분석하는 중 … ${mmss(Date.now() / 1000 - now.began)}`), ...(now.note ? [el("p", {}, el("small", {}, "물은 것: " + now.note))] : []), el("div", { class: "log" }, now.log.slice(-60).join("\n")),
      el("div", { class: "row" }, el("button", { onclick: async (e) => { e.target.disabled = true; await post("/api/analysis/stop").catch(() => {}); } }, "멈추기"), el("small", {}, "다른 화면이나 다른 주행을 봐도 계속합니다.")));
    const log = box.querySelector(".log");
    log.scrollTop = end ? log.scrollHeight : at;
    return;
  }
  const text = el("textarea", { id: "analysis-note", rows: 2, maxlength: 1000, "aria-label": "AI에게 물을 것", placeholder: "AI에게 묻거나 덧붙일 말 (선택). 예: 앞차가 출발할 때 왜 느렸나?", oninput: (e) => { anNote = e.target.value; } });
  text.value = anNote;
  box.replaceChildren(text, el("div", { class: "row" }, el("button", { id: "analysis-go", class: "main", onclick: askAnalysis }, AN.answers.length ? "다시 분석하기" : "AI 분석 요청"),
    el("small", {}, "이 주행의 로그와 코드를 읽기만 하고 고치지 않습니다. 3~15분쯤 걸리고, 답은 주행과 함께 저장됩니다.")), ...bad);
  if (focus) { text.focus(); text.setSelectionRange(...focus); }
}
async function askAnalysis() {
  const mine = AN;
  anError = "";
  $("analysis-go").disabled = true;
  try { mine.now = await post(`/api/analysis/${mine.facts.route}`, { note: anNote }); mine.error = null; } catch (e) { anError = e.message; }
  if (AN !== mine) return;
  drawAsk(); drawFindings();
  followAnalysis();
}

// *** what the AI wrote ***
const anOpen = new Set();                                                  // findings and earlier answers shown in full
function drawFindings() {
  const box = $("analysis-answer"), [last, ...before] = AN.answers;
  $("analysis-auto-label").hidden = !(last && last.findings.some((x) => x.scenes.some((s) => s.open)));
  box.replaceChildren(...(last ? drawAnswer(last, true) : AN.now && AN.now.step === "run" ? [] : [el("p", { class: "an-none" }, "이 주행은 아직 AI가 분석하지 않았습니다. 위에서 'AI 분석 요청'을 누르세요.")]),
    ...before.map((a) => fold("a" + a.ended, `이전 분석: ${day(a.ended)}${a.note ? ` · ${a.note.slice(0, 40)}` : ""}`, () => drawAnswer(a, false))),
    ...(AN.scenes.length ? [fold("scenes", `장면별로 물어본 답 ${AN.scenes.length}개`, () => AN.scenes.map((s) => el("div", { class: "finding" }, el("h4", {}, s.title, chip("", SOURCE[s.source] || "모름"), chip(s.sure, SURELY[s.sure] || "짐작")),
      el("div", { class: "scenes" }, sceneChip(sceneNow(s))), el("p", {}, ...rich(s.cause)), ...(s.fix ? [el("p", { class: "solution" }, ...rich(s.fix))] : []))))] : []));
}
const fold = (id, name, inside) => { const d = el("details", { class: "an-fold", ...(anOpen.has(id) ? { open: "" } : {}) }, el("summary", { onclick: () => { anOpen.has(id) ? anOpen.delete(id) : anOpen.add(id); } }, name)); d.append(...inside()); return d; };
// a scene of why.py as the problem list has it now
const sceneNow = (s) => { const m = AN.facts.problems.flatMap((p) => p.moments).find((x) => x.key === s.key); return { ...s, ...m, open: m && (m.case === "open" || m.case === "again"), case: m && m.case, word: "" }; };
const titleOf = (kind) => (AN.facts.problems.find((p) => p.id === kind) || {}).title || "장면";
const sceneChip = (s) => el("button", { class: "scene" + (s.open ? "" : " quiet"), title: (s.text ? s.text + ". " : "") + "누르면 이 장면을 재생합니다", onclick: anLook({ ...s, title: titleOf(s.kind) }) }, `▶ ${anTime(s.t)} ${titleOf(s.kind)}`, ...(!s.open && s.word ? [chip(s.case, s.word)] : []));

function drawAnswer(a, now) {
  const stale = [a.older.fixes && `그 뒤 차 코드에 수정 ${a.older.fixes}개가 들어갔습니다`, a.older.stars && "그 뒤 별점이 바뀌었습니다", a.older.longer && "그 뒤 이 주행의 로그가 더 들어왔습니다"].filter(Boolean);
  const took = Math.round((a.ended - a.began) / 60), code = a.code && a.code.commit ? `코드 ${a.code.commit.slice(0, 9)}${a.code.dirty ? "(커밋 안 한 변경 있음)" : ""}` : "";
  return [el("div", { class: "answer" }, el("h3", {}, "AI가 본 이 주행"), el("p", { class: "an-when" }, [`${day(a.ended)}에 분석`, code && code + "를 보고 씀", took ? `${took}분 걸림` : ""].filter(Boolean).join(" · ")),
    ...(stale.length && now ? [el("p", { class: "low" }, stale.join(". ") + ". 다시 분석하면 지금 것으로 봅니다.")] : []),
    el("p", {}, ...rich(a.summary || "")), ...(a.reply ? [el("h4", {}, "물은 것: " + (a.note || "")), el("p", {}, ...rich(a.reply))] : [])),
    ...(a.findings.length ? [el("h3", {}, `찾은 것 ${a.findings.length}가지`)] : [el("p", {}, el("small", {}, "따로 고칠 것을 찾지 못했습니다."))]), ...a.findings.map((x, i) => drawFinding(x, `${a.ended}-${i}`, now))];
}

const fixNote = (x) => ["앞선 AI 분석 (맞는지 확인하고 쓸 것): " + x.title, "원인: " + x.cause, x.fix && "해결책: " + x.fix, x.proof && "근거: " + x.proof].filter(Boolean).join("\n");
function drawFinding(x, id, now) {
  const open = x.scenes.filter((s) => s.open), keys = open.map((s) => s.key), code = x.source === "code", busy = (AN.jobs || []).find((j) => RUN.includes(j.step) || j.step === "ready");
  const mine = (AN.jobs || []).filter((j) => j.moments.some((m) => keys.includes(m.key) || x.scenes.some((s) => s.key === m.key)));
  const box = el("div", { class: "finding" }, el("h4", {}, x.title, chip("", SOURCE[x.source]), chip(x.sure, SURELY[x.sure])),
    ...(x.scenes.length ? [el("div", { class: "scenes" }, ...x.scenes.map(sceneChip))] : []),
    el("p", {}, ...rich(x.cause)), ...(x.fix ? [el("p", { class: "solution" }, ...rich(x.fix))] : []), ...(x.check ? [el("p", {}, el("i", {}, "확인할 것"), ...rich(x.check))] : []),
    ...(x.proof ? [fold("p" + id, "근거", () => [el("p", {}, ...rich(x.proof))])] : []));
  if (mine.length) box.append(el("p", {}, el("i", {}, "AI 수정"), ...mine.slice(0, 2).map((j) => el("button", { class: "scene", onclick: () => $("analysis-jobs").scrollIntoView({ behavior: "smooth" }) }, `${when(j)} ${j.steps}`))));
  if (!now) return box;
  if (!keys.length) { box.append(el("p", {}, el("small", {}, x.scenes.length ? "이미 고쳤거나 코드로 못 고치는 장면으로 나뉘어 AI 수정은 맡길 수 없습니다." : "문제 목록의 장면과 이어지지 않아 AI 수정은 맡길 수 없습니다."))); return box; }
  const go = el("button", { class: code ? "main" : "", onclick: (e) => startFix(e.target, x, keys) }, `장면 ${keys.length}개 AI 수정 맡기기`);
  go.disabled = !!busy;
  box.append(el("div", { class: "row" }, go, el("button", { title: "문제점 화면에서 장면과 덧붙일 말을 고친 뒤 직접 맡깁니다", onclick: () => toFix(keys, fixNote(x)) }, "골라서 맡기기"),
    ...(busy ? [el("small", {}, busy.step === "ready" ? "앞 결과를 아래에서 먼저 적용하거나 버려 주세요." : "AI가 앞의 것을 고치는 중입니다.")] : code ? [] : [el("small", {}, x.source === "unknown" ? "AI는 원인을 확실히 찾지 못했습니다." : "AI는 원인이 차 코드가 아니라고 보았습니다.")])));
  return box;
}

// *** on to the AI fix: the same job, checks and gate as in the list of problems (fix.py) ***
async function startFix(button, x, keys) {
  const auto = $("analysis-auto").checked;
  if (!confirm(`'${x.title}'의 장면 ${keys.length}개를 AI 수정에 맡깁니다. 코드의 복사본에서 고치고 재생기가 검사합니다.\n\n` +
    (auto ? "'자동으로 넣기'가 켜져 있습니다. 재생으로 확인된 ATC 수정은 검사를 모두 통과하면 콤마3까지 들어갑니다. 조향과 페달 수정은 확인을 기다립니다." : "결과는 확인을 기다립니다. 차에는 넣지 않습니다.") + "\n\n맡길까요?")) return;
  say(""); button.disabled = true;
  try { await post("/api/fix", { moments: keys, note: fixNote(x).slice(0, 2000), auto }); } catch (e) { say(e); button.disabled = false; return; }
  await followAnalysis();
  $("analysis-jobs").scrollIntoView({ behavior: "smooth" });
}
function drawAnalysisJobs(jobs) {
  const box = $("analysis-jobs"), old = box.querySelector(".log"), end = !old || old.scrollTop + old.clientHeight > old.scrollHeight - 30, at = old ? old.scrollTop : 0;
  const [first, ...rest] = jobs;
  box.replaceChildren(...(first ? [el("h3", {}, "이 주행의 AI 수정"), drawJob(first), ...rest.map((j) => fold(j.id, `${when(j)} · ${j.steps} · ${titles(j)}`, () => [drawJob(j)]))] : []));
  const log = box.querySelector(".log");
  if (log) log.scrollTop = end ? log.scrollHeight : at;
}
$("analysis-auto").onchange = (e) => { $("fix-auto").checked = e.target.checked; $("fix-auto").onchange(e); };
