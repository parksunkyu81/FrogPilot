"use strict";
// Problems of every drive in one list, and the AI fix: choose, run, read the result, apply or throw away.
let P = null, picked = new Set(), openKinds = new Set(), openCases = new Set(), area = "전체", recent = 10, onDay = "", byDate = localStorage.getItem("problems-order") === "date", job = null, jobTimer = 0;
const RUN = ["copy", "base", "ai", "verify", "push"], RUN_NAMES = ["코드 복사", "고치기 전 검사", "AI가 원인 분석과 수정", "고친 뒤 검사", "커밋과 푸시"], LIVE = [...RUN, "waiting", "removing"];
const post = async (url, data) => {
  const r = await fetch(url, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(data || {}) });
  const body = await r.json().catch(() => ({}));
  if (!r.ok) throw new Error(body.error || `요청이 실패했습니다 (${r.status})`);
  return body;
};

let returnTo = "problems";                       // the view a scene was opened from
function showView(name) {
  if (name !== "play") pause();
  for (const [id, box] of [["play", document.querySelector("main")], ["play", $("info")], ["problems", $("problems")], ["analysis", $("analysis")]]) box.hidden = id !== name;
  for (const id of ["play", "analysis", "problems"]) $("view-" + id).setAttribute("aria-selected", id === name);
  if (name === "problems") { loadProblems(); loadJobs(); loadRedo(); } else if (name === "analysis") { say(""); if (!redo) loadRedo(); loadAnalysis(); } else draw();
}
$("view-analysis").onclick = $("analysis-open").onclick = () => showView("analysis");
$("view-play").onclick = () => showView("play");
$("view-problems").onclick = () => showView("problems");
document.addEventListener("click", (e) => { if (e.target.closest && e.target.closest(".drive") && !$("problems").hidden) showView("play"); });

async function loadProblems() {
  try { P = await (await get("/api/problems")).json(); }
  catch (e) { $("problems-note").textContent = "문제점을 불러오지 못했습니다: " + e.message; return; }
  const known = new Set(P.problems.flatMap((p) => p.moments.map((m) => m.key)));
  picked = new Set([...picked].filter((k) => known.has(k)));
  drawProblems();
}

// a moment belongs to the day its drive began, as in the list of drives
const NO_DAY = "날짜 모름";
const dayOf = (x) => x.start ? x.label.slice(0, 10) : NO_DAY;
const dayName = (d) => d === NO_DAY ? d : `${d} (${"일월화수목금토"[new Date(d + "T00:00").getDay()]})`;
const newest = (a, b) => (b.start || 0) - (a.start || 0) || b.route.localeCompare(a.route) || b.t - a.t;
const inOrder = (moments, usual) => byDate ? [...moments].sort(newest) : usual ? [...moments].sort(usual) : moments;
// the rows of moments, with a line for every day when they are in the order of time
function dayRows(moments, row) {
  let last = null;
  return moments.flatMap((m) => { const d = dayOf(m), head = byDate && !onDay && d !== last ? [el("div", { class: "moment-day" }, `${dayName(d)} · ${moments.filter((x) => dayOf(x) === d).length}번`)] : []; last = d; return [...head, row(m)]; });
}

// the drives being looked at: those of one day, the newest n, or all
function shown() {
  const routes = [...app.drives].filter((r) => r.start).sort((a, b) => b.start - a.start).map((r) => r.route), few = recent ? new Set(routes.slice(0, recent)) : null;
  const keep = onDay ? (m) => dayOf(m) === onDay : few ? (m) => few.has(m.route) : () => true;
  return P.problems.filter((p) => area === "전체" || p.area === area).map((p) => {
    const moments = inOrder(p.moments.filter(keep)), aside = p.aside.filter(keep), again = moments.filter((m) => m.case === "again").length;
    return { ...p, moments, aside, again, worst: moments.filter((m) => m.level > 1).length, drives: new Set(moments.map((m) => m.route)).size };
  }).filter((p) => p.moments.length || p.aside.length).sort((a, b) => (b.id === "mark" && b.moments.length > 0) - (a.id === "mark" && a.moments.length > 0) || (b.again > 0) - (a.again > 0) || b.worst - a.worst || b.moments.length - a.moments.length);
}

function drawProblems() {
  if (!P) return;
  const list = shown(), fixed = P.problems.reduce((s, p) => s + p.fixed, 0), areas = ["전체", ...new Set(P.problems.map((p) => p.area))];
  $("problems-note").replaceChildren(el("small", {}, `정해진 기준값을 넘은 장면만 종류별로 모았습니다. 기준은 제목 아래에 있고, 많이 넘은 장면은 '심함'입니다. 주행 중 RPM 칸을 눌러 표시한 장면은 맨 위에 나옵니다. 종합 점수의 감점 장면과는 다릅니다. ATC 회전은 지금 코드로 다시 판정한 결과입니다. 이미 고친 장면과 코드로 고칠 수 없는 장면은 발생 횟수에서 뺐고, 문제를 펼치면 아래에 원인별로 보입니다.` + (fixed ? ` 차에서는 불합격이었지만 지금 코드에서 해결된 항목 ${fixed}개는 뺐습니다.` : "")));
  const button = (name, on, go) => el("button", { "aria-pressed": on, onclick: () => { go(); drawProblems(); } }, name);
  $("problems-filter").replaceChildren(...[[5, "최근 주행 5개"], [10, "최근 주행 10개"], [0, "모든 주행"]].map(([n, name]) => button(name, !onDay && recent === n, () => { recent = n; onDay = ""; dropHidden(); })), dayPicker(),
    el("span", {}, " "), ...areas.map((a) => button(a, area === a, () => { area = a; dropHidden(); })),
    el("span", {}, " "), ...[[false, "심한 순"], [true, "날짜순"]].map(([x, name]) => button(name, byDate === x, () => { byDate = x; localStorage.setItem("problems-order", x ? "date" : "worst"); })));
  const top = $("problems-list");
  top.replaceChildren(...list.map(drawProblem));
  if (!list.length) top.append(el("p", {}, onDay ? "고른 날짜에는 해당하는 문제가 없습니다." : "해당하는 문제가 없습니다."));
  drawReasons(list);
  drawBar(list);
}
// what the code cannot help, in every problem together: how often, and what could be done instead
function drawReasons(list) {
  const box = $("reasons"), moments = list.flatMap((p) => p.aside.filter((m) => m.case === "limit")), rows = (P.reasons || []).map((r) => [r, moments.filter((m) => m.reason === r.id)]).filter(([, x]) => x.length);
  box.hidden = !rows.length;
  if (box.hidden) return;
  const often = (x) => { const n = x.filter((m) => m.place).length; return n ? [el("small", { class: "why" }, `${n}번은 다른 주행에서도 같은 곳에서 났습니다.`)] : []; };
  box.replaceChildren(el("h2", {}, `코드로 못 고침 ${moments.length}번`), el("div", { class: "job" }, el("table", {}, el("thead", {}, el("tr", {}, ...["원인", "발생", "주행", "대신 할 수 있는 일"].map((x) => el("th", {}, x)))),
    el("tbody", {}, ...rows.map(([r, x]) => el("tr", {}, el("td", {}, chip(r.id, r.name)), el("td", {}, `${x.length}번`), el("td", {}, `${new Set(x.map((m) => m.route)).size}개`), el("td", {}, `${r.what} ${r.todo}`, ...often(x)))))),
    el("small", {}, "로그 값으로 분명한 장면은 재생기가 나누고, 나머지는 AI가 본 이유를 씁니다. 애매한 장면은 문제로 남깁니다. 차 코드가 바뀌면 조향 힘 한계 장면은 자동으로 다시 돌려 봅니다."), el("p", { id: "limits-state", role: "status" })));
  showLimits(limitsState);
}
let limitsState = {};
function showLimits(s) {
  limitsState = s;
  const line = $("limits-state");
  if (line) line.textContent = s.busy ? `차 코드가 바뀌어 조향 힘 한계 장면을 다시 확인하는 중 ${s.done}/${s.total}` : s.error ? `다시 확인하지 못했습니다: ${s.error}` : "";
}
function dayPicker() {
  const count = new Map(app.drives.map((r) => [dayOf(r), 0]));
  for (const p of P.problems) if (area === "전체" || p.area === area) for (const m of p.moments) count.set(dayOf(m), (count.get(dayOf(m)) || 0) + 1);
  if (onDay && !count.has(onDay)) count.set(onDay, 0);
  const days = [...count.keys()].sort((a, b) => (a === NO_DAY) - (b === NO_DAY) || (a < b ? 1 : -1));
  const box = el("select", { id: "problems-day", "aria-label": "날짜 고르기", class: onDay ? "on" : "", onchange: (e) => { onDay = e.target.value; dropHidden(); drawProblems(); $("problems-day").focus(); } },
    el("option", { value: "" }, "날짜 고르기"), ...days.map((d) => el("option", { value: d }, `${dayName(d)} · ${count.get(d)}번`)));
  box.value = onDay;
  return box;
}
// what cannot be seen is not sent to the AI
function dropHidden() { const seen = new Set(shown().flatMap((p) => p.moments.map((m) => m.key))); picked = new Set([...picked].filter((k) => seen.has(k))); }

// moments that are no problem any more, or never were one of the code: set apart below the others
const ASIDE = [["checking", "수정됨, 확인 중", "수정 전 코드로 달린 장면입니다. 앞으로의 주행에서 다시 나는지 봅니다."], ["solved", "해결됨", "고친 뒤 다시 나지 않았거나, 재생으로 해결을 확인했습니다."]];
// [id, name, about, is it this moment?]: the reasons the code cannot help come from the server (causes.py)
const asides = () => [...ASIDE.map(([id, name, about]) => [id, name, about, (m) => m.case === id]), ...(P.reasons || []).map((r) => [r.id, r.name, "코드로 못 고침. " + r.what, (m) => m.case === "limit" && m.reason === r.id]),
  ["limit", "코드로 못 고침", "차 코드가 원인이 아닌 장면입니다.", (m) => m.case === "limit" && !(P.reasons || []).some((r) => r.id === m.reason)]];
const chip = (kind, text) => el("span", { class: "case-badge " + kind }, text);
const fixText = (m) => m.fix ? `수정 ${m.fix.commit.slice(0, 9)} (${m.fix.date})` : "";

function drawProblem(p) {
  const n = p.moments.filter((m) => picked.has(m.key)).length, open = openKinds.has(p.id);
  const all = el("input", { type: "checkbox", "aria-label": p.title + " 고르기", onchange: (e) => { for (const m of p.moments) e.target.checked ? picked.add(m.key) : picked.delete(m.key); drawProblems(); } });
  all.disabled = !p.moments.length; all.checked = n > 0 && n === p.moments.length; all.indeterminate = n > 0 && n < p.moments.length;
  const flip = () => { open ? openKinds.delete(p.id) : openKinds.add(p.id); drawProblems(); };
  const chips = [...(p.again ? [chip("again", `다시 발생 ${p.again}`)] : []), ...asides().flatMap(([id, name, , mine]) => { const k = p.aside.filter(mine).length; return k ? [chip(id, `${name} ${k}`)] : []; })];
  const box = el("div", { class: "problem" + (n ? " on" : "") + (p.moments.length ? "" : " quiet") }, el("div", { class: "head" }, all,
    el("button", { class: "name", onclick: flip }, p.title, ...chips, el("small", {}, `${p.area} · ${p.replay ? "고친 뒤 재생으로 확인됨" : SCENES.includes(p.id) ? "고친 뒤 장면을 다시 돌려 볼 수 있음, 마지막 확인은 실제 주행" : "효과는 실제 주행으로 확인"}`), el("small", { class: "rule" }, `기준: ${p.rule}`)),
    el("div", { class: "num" }, `${p.moments.length}번`, el("small", {}, "발생")), el("div", { class: "num" }, `${p.drives}개`, el("small", {}, "주행")),
    el("div", { class: "num" }, `${p.worst}번`, el("small", {}, "심함")),
    el("button", { class: "fold", "aria-expanded": open, "aria-label": p.title + " 장면 보기", onclick: flip }, open ? "▲" : "▼")));
  if (!open) return box;
  const stamp = (m) => el("span", {}, m.start ? m.label.slice(5, 10) + (m.t0 == null ? "" : " " + wall(m.start, m.t - m.t0)) : m.route.slice(0, 8));
  const look = (m) => el("button", { onclick: () => { returnTo = "problems"; showView("play"); openAt(m.route, m.t, { ...m, title: p.title }); } }, "보기");
  const back = (m, on, name) => el("button", { onclick: async (e) => { say(""); e.target.disabled = true; try { await post("/api/problems/back", { key: m.key, on }); } catch (x) { say(x); } loadProblems(); } }, name);
  const again = (m) => canRedo(p.id) ? [el("button", { title: "작업 폴더의 지금 코드로 이 장면을 다시 달려 봅니다", onclick: () => startRedo([m.key]) }, "다시 돌리기")] : [];
  const small = (...parts) => { const text = parts.filter(Boolean).join(" · "); return text ? [el("small", { class: "why" }, text)] : []; };
  if (p.moments.length) box.append(el("div", { class: "moments" }, ...dayRows(p.moments, (m) => {
    const c = el("input", { type: "checkbox", "aria-label": "이 장면 고르기", onchange: (e) => { e.target.checked ? picked.add(m.key) : picked.delete(m.key); drawProblems(); } });
    c.checked = picked.has(m.key);
    return el("div", { class: "moment" }, c, stamp(m), el("span", {}, m.text, ...(m.case === "again" ? [chip("again", "다시 발생")] : m.driven === "eased" ? [chip("checking", "코드가 바뀌어 되돌림")] : []),
      ...small(m.note, fixText(m), m.looked && "AI가 봤지만 고치지 못함" + (m.why ? ": " + m.why : ""), m.back && "직접 다시 문제로 돌린 장면")),
      el("span", { class: "num" + (m.level > 1 ? " worst" : "") }, m.level > 1 ? "심함" : ""), el("span", { class: "acts" }, ...(m.back ? [back(m, false, "되돌리기 취소")] : []), ...again(m), look(m)));
  })));
  for (const [id, name, about, mine] of asides()) {
    const those = inOrder(p.aside.filter(mine), (a, b) => (b.place || 0) - (a.place || 0)), key = p.id + id, on = openCases.has(key);
    if (!those.length) continue;
    box.append(el("div", { class: "aside" }, el("button", { class: "aside-head", "aria-expanded": on, onclick: () => { on ? openCases.delete(key) : openCases.add(key); drawProblems(); } }, `${on ? "▲" : "▼"} ${name} ${those.length}번`, el("small", {}, " " + about)),
      ...(on ? dayRows(those, (m) => el("div", { class: "moment aside-row" }, el("span", { class: "tick" }, id === "solved" ? "✓" : ""), stamp(m), el("span", {}, m.text, ...small(m.why && m.by === "ai" ? "AI: " + m.why : m.why, fixText(m), m.note, m.place && `같은 곳에서 주행 ${m.place}개에 나옴`)),
        el("span", {}), el("span", { class: "acts" }, ...(m.sure ? [] : [back(m, true, "다시 문제로 보기")]), ...(p.replay ? [] : again(m)), look(m)))) : [])));
  }
  return box;
}

function drawBar(list = P ? shown() : []) {
  const kinds = list.filter((p) => p.moments.some((m) => picked.has(m.key))), busy = job && (RUN.includes(job.step) || job.step === "ready"), ai = P && P.ai;
  $("fix-chosen").textContent = picked.size ? `고른 문제 ${kinds.length}가지, 장면 ${picked.size}개: ${kinds.map((p) => p.title).join(", ")}` : "AI가 고칠 문제를 위에서 고르세요. 한 번에 한 가지씩 맡기면 결과를 확인하기 쉽습니다.";
  if (busy) $("fix-chosen").append(" ", el("small", { class: "low" }, job.step === "ready" ? "앞 결과가 아래에서 확인을 기다립니다. 적용하거나 버린 뒤 새로 맡길 수 있습니다." : "AI가 일하는 중입니다."));
  $("fix-go").disabled = !picked.size || busy || !(ai && ai.installed && ai.signed_in);
  $("fix-copy").disabled = !picked.size;
  $("redo-go").disabled = !picked.size || !!(redo && redo.busy);
  const s = $("fix-setup");
  s.hidden = !ai || (ai.installed && ai.signed_in);
  if (!s.hidden) s.replaceChildren(el("b", {}, ai.installed ? "Claude Code에 로그인이 필요합니다." : "AI 수정 버튼을 쓰려면 Claude Code를 한 번 설치해야 합니다."),
    el("ol", {}, ...(ai.installed ? [] : [el("li", {}, "PowerShell에서 설치: ", el("code", {}, "winget install Anthropic.ClaudeCode"))]), el("li", {}, "새 PowerShell 창에서 로그인: ", el("code", {}, "claude auth login")), el("li", {}, "재생기를 닫고 다시 열기")),
    el("small", {}, "그 전에는 '요청문 복사'를 눌러 Claude 앱의 이 폴더 대화창에 붙여 넣으면 같은 일을 맡길 수 있습니다."));
}

const say = (e) => { $("fix-error").textContent = $("analysis-error").textContent = e ? e.message || e : ""; };
const request = () => ({ moments: [...picked], note: $("fix-note").value, auto: $("fix-auto").checked });
$("fix-auto").checked = $("analysis-auto").checked = localStorage.getItem("fix-auto") !== "no";
$("fix-auto").onchange = (e) => { $("analysis-auto").checked = e.target.checked; localStorage.setItem("fix-auto", e.target.checked ? "yes" : "no"); };
$("fix-go").onclick = async () => {
  say(""); $("fix-go").disabled = true;
  try { await post("/api/fix", request()); picked.clear(); $("fix-note").value = ""; drawProblems(); await loadJobs(); $("fix-jobs").scrollIntoView({ behavior: "smooth" }); }
  catch (e) { say(e); drawBar(); }
};
// from the panel of causes and the AI's view of a drive: the scenes are chosen and what was found is written down, the owner presses the button
async function toFix(keys, note) {
  recent = 0; onDay = ""; area = "전체"; picked = new Set(keys);
  showView("problems");
  await loadProblems();
  picked = new Set(P ? P.problems.flatMap((p) => p.moments.map((m) => m.key)).filter((k) => keys.includes(k)) : []);
  $("fix-note").value = note.slice(0, 2000);
  drawProblems();
  $("fix-bar").scrollIntoView({ block: "end" });
  $("fix-go").focus();
}
$("fix-copy").onclick = async () => {
  say("");
  try { await navigator.clipboard.writeText((await post("/api/brief", request())).text); $("fix-copy").textContent = "복사했습니다"; setTimeout(() => { $("fix-copy").textContent = "요청문 복사"; }, 2000); }
  catch (e) { say(e); }
};

// *** the same scene again with other code: is the problem gone? ***
const SCENES = ["track", "center", "shake", "jerk", "close", "hard"];      // rerun.py JUDGED
let redo = null, redoTimer = 0, redoWait = null;                            // redoWait: the clip that is waiting for its result
const canRedo = (kind) => !redo || redo.kinds.includes(kind);
const LIMITS = "앞차, 모델의 경로 계획, 운전자의 조작은 그때 그대로 두고 차의 반응은 지난 주행에서 잰 값으로 계산합니다. 마지막 확인은 실제 주행입니다.";
const stateChip = (r) => el("span", { class: "case-badge redo-" + r.state }, (redo && redo.names[r.state]) || r.state);

async function startRedo(keys) {
  say("");
  try { await post("/api/again", { moments: keys }); }
  catch (e) { say(e); $("clip-result").hidden = false; $("clip-result").textContent = e.message; redoWait = null; return; }
  await loadRedo();
  if (!$("problems").hidden) $("redo").scrollIntoView({ behavior: "smooth", block: "nearest" });
}
async function loadRedo() {
  clearTimeout(redoTimer);
  try { redo = await (await get("/api/again")).json(); } catch { redoTimer = setTimeout(loadRedo, 3000); return; }
  drawRedo();
  if (redo.busy) { redoTimer = setTimeout(loadRedo, 800); return; }
  const wait = redoWait; redoWait = null;
  if (!wait || !clip || !clip.moment || clip.moment.key !== wait) return;
  const r = redo.rows.find((x) => x.key === wait);
  if (r) await putRedo(r); else { $("clip-run").disabled = false; $("clip-result").textContent = redo.error || "결과가 없습니다."; }
}
const redoStep = () => `다시 돌리는 중${redo && redo.total ? ` ${redo.done}/${redo.total}` : ""} … 장면 하나에 10~20초쯤 걸립니다.`;
function drawRedo() {
  const box = $("redo");
  $("redo-go").disabled = !picked.size || redo.busy;
  if (redoWait && redo.busy) { $("clip-result").hidden = false; $("clip-result").textContent = redoStep(); }
  box.hidden = !redo.busy && !redo.rows.length && !redo.error;
  if (box.hidden) return;
  const n = (s) => redo.rows.filter((r) => r.state === s).length, count = Object.entries(redo.names).filter(([s]) => n(s)).map(([s, name]) => `${name} ${n(s)}개`).join(", ");
  box.replaceChildren(el("h2", {}, "지금 코드로 다시 돌려 본 결과"), el("div", { class: "job" }, ...(redo.busy ? [el("p", { role: "status" }, redoStep())] : redo.error ? [el("p", { class: "bad" }, redo.error)] :
    [el("p", {}, el("b", {}, count)), redoTable(redo.rows), el("small", {}, LIMITS)])));
}
// rows of rerun.row(): from the working folder, or of an AI fix
const redoTable = (rows) => el("table", { class: "redo-table" }, el("thead", {}, el("tr", {}, ...["주행", "문제", "결과", "고치기 전 → 고친 뒤", ""].map((x) => el("th", {}, x)))), el("tbody", {}, ...rows.map((r) => {
  const m = r.moment;
  return el("tr", {}, el("td", {}, m.start ? `${m.label.slice(5, 10)} ${m.t0 == null ? "" : wall(m.start, m.t - m.t0)}` : m.route.slice(0, 8)), el("td", {}, m.title), el("td", {}, stateChip(r)),
    el("td", {}, r.text, ...r.new.map((x) => el("small", { class: "why bad" }, "새로 생긴 문제: " + x))),
    el("td", {}, el("button", { onclick: async () => { showView("play"); await openAt(m.route, m.t, m); if (clip && clip.moment === m) putRedo(r); } }, "전후 보기")));
})));

// the bar over the player, for the moment being played. r: its result, or null
function showRedo(r) {
  const m = clip && clip.moment;
  $("clip-run").hidden = !m || !m.key || !canRedo(m.kind || m.key.split("@")[0]);
  $("clip-run").disabled = !!(redoWait && m && redoWait === m.key);
  $("clip-result").hidden = !r;
  if (r) $("clip-result").replaceChildren(stateChip(r), " " + r.text, ...r.new.map((x) => el("span", { class: "low" }, " · 새로 생긴 문제: " + x)),
    ...(D.redo ? [el("small", {}, el("i", { class: "redo-key" }), "보라색 점선이 고친 코드로 다시 달린 차입니다. 영상과 다른 선은 그때 기록입니다.")] : []));
}
async function putRedo(r) {
  let s = null;
  try { if (r.file && r.state !== "failed") s = await (await get(`/api/again/${r.file}`)).json(); } catch { s = null; }
  if (!clip || !clip.moment || clip.moment.key !== r.key) return;
  if (s) {
    const t = s.t.map((x) => x - D.t0), a = t[0], b = t[t.length - 1];
    const on = (y) => D.t.map((x) => { if (x < a || x > b) return null; const i = lower(t, x), j = Math.min(i + 1, t.length - 1); return y[i] + (j > i ? (y[j] - y[i]) * (x - t[i]) / (t[j] - t[i]) : 0); });
    D.redo = { kph: on(s.kph), a: on(s.a), cmd: on(s.cmd).map((x, i) => D.signals.long[i] > 0 ? x : null), side: on(s.side) };
  }
  showRedo(r);
  seek(clip.a, true);
}
$("clip-run").onclick = (e) => { e.target.blur(); if (!clip || !clip.moment) return; redoWait = clip.moment.key; e.target.disabled = true; startRedo([redoWait]).then(() => { if (!redoWait) e.target.disabled = false; }); };
$("redo-go").onclick = () => startRedo([...picked]);

// *** the AI's work ***
let seen = "";                                    // the state of all jobs at the last look
const openJobs = new Map();                       // earlier jobs shown in full: id -> data (null until read)
async function loadJobs() {
  clearTimeout(jobTimer);
  if ($("problems").hidden) return;
  try {
    const all = await (await get("/api/fix")).json(), was = seen;
    job = all.length ? await (await get(`/api/fix/${all[0].id}`)).json() : null;
    seen = all.map((j) => j.id + j.step + (j.commit || "") + (j.error || "")).join();
    if (was && was !== seen) loadProblems();
    for (const id of openJobs.keys()) if (all.some((j) => j.id === id)) openJobs.set(id, await (await get(`/api/fix/${id}`)).json()); else openJobs.delete(id);
    if (!job || all.some((j) => LIVE.includes(j.step)) || was !== seen || !$("fix-jobs").children.length) drawJobs(all);
    drawBar();
  } catch (e) { say(e); }
  jobTimer = setTimeout(loadJobs, job && RUN.includes(job.step) ? 1500 : 5000);
}

function drawJobs(all) {
  const old = $("fix-jobs").querySelector(".log"), end = !old || old.scrollTop + old.clientHeight > old.scrollHeight - 30, at = old ? old.scrollTop : 0;
  $("fix-jobs").replaceChildren(...(job ? [el("h2", {}, "AI가 한 일"), drawJob(job)] : []), ...all.slice(1).map((j) => {
    const full = openJobs.get(j.id), flip = () => { full ? openJobs.delete(j.id) : openJobs.set(j.id, null); seen = ""; loadJobs(); };
    const button = el("button", { class: "more", "aria-expanded": !!full, onclick: flip }, full ? "접기" : j.step === "applied" || j.step === "blocked" ? "열어서 콤마3에 넣기" : "열기");
    if (!full) return el("div", { class: "job" }, button, el("b", {}, `${when(j)} · ${j.steps}`), el("div", {}, el("small", {}, titles(j))));
    const box = drawJob(full);
    box.prepend(button);
    return box;
  }));
  const log = $("fix-jobs").querySelector(".log");
  if (log) log.scrollTop = end ? log.scrollHeight : at;
}
const when = (j) => { const d = new Date(j.began * 1000), two = (x) => String(x).padStart(2, "0"); return `${two(d.getMonth() + 1)}-${two(d.getDate())} ${two(d.getHours())}:${two(d.getMinutes())}`; };
const titles = (j) => [...new Set(j.moments.map((m) => m.title))].join(", ") + ` (장면 ${j.moments.length}개)`;
const act = (j, what, ask) => async (e) => {
  if (ask && !confirm(ask)) return;
  say(""); e.target.disabled = true;
  try { await post(`/api/fix/${j.id}/${what}`); } catch (x) { say(x); $($("analysis").hidden ? "fix-error" : "analysis-error").scrollIntoView({ block: "center" }); }
  if (!$("analysis").hidden) { anJobs = ""; return followAnalysis(); }
  job = null; seen = ""; await Promise.all([loadProblems(), loadJobs()]);
};

function drawJob(j) {
  const box = el("div", { class: "job" }, el("h3", {}, `${when(j)} · ${j.steps}`), el("div", {}, el("small", {}, titles(j)))), running = RUN.includes(j.step);
  if (running) {
    const k = RUN.indexOf(j.step);
    box.append(el("div", { class: "steps" }, ...RUN_NAMES.map((n, i) => el("span", i === k ? { class: "now" } : {}, `${i < k ? "✓" : i + 1 + "."} ${n}` + (i === k && j.progress ? ` ${j.progress[0]}/${j.progress[1]}` : "") + (i === k ? ` … ${mmss(Date.now() / 1000 - j.began)}` : "")))));
    box.append(el("div", { class: "log" }, j.log.map(([, t]) => t).join("\n")), el("div", { class: "row" }, el("button", { onclick: act(j, "stop") }, "멈추기")));
    return box;
  }
  if (j.step === "waiting" || j.step === "removing" || j.step === "in_car" || j.step === "blocked" || j.step === "removed") box.append(delivery(j));
  if (j.error) box.append(el("p", { class: "bad" }, j.error));
  if (j.answer) box.append(el("h4", {}, "AI의 설명"), el("div", { class: "answer" }, ...rich(j.answer)));
  if (j.compare) box.append(...result(j));
  if (j.diff) box.append(el("details", {}, el("summary", {}, `바뀐 코드 보기 (파일 ${j.files.length}개: ${j.files.map(([, n]) => n.split("/").pop()).join(", ")})`),
    el("pre", {}, ...j.diff.split("\n").map((l) => el("span", { class: /^\+(?!\+\+)/.test(l) ? "add" : /^-(?!--)/.test(l) ? "del" : "" }, l + "\n")))));
  if (j.log.length) box.append(el("details", {}, el("summary", {}, "일한 과정"), el("div", { class: "log" }, j.log.map(([, t]) => t).join("\n"))));
  if (j.step === "ready") {
    const apply = el("button", { onclick: act(j, "apply", "이 PC의 작업 폴더에 고친 코드를 넣습니다. 커밋과 푸시는 하지 않으므로 차에는 아직 들어가지 않습니다. 적용할까요?") }, "내 코드에만 적용");
    apply.disabled = j.outside.length > 0;
    if ((j.doubts || []).length) box.append(el("h4", {}, "자동으로 콤마3에 넣지 않은 이유"), el("ul", {}, ...j.doubts.map((x) => el("li", {}, x))));
    box.append(el("div", { class: "row" }, carButton(j), apply, el("button", { onclick: act(j, "discard", "이 결과를 버릴까요? 되돌릴 수 없습니다.") }, "버리기")));
  }
  if (j.step === "applied") box.append(el("p", {}, "작업 폴더에만 적용했습니다. 차에는 아직 들어가지 않았습니다."), el("div", { class: "row" }, carButton(j), ...(j.commit ? [] : [el("button", { onclick: act(j, "undo", "적용한 코드를 빼고 전으로 되돌릴까요?") }, "적용 되돌리기")])));
  return box;
}

const carButton = (j) => el("button", { class: "main", onclick: act(j, "to_car", (((j.doubts || []).length ? "확인이 필요한 점: " + j.doubts.join(", ") + "\n\n" : "") + "고친 코드를 커밋하고 GitHub에 푸시한 뒤, 콤마3에서 git pull을 하고 다시 켭니다. 주행 중이면 끝날 때까지 기다립니다. 넣을까요?")) }, "콤마3에 넣기");
function delivery(j) {
  const out = j.out, c = j.car, at = c ? new Date(c.time * 1000).toTimeString().slice(0, 5) : "";
  const box = el("div", { class: "delivery " + j.step }, el("b", {}, { waiting: "콤마3에 넣는 중", removing: "차에서 빼는 중", in_car: "✓ 콤마3에 들어갔습니다", removed: "✓ 차에서 뺐습니다", blocked: "콤마3에 넣지 못했습니다" }[j.step]),
    el("div", {}, c ? `${c.text} (${at} 확인)` + (c.detail ? ` ${c.detail}` : "") : "콤마3에 연결하는 중 …"), ...(j.commit ? [el("small", {}, `${out ? "빼는 커밋" : "커밋"} ${j.commit.slice(0, 9)}` + (LIVE.includes(j.step) ? ". 재생기를 켜 두면 45초마다 다시 확인합니다." : ""))] : []));
  const row = el("div", { class: "row" });
  if (j.step === "blocked") row.append(el("button", { onclick: act(j, "to_car") }, "다시 시도"));
  if (j.commit && !out && !j.by_hand) row.append(el("button", { onclick: act(j, "take_out", "이 수정을 되돌리는 커밋을 만들어 푸시하고 콤마3에서 뺍니다. 뺄까요?") }, "차에서 빼기"));
  if (row.children.length) box.append(row);
  return box;
}

// the AI writes **bold** and `code`
const rich = (text) => text.split(/(\*\*[^*\n]+\*\*|`[^`\n]+`)/).map((x) => /^\*\*.+\*\*$/.test(x) ? el("b", {}, x.slice(2, -2)) : /^`.+`$/.test(x) ? el("span", { class: "cmd" }, x.slice(1, -1)) : x);
// test files that were there before and lost or changed a line: only adding tests is what the AI is asked to do
const testsCut = (j) => (j.diff || "").split(/^diff --git /m).filter((f) => /\/tests\//.test(f.split("\n")[0]) && !/^new file/m.test(f) && /^-(?!-- )/m.test(f)).length;

function result(j) {
  const c = j.compare, t = j.tests, was = new Set((j.tests_before || { failed: [] }).failed), fresh = t.failed.filter((x) => !was.has(x));
  const n = (s) => j.targets.filter((x) => x.state === s).length, worse = c.turns.filter((q) => q.kind === "worse"), replayed = j.targets.length - n("drive");
  const line = (bad, text) => el("li", bad ? { class: "bad" } : {}, text), rule = [];
  if (replayed) rule.push(line(n("still") > 0, `고른 장면 ${replayed}개: 해결 ${n("fixed")}개, 그대로 ${n("still")}개` + (n("unknown") ? `, 판정 못 함 ${n("unknown")}개` : "")));
  const scenes = j.scenes || [], of = (s) => scenes.filter((x) => x.state === s).length, other = scenes.length - of("fixed") - of("still") - of("driver");
  if (scenes.length) rule.push(line(of("still") > 0 || scenes.some((x) => x.new.length || x.crash), `조향·가감속 장면 ${scenes.length}개를 다시 돌려 봄: 해결 ${of("fixed")}개, 그대로 ${of("still")}개` + (other ? `, 알 수 없음 ${other}개` : "") + (of("driver") ? `, 운전자가 끝내 판정 안 함 ${of("driver")}개` : "") + ". 마지막 확인은 실제 주행입니다."));
  if (n("drive") > scenes.length) rule.push(line(false, `다시 돌려 볼 수 없는 장면 ${n("drive") - scenes.length}개: 실제 주행으로 확인해야 합니다.`));
  rule.push(line(worse.length > 0, `모든 회전: 합격 ${c.count[0].pass} → ${c.count[1].pass}, 불합격 ${c.count[0].fail} → ${c.count[1].fail}, 나빠진 회전 ${worse.length}개, 헛신호 ${c.ghosts[0]} → ${c.ghosts[1]}`));
  rule.push(line(fresh.length > 0, `차 코드 시험: 통과 ${t.passed}개, 새로 실패 ${fresh.length}개` + (t.skipped.length ? `, 이 PC에서 못 돌린 시험 파일 ${t.skipped.length}개` : "")));
  const tests = testsCut(j);
  if (tests) rule.push(line(true, `AI가 원래 있던 시험 ${tests}개 파일의 내용을 바꾸거나 지웠습니다. 기준을 낮추지 않았는지 바뀐 코드를 확인하세요.`));
  if (j.outside.length) rule.push(line(true, `바꾸면 안 되는 파일을 고쳐 적용할 수 없습니다: ${j.outside.join(", ")}`));
  const out = [el("h4", {}, "재생기가 확인한 결과"), el("ul", {}, ...rule)];
  if (scenes.length) out.push(el("h4", {}, "고른 장면을 고친 코드로 다시 돌린 결과"), redoTable(scenes), el("small", {}, LIMITS));
  if (fresh.length) out.push(el("div", { class: "log" }, fresh.slice(0, 20).join("\n")));
  if (c.turns.length) out.push(el("table", {}, el("thead", {}, el("tr", {}, ...["주행", "회전", "고치기 전", "고친 뒤", "달라진 점", ""].map((x) => el("th", {}, x)))),
    el("tbody", {}, ...[...c.turns].sort((a, b) => (a.kind !== "worse") - (b.kind !== "worse")).slice(0, 60).map((q) => {
      const d = app.drives.find((r) => r.route === q.route);
      return el("tr", {}, el("td", {}, d && d.start ? `${d.label.slice(5, 10)} ${wall(d.start, q.t - q.t0)}` : q.route.slice(0, 8)), el("td", {}, `${q.side === "left" ? "좌" : "우"} ${q.angle}°`),
        el("td", {}, verdict(q.before)), el("td", {}, verdict(q.after)), el("td", { class: q.kind === "worse" ? "bad" : "" }, q.words.join(" · ")), el("td", {}, el("button", { onclick: () => { showView("play"); openAt(q.route, q.t); } }, "보기")));
    }))));
  return out;
}
