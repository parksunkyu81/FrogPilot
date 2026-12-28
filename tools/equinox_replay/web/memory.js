"use strict";
// The remembered lane changes before a turn: on the turns and the map of the open drive, and all places in the ATC table, where they are corrected.
let MEM = null, memoryOnly = "use", memoryOpen = new Set(), memoryState = { busy: null, error: null, note: null };
const SIDE_NAME = { left: "좌회전", right: "우회전" };
const PLACE_COLOR = { on: "#0aac23", ready: "#fbb315", off: "#dc3c3d", held: "#8a929c" };
const MEMORY_FILTERS = { use: ["쓸 수 있는 자리", (p) => ["on", "off", "ready", "held", "old"].includes(p.state)], wrong: ["판단이 틀린 자리", (p) => placeRows(p).some((q) => q.verdict[0] === "wrong")],
  learning: ["배우는 중", (p) => ["learning", "doubtful"].includes(p.state)], all: ["전체", () => true] };

async function loadMemory() {
  try { MEM = (await (await get("/api/memory")).json()).memory; } catch { return; }
  if (D && tab === "turns") showList();
  if (D) drawMapSoon();
  if (!$("memory").hidden) drawMemory();
}
function showMemoryState(state) {
  const changed = state && JSON.stringify(state) !== JSON.stringify(memoryState);
  if (state) memoryState = state;
  if (changed && !$("memory").hidden) drawMemory();
}

const placeRows = (p) => MEM.rows.filter((q) => q.place === p.key);
const placeOf = (key) => MEM.places.find((p) => p.key === key);
const visitPlaces = (v) => MEM.places.flatMap((p) => p.visits.filter((x) => x.key === v.key).map((x) => [p, x.label]));

// *** the open drive ***
function visitOfTurn(q) {
  if (!MEM || !D) return null;
  const t = q.t - D.t0;                         // the turn begins; a visit is written once the car has turned
  return MEM.visits.filter((v) => v.route === D.route && v.side === q.side && v.at > t - 3 && v.at < t + 25).sort((a, b) => Math.abs(a.at - t) - Math.abs(b.at - t))[0] || null;
}
function memoryText(v) {
  const real = v.changes.filter((c) => c.real), out = [];
  out.push(real.length ? `차선 기억: 회전 ${real.map((c) => c.m).join("m, ")}m 앞에서 옮긴 것을 기록` : v.changes.length ? "차선 기억: 옮기려 했지만 차선을 넘지 않음" : "차선 기억: 옮기지 않은 것으로 기록");
  for (const [p, label] of visitPlaces(v)) if (["on", "off", "ready", "held", "old"].includes(p.state)) {
    const row = placeRows(p).find((q) => q.visit === v.key);
    out.push(`${p.text} (이번 ${MEM.labels[label]})` + (row ? ` · 지금 코드: ${row.verdict[1]}` : ""));
  } else if (label === "moved") out.push(p.text);
  return out;
}
const wrongHere = (v) => MEM.rows.some((q) => q.visit === v.key && q.verdict[0] === "wrong");
function memoryOfTurn(q) {
  const v = visitOfTurn(q);
  return v ? memoryText(v).map((x) => el("small", { class: wrongHere(v) ? "memory wrong" : "memory" }, x)) : [];
}
const SCORED = { right: "맞음", wrong: "틀림: 옮기지 않았음", early: "너무 이름", late: "늦음" };
function carItem(e) {
  if (e.event === "off") return ["차가 기억한 자리를 끔", ""];
  if (e.event === "approved") return ["자리가 자동으로 승인됨", ""];
  if (e.event === "start" && e.sent) return ["차가 기억으로 차선변경 시작", e.dist ? ` ${e.dist}m 앞` : ""];
  const scored = e.event === "turn" ? e.starts.filter((s) => "row" in s) : [];
  return scored.length ? ["차의 채점", ": " + scored.map((s) => `${SCORED[s.is] || s.is} (연속 ${s.row}/${MEM.need})`).join(", ")] : null;
}
function memoryItems(box) {
  if (!MEM) return;
  const taken = new Set(A.turns.map((q) => (visitOfTurn(q) || {}).key));
  for (const v of MEM.visits.filter((x) => x.route === D.route && !taken.has(x.key)))
    box.append(el("button", { class: "item", onclick: () => seek(v.at - 25, true) }, el("span", {}, mmss(v.at)), el("span", {}, SIDE_NAME[v.side], ...memoryText(v).map((x) => el("small", { class: "memory" }, x))), el("span", {})));
  for (const [e, [title, more]] of MEM.car.filter((x) => x.route === D.route).map((x) => [x, carItem(x)]).filter(([, x]) => x))
    box.append(el("button", { class: "item", onclick: () => seek(e.at - 6, true) }, el("span", {}, mmss(e.at)),
      el("span", {}, title, el("small", { class: "memory" }, SIDE_NAME[e.side] + more)), el("span", {})));
}
function memoryMarks(w, h) {
  if (!MEM || !D) return [];
  return MEM.places.filter((p) => PLACE_COLOR[p.state]).map((p) => [...toScreen(p.lo, p.la, w, h), PLACE_COLOR[p.state], `차선 기억 ${p.side === "left" ? "↰" : "↱"}`])
    .filter(([x, y]) => x > 0 && y > 0 && x < w && y < h);
}

// *** every place ***
function showCheckTab(name) {
  const on = name === "memory";
  $("check-turns").hidden = on;
  $("memory").hidden = !on;
  $("check-tab-turns").setAttribute("aria-selected", !on);
  $("check-tab-memory").setAttribute("aria-selected", on);
  if (on) { drawMemory(); loadMemory(); }
}
async function correct(what, data) {
  try { await post(`/api/memory/${what}`, data); memoryState = { ...memoryState, error: null }; } catch (e) { memoryState = { busy: null, note: null, error: e.message }; }
  await loadMemory();
  drawMemory();
}
function sendMemory() {
  if (!confirm(`고친 것 ${MEM.pending}개를 콤마3에 넣고 콤마3를 다시 켭니다. 시동이 꺼져 있을 때만 합니다. 계속할까요?`)) return;
  memoryState = { busy: "send", error: null, note: null };
  drawMemory();
  correct("send");
}
async function playVisit(v, title, text) {
  $("check").close();
  if (!D || D.route !== v.route) await openDrive(v.route);
  if (!D || D.route !== v.route) return;
  const c = v.changes.find((x) => x.real) || v.changes[0];
  let t = v.at - 15;
  if (c) {                                      // when the car was where the change began
    let best = 40, was = null;
    const apart = (y, x, la, lo) => Math.hypot((y - la) * 111320, (x - lo) * 111320 * Math.cos(y * Math.PI / 180));
    for (const [at, y, x] of D.gps) {
      const kph = was && at > was[0] ? apart(y, x, was[1], was[2]) / (at - was[0]) * 3.6 : 0;
      was = [at, y, x];
      const far = apart(y, x, c.la, c.lo);
      if (at > v.at - 180 && at <= v.at && kph > 10 && far < best) [best, t] = [far, at];         // no change begins below 15 km/h: not while it waited there
    }
  }
  tab = "turns"; showList();
  playClip(D.t0 + t - 4, D.t0 + Math.min(t + 8, v.at + 2), title, text);      // it takes the log's own time
}

function drawMemory() {
  const note = $("memory-note"), bar = $("memory-bar"), list = $("memory-list"), said = $("memory-said");
  const busy = memoryState.busy;
  const read = el("button", { onclick: () => { memoryState = { busy: "read", error: null, note: null }; drawMemory(); correct("read"); } }, "콤마3에서 새로 읽기");
  read.disabled = !!busy;
  said.textContent = busy === "send" ? "콤마3에 보내는 중 …" : busy ? "콤마3에서 읽는 중 …" : memoryState.error || memoryState.note || "";
  said.className = memoryState.error && !busy ? "bad" : "";
  if (!MEM) {
    note.replaceChildren(el("p", {}, "이 PC에 차선 기억이 없습니다. 콤마3를 켜고 새로 읽어 주세요."));
    bar.replaceChildren(read);
    $("memory-filter").replaceChildren(); list.replaceChildren();
    return;
  }
  const when = new Date(MEM.time * 1000).toLocaleString("ko-KR", { month: "numeric", day: "numeric", hour: "2-digit", minute: "2-digit" });
  const count = (s) => MEM.places.filter((p) => p.state === s).length;
  const judged = MEM.rows.map((q) => q.verdict[0]), n = (k) => judged.filter((x) => x === k).length;
  note.replaceChildren(
    el("p", {}, `${MEM.from === "car" ? "콤마3의 기억" : "이 PC에서 배운 기억 (콤마3의 것은 아직 읽지 않음)"} · ${when} · 접근 ${MEM.visits.length}번, 자리 ${MEM.places.length}곳 · 켜짐 ${count("on")}, 자동 승인 대기 ${count("ready")}, 차가 끔 ${count("off")}, 직접 끔 ${count("held")}`),
    MEM.left ? el("p", {}, `고친 기억으로 지난 주행을 다시 돌리는 중입니다 (주행 ${MEM.left}개, 약 1분). 끝나면 결과가 나옵니다.`) : el("p", {}, `지금 코드로 지난 주행을 다시 돌린 결과: 시작이 맞음 ${n("right")}번, 틀림 ${n("wrong")}번. `, el("small", {}, "그 주행의 기록은 빼고, 다른 주행의 기억만으로 계산했습니다. 차가 실제로 매끄럽게 옮기는지는 주행으로만 알 수 있습니다.")),
    ...(MEM.from !== "car" ? [] : [el("p", MEM.mode === 2 ? {} : { class: "low" }, `차의 설정 '차로 변경 자리 기억': ${MEM.modes[MEM.mode]}.` + (MEM.mode === 2 ? " 켜진 자리에서는 깜빡이만 켜면 차가 옮깁니다." : MEM.mode === 1 ? " 맞은 횟수가 쌓이고 자리도 스스로 켜지지만, 차는 움직이지 않습니다. 콤마3의 설정에서 '켜기'로 바꾸면 켜진 자리에서 옮깁니다." : " 배우지도 옮기지도 않습니다."))]),
    el("p", {}, `준비된 자리는 차의 판단이 연속 ${MEM.need}번 맞으면 스스로 켜집니다. 한 번이라도 틀리면 처음부터 다시 셉니다. 직접 할 일은 없고, 바로 켜거나 쓰지 않을 자리만 여기에서 고르면 됩니다.`));
  const send = el("button", { class: "main", onclick: sendMemory }, MEM.pending ? `콤마3에 보내기 (${MEM.pending})` : "콤마3에 보내기");
  send.disabled = !!busy || !MEM.pending;
  bar.replaceChildren(send, read, el("small", {}, MEM.pending ? "고친 것은 콤마3에 보내야 적용됩니다. 보내면 콤마3가 다시 켜집니다." : "자리를 바로 켜거나 끄고, 기록을 빼면 여기에서 콤마3로 보냅니다."));
  $("memory-filter").replaceChildren(...Object.entries(MEMORY_FILTERS).map(([k, [name, test]]) => el("button", { "aria-pressed": memoryOnly === k, onclick: () => { memoryOnly = k; drawMemory(); } }, `${name} ${MEM.places.filter(test).length}`)),
    ...(MEM.out.length ? [el("button", { "aria-pressed": memoryOnly === "out", onclick: () => { memoryOnly = "out"; drawMemory(); } }, `뺀 기록 ${MEM.out.length}`)] : []));
  if (memoryOnly === "out" && !MEM.out.length) memoryOnly = "use";
  if (memoryOnly === "out") return list.replaceChildren(...MEM.out.map((v) => visitRow(v, null, null)));
  const shown = MEM.places.filter(MEMORY_FILTERS[memoryOnly][1]);
  list.replaceChildren(...shown.map(placeBox));
  if (!shown.length) list.append(el("p", {}, "해당하는 자리가 없습니다."));
}

function placeBox(p) {
  const rows = placeRows(p), right = rows.filter((q) => q.verdict[0] === "right").length, wrong = rows.filter((q) => q.verdict[0] === "wrong").length;
  const counts = Object.entries(p.counts).filter(([, n]) => n).map(([k, n]) => `${MEM.labels[k]} ${n}`).join(", ");
  const acts = [];
  const act = (name, on, title) => acts.push(el("button", { title, onclick: (e) => { e.preventDefault(); correct("place", { key: p.key, on }); } }, name));
  if (p.edited) act("되돌리기", p.state !== "on", "아직 보내지 않은 것을 취소합니다");
  else {
    if (p.can && p.state !== "on") act("바로 켜기", true, "맞은 횟수를 기다리지 않고 켭니다");
    if (["on", "off", "ready"].includes(p.state)) act(p.state === "on" ? "끄기" : "쓰지 않기", false, "다시 켤 때까지 자동으로 켜지지 않습니다");
  }
  const far = p.from === p.to ? `${p.from}m` : `${p.from}~${p.to}m`;
  const box = el("details", { class: "place" }, el("summary", {},
    el("span", { class: "where" }, el("b", {}, `${SIDE_NAME[p.side]} ${far} 앞`), el("small", {}, [p.road, p.district].filter(Boolean).join(" · ") || "이름 없는 길")),
    el("span", {}, counts, el("small", {}, (rows.length ? `다시 돌리면: 맞음 ${right}, 틀림 ${wrong}` : "") + (p.starts ? `${rows.length ? " · " : ""}차가 시작 ${p.starts}, 끝냄 ${p.done}` : ""))),
    el("span", { class: "state " + p.state }, p.text, ...(p.edited ? [el("small", {}, "아직 보내지 않음")] : [])),
    el("span", { class: "acts" }, ...acts)));
  box.open = memoryOpen.has(p.key);
  const fill = () => {
    if (box.childElementCount > 1) return;
    const visits = p.visits.map((x) => [MEM.visits.find((v) => v.key === x.key), x.label]).filter(([v]) => v).sort((a, b) => b[0].when - a[0].when);
    box.append(el("div", {}, ...visits.map(([v, label]) => visitRow(v, label, rows.find((q) => q.visit === v.key)))));
  };
  if (box.open) fill();
  box.ontoggle = () => { if (box.open) { fill(); memoryOpen.add(p.key); } else memoryOpen.delete(p.key); };
  return box;
}

function visitRow(v, label, row) {
  const d = new Date(v.when * 1000), two = (x) => String(x).padStart(2, "0"), at = `${two(d.getMonth() + 1)}-${two(d.getDate())} ${two(d.getHours())}:${two(d.getMinutes())}`;
  const real = v.changes.filter((c) => c.real).map((c) => `${c.m}m${c.by === "hand" ? "(직접)" : ""}`).join(", ");
  const did = label ? MEM.labels[label] : SIDE_NAME[v.side];
  const acts = [];
  if (v.route) acts.push(el("button", { onclick: () => playVisit(v, `차선 기억 ${SIDE_NAME[v.side]}`, `${did}${real ? `, 회전 ${real} 앞` : ""}`) }, "보기"));
  acts.push(label ? el("button", { title: "잘못 기록된 접근을 기억에서 뺍니다. 다시 넣을 수 있습니다", onclick: () => correct("visit", { key: v.key, on: false }) }, "기록 빼기")
    : el("button", { onclick: () => correct("visit", { key: v.key, on: true }) }, "다시 넣기"));
  return el("div", { class: "visit" }, el("span", {}, at), el("span", {}, did, el("small", {}, real ? `옮긴 곳: 회전 ${real} 앞` : "차선을 넘지 않음")),
    el("span", { class: row ? "said " + row.verdict[0] : "said" }, row ? row.verdict[1] : ""), el("span", { class: "acts" }, ...acts));
}
$("check-tab-turns").onclick = () => showCheckTab("turns");
$("check-tab-memory").onclick = () => showCheckTab("memory");
