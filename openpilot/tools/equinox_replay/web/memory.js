"use strict";
// Where the car begins its turns (turn_memory.py): on the turns, the graphs and the map of the open drive, and every corner in the ATC table.
let memory = null, memoryState = { busy: false, error: null }, cornerOnly = "ready", cornerOpen = new Set();
const SIDES = { left: "좌회전", right: "우회전" };
const CORNER_MODES = ["끄기", "기록만", "켜기", "자동"];
const CORNER_FILTERS = { ready: ["기억한 모퉁이", (c) => c.ready], sooner: ["신호가 앞당겨지는 모퉁이", (c) => c.turns.some(sooner)], apart: ["기록이 안 맞음", (c) => !c.ready && c.n >= memory.needed],
  once: ["한 번만 돈 곳", (c) => c.n < memory.needed], all: ["전체", () => true] };
const metresText = (v) => v === null ? "없음" : v < 0 ? `${Math.round(-v)}m 뒤` : `${Math.round(v)}m 전`;
const sooner = (q) => q.memory !== null && (q.now === null || q.memory > q.now + 2);
const isLate = (v) => v === null || v < memory.late;
const middle = (list) => { const s = [...list].sort((a, b) => a - b), n = s.length; return n ? (s[(n - 1) >> 1] + s[n >> 1]) / 2 : null; };

/** What the memories set to 자동 are doing, in the car's own words (equinox_auto_switch.py). */
const autoLines = () => (memory && memory.from.auto || []).map(([name, text, state]) => el("p", { class: "auto " + state }, `${name}: `, el("b", {}, text)));

async function loadMemory() {
  try { memory = await (await get("/api/memory")).json(); } catch { return; }
  putMemory();
  $("map-key-corners").hidden = !memory || !memory.corners.some((c) => c.n > 1);
  if (!$("corners").hidden) drawCorners();
  $("history-auto").replaceChildren(...autoLines());
}
// the turn signal of the open drive with the memory on, for the graphs
function putMemory() {
  if (!D) return;
  const m = memory && memory.drives[D.route];
  D.latchMemory = m && m.latch ? unpack(m.latch, D.t.length) : null;
}
function showMemoryState(state) {
  const changed = state && JSON.stringify(state) !== JSON.stringify(memoryState);
  if (state) memoryState = state;
  if (changed && !$("corners").hidden) drawCorners();
}
function memoryOfTurn(q) {
  const m = memory && memory.drives[A.route] && memory.drives[A.route].turns.find((x) => Math.abs(x.t - q.t) < .1);
  if (!m) return [];
  const same = m.now === m.memory || (m.now !== null && m.memory !== null && Math.abs(m.now - m.memory) < 1);
  const off = m.off === null ? "" : `, 기억한 위치와 ${Math.abs(m.off).toFixed(0)}m 차이`;
  return [el("small", { class: "remembered" }, (same ? `위치 기억: 신호 ${metresText(m.now)} (그대로)` : `위치 기억을 켜면 신호 ${metresText(m.now)} → ${metresText(m.memory)}`) + off)];
}

// *** every corner ***
function showCheckTab(name) {
  const on = name === "corners";
  $("check-turns").hidden = on;
  $("corners").hidden = !on;
  $("check-tab-turns").setAttribute("aria-selected", !on);
  $("check-tab-corners").setAttribute("aria-selected", on);
  if (on) drawCorners();
}
async function readMemory() {
  memoryState = { busy: true, error: null };
  drawCorners();
  try { await post("/api/memory/read", {}); } catch (e) { memoryState = { busy: false, error: e.message }; drawCorners(); }
}
async function playTurn(q, title, text) {
  $("check").close();
  if (!D || D.route !== q.route) await openDrive(q.route);
  if (!D || D.route !== q.route) return;
  tab = "turns";
  showList();
  playClip(q.t - 9, q.t + 5, title, text);           // the log's own time
}
const dayTime = (when) => { const d = new Date(when * 1000), two = (x) => String(x).padStart(2, "0"); return `${two(d.getMonth() + 1)}-${two(d.getDate())} ${two(d.getHours())}:${two(d.getMinutes())}`; };

function drawCorners() {
  const note = $("corners-note"), list = $("corners-list"), said = $("corners-said");
  const read = el("button", { onclick: readMemory }, "콤마3에서 새로 읽기");
  read.disabled = memoryState.busy;
  said.textContent = memoryState.busy ? "콤마3에서 읽는 중 …" : memoryState.error || "";
  said.className = memoryState.error && !memoryState.busy ? "bad" : "";
  if (!memory) {
    note.replaceChildren(el("p", {}, "아직 계산하는 중입니다. 끝나면 나옵니다."));
    $("corners-filter").replaceChildren(); list.replaceChildren();
    return;
  }
  const from = memory.from, known = Object.values(memory.drives).flatMap((d) => d.turns).filter((q) => q.turns && q.scored);
  const off = middle(known.filter((q) => q.off !== null).map((q) => Math.abs(q.off)));
  note.replaceChildren(
    el("p", {}, "차가 실제로 돌기 시작한 곳을 모퉁이마다 기억해 두고, 다음에 그 모퉁이로 가면 내비 거리가 틀려도 회전 신호를 제때 켜는 기능입니다. ",
      el("small", {}, `${memory.needed}번 이상 돌고 위치가 서로 맞아야 씁니다. 신호를 앞당기기만 하고, 깜빡이는 직접 켜야 합니다.`)),
    el("div", { class: "row" }, el("p", {}, from.car ? `콤마3의 기억 · ${new Date(from.time * 1000).toLocaleString("ko-KR", { month: "numeric", day: "numeric", hour: "2-digit", minute: "2-digit" })} 기준` : "이 PC의 주행으로 계산한 기억 (콤마3의 것은 아직 읽지 않음)"), read),
    ...(from.car ? [el("p", from.mode === 2 ? {} : { class: "low" }, `차의 설정 '회전 시작 위치 기억': ${CORNER_MODES[from.setting]}${from.setting === 3 ? ` (지금은 ${CORNER_MODES[from.mode]})` : ""}.` + ["  기억하지 않습니다.", " 기억만 하고 신호는 바꾸지 않습니다.", " 기억한 모퉁이에서 신호를 앞당깁니다."][from.mode])] : []),
    el("p", {}, known.length ? `지난 주행을 다시 돌린 결과, 이미 알던 모퉁이의 회전 ${known.length}번: 늦은 신호 ${known.filter((q) => isLate(q.now)).length}번 → ${known.filter((q) => isLate(q.memory)).length}번, 앞당겨진 회전 ${known.filter(sooner).length}번, 기억한 위치의 오차 ${off === null ? "-" : off.toFixed(1)}m(중앙값). ` : "이미 알던 모퉁이를 다시 돈 주행이 아직 없습니다. ",
      el("small", {}, `늦은 신호는 돌기 ${memory.late}m 전보다 늦게 켜진 것. 그 전 주행만 알았을 때로 계산했고, 차가 실제로 더 잘 도는지는 주행해 봐야 압니다.`)));
  $("corners-filter").replaceChildren(...Object.entries(CORNER_FILTERS).map(([k, [name, test]]) => el("button", { "aria-pressed": cornerOnly === k, onclick: () => { cornerOnly = k; drawCorners(); } }, `${name} ${memory.corners.filter(test).length}`)),
    el("button", { "aria-pressed": cornerOnly === "car", onclick: () => { cornerOnly = "car"; drawCorners(); } }, `차에서 실제로 ${memory.car.length}`));
  if (cornerOnly === "car") return list.replaceChildren(...(memory.car.length ? [...memory.car].reverse().map(carRow) : [el("p", {}, "차가 남긴 기록이 아직 없습니다. 기억한 모퉁이를 돌면 예측이 맞았는지 여기에 나옵니다.")]));
  const shown = memory.corners.filter(CORNER_FILTERS[cornerOnly][1]).sort((a, b) => b.n - a.n || b.turns[0].when - a.turns[0].when);
  list.replaceChildren(...shown.map(cornerBox));
  if (!shown.length) list.append(el("p", {}, "해당하는 모퉁이가 없습니다."));
}

const cornerKey = (c) => `${c.side}${c.la}${c.lo}`;
// *** from the mark on the map ***
function cornerTip(c) {
  return [[c.ready ? C.s3 : C["ink-2"], c.ready ? "기억한 회전 시작 위치" : "기억하는 중 (위치가 서로 안 맞음)", SIDES[c.side]], [null, c.road || "이름 없는 길", c.district || ""],
    [null, `${c.n}번 돎`, `시작 위치가 서로 ${c.spread.toFixed(1)}m 안`], [null, "누르면 지난 회전 보기", ""]];
}
function openCorner(c) {
  cornerOnly = c.ready ? "ready" : "apart";
  cornerOpen.add(cornerKey(c));
  openCheck();
  showCheckTab("corners");
  const box = [...$("corners-list").children].find((b) => b.dataset.key === cornerKey(c));
  if (box) box.scrollIntoView({ block: "start" });
}

function cornerBox(c) {
  const key = cornerKey(c), again = c.turns.filter((q) => q.known), early = again.filter(sooner).length;
  const state = c.ready ? ["ready", "기억함"] : c.n < memory.needed ? ["learning", "한 번 더 돌면 확인"] : ["apart", "위치가 서로 안 맞아 쓰지 않음"];
  const box = el("details", { class: "corner", "data-key": key }, el("summary", {},
    el("span", {}, el("b", {}, `${SIDES[c.side]} · ${c.road || "이름 없는 길"}`), el("small", {}, c.district || "")),
    el("span", {}, `${c.n}번 돎`, el("small", {}, c.n > 1 ? `시작 위치가 서로 ${c.spread.toFixed(1)}m 안` : "")),
    el("span", {}, again.length ? `신호 ${metresText(middle(again.map((q) => q.now).filter((v) => v !== null)))} → ${metresText(middle(again.map((q) => q.memory).filter((v) => v !== null)))}` : "", el("small", {}, again.length ? `알고 돈 ${again.length}번 중 ${early}번 앞당겨짐` : "")),
    el("span", { class: "state " + state[0] }, state[1])));
  const fill = () => { if (box.childElementCount === 1) box.append(el("div", {}, ...c.turns.map((q) => turnRow(c, q)))); };
  box.open = cornerOpen.has(key);
  if (box.open) fill();
  box.ontoggle = () => { if (box.open) { fill(); cornerOpen.add(key); } else cornerOpen.delete(key); };
  return box;
}
function turnRow(c, q) {
  const signal = !q.known ? "이때는 아직 몰랐던 모퉁이" : sooner(q) ? `신호 ${metresText(q.now)} → ${metresText(q.memory)}` : `신호 ${metresText(q.now)} (그대로)`;
  const nav = q.nav === null ? "" : `내비 지점 ${Math.abs(q.nav).toFixed(0)}m ${q.nav >= 0 ? "전" : "뒤"}에서 돌기 시작`;
  return el("div", { class: "corner-turn" }, el("span", {}, dayTime(q.when)), el("span", {}, nav, el("small", {}, q.off === null || !q.known ? "" : `기억한 위치와 ${Math.abs(q.off).toFixed(0)}m 차이`)),
    el("span", { class: q.known && sooner(q) ? "sooner" : "" }, signal, ...(q.car ? [el("small", {}, carText(q.car))] : [])),
    q.route ? el("button", { onclick: () => playTurn(q, `${SIDES[c.side]} 시작 기억`, signal) }, "보기") : el("small", {}, "이 PC에 없는 주행"));
}
const carText = (e) => e.event === "forgot" ? `기억을 지움: ${{ "pushed back": "운전자가 반대로 밀었음", "no turn": "그 자리에서 돌지 않았음" }[e.why] || e.why}`
  : `차의 기록: 기억한 위치와 ${Math.abs(e.off).toFixed(0)}m 차이` + (e.said === null ? ", 신호를 켤 곳이 없었음" : `, 돌기 ${metresText(e.said)}에 ${e.used ? "신호를 켬" : "켤 수 있었음"}`);
function carRow(e) {
  return el("div", { class: "corner-turn" }, el("span", {}, dayTime(e.when)), el("span", {}, SIDES[e.side]), el("span", {}, carText(e)),
    e.route ? el("button", { onclick: () => playTurn(e, `${SIDES[e.side]} 시작 기억`, carText(e)) }, "보기") : el("small", {}, "이 PC에 없는 주행"));
}
$("check-tab-turns").onclick = () => showCheckTab("turns");
$("check-tab-corners").onclick = () => showCheckTab("corners");
