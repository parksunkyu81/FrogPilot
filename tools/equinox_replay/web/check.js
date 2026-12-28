"use strict";
// ATC check: the verdict of every turn, by the car, by the code of that day and by the working folder.
const VERDICT = { pass: ["합격", "✓"], fail: ["불합격", "✕"], driver: ["운전자가 직접 함", "–"], unknown: ["판정 못 함", "?"] };
const verdict = (v) => v ? el("span", { class: "verdict " + v, "data-mark": VERDICT[v][1] }, VERDICT[v][0]) : el("span", {}, "-");
const reasons = (one) => Object.values(one.items).filter(([s]) => s !== "pass" && s !== "none").map(([, text]) => text);
const driveCheck = (a) => ` · ATC ${a.count.pass}/${a.count.pass + a.count.fail} 합격` + (a.low ? " (정확도 낮음)" : "");
let trying = null;                     // settings being tried on the open drive

const unpack = (runs, n) => { const out = []; for (const [v, k] of runs) for (let i = 0; i < k; i++) out.push(v); while (out.length < n) out.push(0); return out; };

// The remembered corners (turn_memory.py): where they are, and at each turn there when the signal came [m before the car turned].
let memory = { corners: [], drives: {} };
async function loadMemory() { try { memory = await (await get("/api/memory")).json(); } catch { /* the next look */ } }
function memoryOfTurn(q) {
  const m = (memory.drives[A.route] || []).find((x) => Math.abs(x.t - q.t) < .1), text = (v) => v === null ? "신호 없음" : v < 0 ? `${Math.round(-v)}m 뒤` : `${Math.round(v)}m 전`;
  if (!m) return [];
  const same = m.now === m.memory || (m.now !== null && m.memory !== null && Math.abs(m.now - m.memory) < 1);
  return [el("small", { class: "remembered" }, same ? `위치 기억: 신호 ${text(m.now)} (그대로)` : `위치 기억을 켜면 신호 ${text(m.now)} → ${text(m.memory)}`)];
}

async function loadCheck(route, settings = null) {
  trying = settings;
  let a = null;
  try { a = await (await get(`/api/atc/${route}` + (settings ? "?" + new URLSearchParams(settings) : ""))).json(); } catch { a = null; }
  if (!D || D.route !== route || trying !== settings) return;
  A = a;
  D.latchPc = a && a.lanes ? unpack(a.lanes.latch, D.t.length) : null;
  D.capPc = a && a.lanes ? unpack(a.lanes.cap, D.t.length).map((x, i) => x > 0 && x < 200 && Math.abs(x - (D.capKph[i] ?? 999)) > 1 ? x : null) : D.t.map(() => null);
  if (tab === "turns") showList();
  draw();
}

function matchText(a) {
  if (!a.match) return ["이 PC에 그때 코드가 없어 지금 코드로만 계산했습니다.", true];
  const cap = a.match.cap === null || a.match.cap === undefined ? "" : `, 속도 상한 ${a.match.cap}%`;
  return [`${a.low ? "재생 정확도 낮음" : "재생 정확도"}: 회전 신호 ${a.match.latch}%${cap} 일치`, a.low];
}

function showTurns(box, none) {
  if (!A) return none(R && R.turns && !R.turns.length ? "내비 안내를 받고 돈 회전이 없습니다." : "ATC 검사 결과가 아직 없습니다.");
  const [text, low] = matchText(A);
  box.append(el("p", {}, el("small", low ? { class: "low" } : {}, text)));
  box.append(tryForm());
  for (const q of A.turns) {
    const t = q.t - D.t0, more = [];
    const why = reasons(q.car);
    if (why.length) more.push(el("small", {}, why.join(" · ")));
    else if (q.car.items.signal[0] === "pass") more.push(el("small", {}, `${q.car.items.signal[1]} · ${q.car.items.speed[1]}`));
    if (q.changed.length) more.push(el("small", { class: "changed" }, (trying ? "바꾼 설정: " : `지금 코드(${VERDICT[q.now.verdict][0]}): `) + q.changed.join(" · ")));
    more.push(...memoryOfTurn(q));
    if (!q.same && A.match) more.push(el("small", { class: "low" }, "이 회전은 재계산이 차와 다릅니다"));
    box.append(el("button", { class: "item", onclick: () => seek(t - 15, true) }, el("span", {}, mmss(t)),
      el("span", {}, `${q.side === "left" ? "좌회전" : "우회전"} ${q.angle}°`, ...more), verdict(q.car.verdict)));
  }
  if (!A.turns.length) none("내비 안내를 받고 돈 회전이 없습니다.");
  for (const [t, side] of A.ghosts.car || []) box.append(el("button", { class: "item", onclick: () => seek(t - D.t0 - 5, true) }, el("span", {}, mmss(t - D.t0)),
    el("span", {}, `헛신호 (${side === "left" ? "왼쪽" : "오른쪽"})`, el("small", {}, "안내가 없는데 회전 신호가 켜졌습니다")), verdict("fail")));
}

function tryForm() {
  const p = D.params, options = (list, at) => list.map(([v, n]) => { const o = el("option", { value: v }, n); if (String(v) === String(at)) o.selected = true; return o; });
  const now = trying || {};
  const speed = el("select", { "aria-label": "목표 속도" }, ...options([10, 15, 20, 25, 30, 35, 40].map((x) => [x, `${x}km/h`]), now.turn_speed ?? p.EquinoxAtcTurnSpeed));
  const end = el("select", { "aria-label": "회전 끝 시간" }, ...options([0, 1, 2, 3, 4, 5, 6, 8, 10].map((x) => [x, `${x}초`]), now.turn_end ?? p.EquinoxAtcTurnEnd ?? 3));
  const slope = el("select", { "aria-label": "감속 기울기" }, ...options([[10, "자동"], ...[15, 20, 25, 30, 35].map((x) => [x, (x / 100).toFixed(2)])], now.decel ?? p.EquinoxAtcDecelRate ?? 10));
  const go = el("button", { type: "button", onclick: async () => { go.disabled = true; go.textContent = "계산 중 …"; await loadCheck(D.route, { turn_speed: speed.value, turn_end: end.value, decel: slope.value }); showList(); } }, "계산");
  const back = el("button", { type: "button", onclick: () => loadCheck(D.route) }, "되돌리기");
  const d = el("details", {}, el("summary", {}, "설정을 바꿔 계산해 보기"), el("div", { id: "try" }, "목표 ", speed, " 도착 ", end, " 기울기 ", slope, go, ...(trying ? [back] : [])));
  if (trying) d.open = true;
  return d;
}

// *** table of every drive ***
let table = null, only = "all";
const FILTERS = { all: "전체", fail: "불합격", changed: "지금 코드로 달라진 회전", now: "지금 코드도 불합격" };
async function openCheck() {
  $("check").showModal();
  $("check-note").textContent = "불러오는 중 …";
  table = await (await get("/api/atc")).json();
  drawCheck();
}
function drawCheck() {
  const all = table.drives.flatMap((d) => d.turns.map((q) => [d, q]));
  const test = { all: () => true, fail: ([, q]) => q.car.verdict === "fail", changed: ([, q]) => q.changed.length, now: ([, q]) => q.now && q.now.verdict === "fail" };
  const count = (who) => Object.keys(VERDICT).map((v) => `${VERDICT[v][0]} ${all.filter(([, q]) => q[who] && q[who].verdict === v).length}`).join(", ");
  const low = table.drives.filter((d) => d.low).length;
  $("check-note").replaceChildren(el("div", {}, `차: ${count("car")}`), el("div", {}, `지금 코드: ${count("now")}`),
    el("small", {}, `주행 ${table.drives.length}개, 회전 ${all.length}개. ` + (low ? `재생 정확도가 낮은 주행 ${low}개. ` : "모든 주행이 재생 정확도 기준을 넘었습니다. ") + "차가 실제로 움직인 길에 코드만 바꿔 넣은 결과라, 실차에서는 달라질 수 있습니다."));
  $("check-filter").replaceChildren(...Object.entries(FILTERS).map(([k, name]) => el("button", { "aria-pressed": only === k, onclick: () => { only = k; drawCheck(); } }, `${name} ${all.filter(test[k]).length}`)));
  const rows = all.filter(test[only]);
  $("check-table").replaceChildren(el("table", {}, el("thead", {}, el("tr", {}, ...["주행", "시각", "회전", "차", "그때 코드", "지금 코드", "이유", "지금 코드로 달라지는 점"].map((x) => el("th", {}, x)))),
    el("tbody", {}, ...rows.map(([d, q]) => {
      const go = () => { $("check").close(); tab = "turns"; openAt(d.route, q.t); };
      return el("tr", { tabindex: 0, onclick: go, onkeydown: (e) => e.key === "Enter" && go() }, el("td", {}, d.label.slice(5), ...(d.low ? [el("small", { class: "low" }, " 정확도 낮음")] : [])),
        el("td", {}, d.start ? wall(d.start, q.t - d.t0) : "-"),
        el("td", {}, `${q.side === "left" ? "좌" : "우"} ${q.angle}°`), el("td", {}, verdict(q.car.verdict)), el("td", {}, verdict(q.then && q.then.verdict)), el("td", {}, verdict(q.now && q.now.verdict)),
        el("td", {}, reasons(q.car).join(" · ")), el("td", { class: "changed" }, q.changed.join(" · ")));
    }))));
  if (!rows.length) $("check-table").append(el("p", {}, "해당하는 회전이 없습니다."));
}
// Plays only the part of the drive where it went wrong, and stops there. m: a moment of the problem list; without it the turn at t.
async function openAt(route, t, m) {
  if (!D || D.route !== route) await openDrive(route);
  showList();
  if (!D || D.route !== route) return;
  const q = R && (R.turns || []).find((x) => Math.abs(x.t - t) < .1);
  if (m && m.from != null) playClip(m.from, m.to, m.title, m.text, m);
  else playClip(t - 3, q ? q.end : t + 8, m ? m.title : q ? `${q.side === "left" ? "좌회전" : "우회전"} ${q.angle}°` : "회전", m ? m.text : "");
}
$("check-open").onclick = openCheck;
$("check-close").onclick = () => $("check").close();
