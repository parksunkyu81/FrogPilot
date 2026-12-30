"use strict";
// The state of the car at the end of the last drive (health.py), with how each value went over the drives on this PC.
// The window opens by itself when there is a problem the owner has not confirmed yet.
const KPA_PER_PSI = 6.89476, psi = (kpa) => kpa / KPA_PER_PSI;
const TIRES = ["왼쪽 앞", "오른쪽 앞", "왼쪽 뒤", "오른쪽 뒤"];
const TIRE_LOW = 30, TIRE_DANGER = 26;       // [psi] TIRE_LOW_PSI, TIRE_DANGER_PSI in equinox_hud.cc
const TIRE_APART = 28;                       // [kPa] about 4 psi: one tire this far under the best one
// Only what is clearly out of line. In 79 drives charging was 12.5-15.1 V (the generator is let down at times) and the battery 12.1 V or more with the key on
const CHARGE_LOW = 12.2, REST_LOW = 11.8, REST_DANGER = 11.5;
const OIL_LOW = 20, OIL_DANGER = 5, FUEL_LOW = 8, FUEL_DANGER = 4, HOT = 105, HOT_DANGER = 115;
const SOOT_NEAR = 90, SOOT_OPEN = 80;     // NEAR_PCT in equinox_dpf.py: from here on a regeneration was 2-6 km away, from 80 % anything from 1 to 71 km
// The particulate filter. The regenerations in the logs took 7.9-9.6 min, left 25-31 % of soot and came every 174-228 km, the last two 53 and 96 km
const BURN_OFTEN = 100, BURN_LONG = 15, BURN_LEFT = 50;      // [km] twice in a row, [min], [%]
const STATES = { ok: ["좋음", "✓"], watch: ["확인 필요", "!"], bad: ["점검 필요", "✕"] };
const limit = (v, low, danger) => v < danger ? "bad" : v < low ? "watch" : "ok";
const CODE_DRIVES = 20;                      // a trouble code that did not come back in so many drives is over
const LEVEL = { watch: 1, bad: 2 };
let H = null, problems = [], healthRead = 0;  // problems: [{key, name, text, level}] now

const driveOf = (route) => app.drives.find((r) => r.route === route);
const whenOf = (route) => { const r = driveOf(route); return r && r.start ? r.label : "시각 모름"; };
// the newest drive that has it: [value, route], and all of them for the line
const lastOf = (value) => { for (let i = H.drives.length - 1; i >= 0; i--) { const v = value(H.drives[i]); if (v !== null && v !== undefined) return [v, H.drives[i].route]; } return [null, null]; };
const stateMark = (state) => el("span", { class: `state ${state}` }, `${STATES[state][1]} ${STATES[state][0]}`);

function pastLine(value, unit, digits = 0) {
  const all = H.drives.map((d) => [value(d), d.route]).filter(([v]) => v !== null && v !== undefined);
  if (all.length < 2) return [];
  const list = all.map(([v]) => v), a = Math.min(...list), b = Math.max(...list), room = Math.max(b - a, 1e-6), W = 200, HIGH = 30;
  const x = (i) => 3 + i / (all.length - 1) * (W - 6), y = (v) => b === a ? HIGH / 2 : HIGH - 3 - (v - a) / room * (HIGH - 6);
  const range = `지난 주행 ${all.length}번: ${a.toFixed(digits)}~${b.toFixed(digits)}${unit}`, note = el("small", {}, range);
  const box = el("div", { class: "past", role: "img", "aria-label": range });
  box.innerHTML = `<svg viewBox="0 0 ${W} ${HIGH}" preserveAspectRatio="none"><polyline points="${list.map((v, i) => `${x(i).toFixed(1)},${y(v).toFixed(1)}`).join(" ")}"/></svg><i hidden></i>`;
  const dot = box.lastElementChild;
  box.addEventListener("pointermove", (e) => {
    const r = box.getBoundingClientRect(), i = clamp(Math.round(((e.clientX - r.left) / r.width * W - 3) / (W - 6) * (all.length - 1)), 0, all.length - 1);
    dot.hidden = false; dot.style.left = `${x(i) / W * 100}%`; dot.style.top = `${y(list[i]) / HIGH * 100}%`;
    note.textContent = `${whenOf(all[i][1])}: ${list[i].toFixed(digits)}${unit}`;
  });
  box.addEventListener("pointerleave", () => { dot.hidden = true; note.textContent = range; });
  return [box, note];
}

function healthCard(name, state, value, unit, lines, past = [], route = null, gauge = null) {
  const old = route && route !== H.drives[H.drives.length - 1].route;
  return el("section", { class: "part-card" }, el("h3", {}, name, ...(state ? [stateMark(state)] : [])),
    el("div", { class: "value" }, el("b", {}, value), unit),
    ...(gauge === null ? [] : [el("div", { class: `gauge ${state || ""}` }, el("i", { style: `width:${clamp(gauge, 0, 100)}%` }))]),
    ...lines.filter(Boolean).map((s) => el("p", {}, s)), ...(old ? [el("p", {}, `${whenOf(route)} 주행의 값`)] : []), ...past);
}

function tireStates(kpa) {
  const best = Math.max(...kpa);
  return kpa.map((v) => { const s = limit(Math.round(psi(v)), TIRE_LOW, TIRE_DANGER); return s === "ok" && best - v >= TIRE_APART ? "watch" : s; });
}

function drawHealth() {
  const now = H.drives[H.drives.length - 1], found = [];
  problems = [];
  const told = (name, state, key = null, text = "", note = null) => {
    if (state && state !== "ok") { found.push([name, state]); if (key) problems.push({ key, name, text, note, level: LEVEL[state] }); }
    return state;
  };

  const [kpa, tireRoute] = lastOf((d) => d.tires), states = kpa && tireStates(kpa);
  $("health-tires").replaceChildren(...TIRES.map((name, i) => el("div", { class: `tire t${i}` + (kpa ? ` ${told(name + " 타이어", states[i], `tire${i}`, `공기압 ${psi(kpa[i]).toFixed(0)} psi`)}` : "") }, el("h3", {}, name),
    el("div", { class: "value" }, el("b", {}, kpa ? psi(kpa[i]).toFixed(0) : "--"), "psi"), el("p", {}, kpa ? `${kpa[i]} kPa` : "기록 없음"),
    ...pastLine((d) => d.tires && psi(d.tires[i]), " psi"))), el("img", { src: "/web/car_top.svg", alt: "위에서 본 차" }));
  $("health-tires-note").textContent = (tireRoute && tireRoute !== now.route ? `${whenOf(tireRoute)} 주행의 값. ` : "") + "주행이 끝났을 때 값이라, 식었을 때보다 1~3 psi 높게 나옵니다.";

  const cards = [], [fuel, fuelRoute] = lastOf((d) => d.fuel);
  if (fuel !== null) {
    const s = told("연료", limit(fuel, FUEL_LOW, FUEL_DANGER));
    cards.push(healthCard("연료", s, fuel.toFixed(0), `L / ${H.tank} L`, [H.km_l && `약 ${Math.round(fuel * H.km_l / 10) * 10} km 더 갈 수 있음 (최근 연비 ${H.km_l.toFixed(1)} km/L)`], pastLine((d) => d.fuel, " L"), fuelRoute, fuel / H.tank * 100));
  }
  const [oil, oilRoute] = lastOf((d) => d.oil);
  if (oil !== null) {
    const s = told("엔진오일", limit(oil, OIL_LOW, OIL_DANGER), "oil", `남은 수명 ${oil.toFixed(0)}%`);
    cards.push(healthCard("엔진오일 수명", s, oil.toFixed(0), "%", ["계기판 값과 맞는지 아직 확인하지 않은 값입니다."], pastLine((d) => d.oil, "%"), oilRoute, oil));
  }
  const [charge, chargeRoute] = lastOf((d) => d.charge), [rest, restRoute] = lastOf((d) => d.rest);
  if (charge !== null || rest !== null) {
    const a = charge === null ? "ok" : limit(charge, CHARGE_LOW, 0), b = rest === null ? "ok" : limit(rest, REST_LOW, REST_DANGER);
    const s = told("배터리", [a, b].includes("bad") ? "bad" : [a, b].includes("watch") ? "watch" : "ok", "battery", [charge !== null && `충전 중 ${charge.toFixed(1)} V`, rest !== null && `시동 걸기 전 ${rest.toFixed(1)} V`].filter(Boolean).join(", "));
    cards.push(healthCard("배터리", s, charge === null ? "--" : charge.toFixed(1), "V 충전 중 (시동 켜짐)", [rest !== null && `시동 걸기 전 ${rest.toFixed(1)} V (${whenOf(restRoute)})`], pastLine((d) => d.charge, " V", 1), chargeRoute));
  }
  const [km] = lastOf((d) => d.odometer);
  const [coolant, coolantRoute] = lastOf((d) => d.coolant), [outside] = lastOf((d) => d.outside);
  if (coolant !== null) {
    const top = Math.max(coolant, H.drives.find((d) => d.route === coolantRoute).hottest);
    const s = told("냉각수 온도", top >= HOT_DANGER ? "bad" : top >= HOT ? "watch" : "ok", "coolant", `주행 중 최고 ${top} °C`);
    cards.push(healthCard("냉각수 온도", s, coolant.toFixed(0), "°C", [`주행 중 최고 ${top} °C`, outside !== null && `바깥 온도 ${outside.toFixed(0)} °C`], pastLine((d) => d.coolant, " °C"), coolantRoute));
  }
  if (km !== null) {
    const first = H.drives.find((d) => d.odometer !== null);
    cards.push(healthCard("총 주행거리", null, Math.floor(km).toLocaleString("ko-KR"), "km", [`${whenOf(first.route).slice(0, 10)}부터 ${Math.round(km - first.odometer).toLocaleString("ko-KR")} km 주행`], pastLine((d) => d.odometer, " km")));
  }
  $("health-cards").replaceChildren(...cards);
  drawFilter(told, now);
  drawCodes(told);
  const worst = found.some(([, s]) => s === "bad") ? "bad" : found.length ? "watch" : "ok";
  $("health-sum").replaceChildren(stateMark(worst), found.length ? ` ${found.map(([n]) => n).join(", ")}` : " 기준을 벗어난 값이 없습니다", el("small", {}, `${whenOf(now.route)} 주행이 끝났을 때 기준`));
}

const minutes = (s) => `${Math.round(s / 60)}분`;
function drawFilter(told, now) {
  const { burns, left, mean, cold, warm, with_cold, with_warm } = H.dpf, seen = burns.filter((b) => b.route), last = burns[burns.length - 1], logged = seen[seen.length - 1];
  const row = (name, state, value, note) => el("div", { class: "check" }, el("h4", {}, name), el("div", {}, el("b", {}, value), ...(note ? [el("small", {}, note)] : [])), state ? stateMark(state) : "");
  const rows = [], [soot, sootRoute] = lastOf((d) => d.soot), dates = (b) => `${whenOf(b.route)} 주행`;
  if (soot !== null) rows.push(row("매연량", null, `${soot}%`, (sootRoute === now.route ? "" : `${dates({ route: sootRoute })}의 값. `) + (soot >= SOOT_NEAR ? "재생이 가까워졌습니다. 재생이 시작되면 끝날 때까지(약 10분) 시동을 끄지 마세요." : soot >= SOOT_OPEN ? "보통 95~97%에서 재생을 시작합니다. 80%대에서는 1 km 만에 시작한 적도, 70 km를 더 달린 적도 있습니다." : "보통 95~97%에서 재생을 시작합니다.")));
  if (last) {
    const driven = Math.round(lastOf((d) => d.odometer)[0] - last.odometer);
    rows.push(row("마지막 재생", null, `${driven} km 전`, (last.route ? dates(last) : "그 주행의 기록은 이 PC에 없습니다") + (left === null || !mean ? "" : left ? `. 다음 재생은 약 ${left} km 뒤로 예상 (최근 간격 평균 ${mean} km)` : `. 최근 간격 평균 ${mean} km를 넘어 언제든 시작할 수 있습니다`)));
  }
  if (logged) {
    const cut = seen.filter((b) => b.cut).length, long = logged.length / 60 > BURN_LONG;
    const s = told("DPF 재생 중단", logged.cut ? "bad" : "ok", "dpf-cut", `${dates(logged)}에서 재생이 끝나기 전에 시동이 꺼졌습니다. 다음 주행은 10분 넘게 이어서 달려 주세요.`);
    rows.push(row("재생 중 시동 끔", s, logged.cut ? "중간에 끊김" : "끝까지 마침", `기록된 재생 ${seen.length}번 중 ${cut}번 끊김`));
    if (!logged.cut) rows.push(row("재생에 걸린 시간", told("DPF 재생 시간", long ? "watch" : "ok", "dpf-long", `마지막 재생에 ${minutes(logged.length)} 걸렸습니다. 이 차는 보통 8~10분입니다.`), minutes(logged.length), `지난 재생: ${seen.map((b) => minutes(b.length)).join(", ")}`));
    if (logged.after !== null) rows.push(row("재생 뒤 남은 매연", logged.cut ? null : told("DPF 재생 뒤 매연", logged.after > BURN_LEFT ? "watch" : "ok", "dpf-left", `재생 뒤에도 매연이 ${logged.after}% 남았습니다. 이 차는 보통 25~31%입니다.`), `${logged.after}%`, `지난 재생: ${seen.map((b) => b.after === null ? "모름" : `${b.after}%`).join(", ")}`));
  }
  const gaps = burns.map((b) => b.km).filter((v) => v !== null);
  if (gaps.length) {
    const often = gaps.length > 1 && gaps.slice(-2).every((v) => v < BURN_OFTEN), share = (c, w) => Math.round(c / (c + w) * 100);
    const s = told("DPF 재생이 잦음", often ? "watch" : "ok", "dpf-often", `최근 두 번 ${gaps.slice(-2).join(" km, ")} km 만에 재생했습니다. 짧은 거리만 달리면 매연이 빨리 쌓입니다.`);
    rows.push(row("재생 간격", s, `${gaps[gaps.length - 1]} km`, `지난 간격: ${gaps.join(", ")} km`));
    if (with_cold + with_warm > 0) rows.push(row("찬 엔진으로 달린 시간", null, `${share(with_cold, with_warm)}%`, `지난 재생 간격 동안 ${minutes(with_cold)} (냉각수 75 °C 아래). 매연은 거의 이때만 쌓입니다.` + (cold + warm > 0 ? ` 이번 재생 뒤로는 ${minutes(cold)}, ${share(cold, warm)}%` : "")));
  }
  const oils = seen.filter((b) => b.oil && b.oil[0] !== null && b.oil[1] !== null).map((b) => b.oil[0] - b.oil[1]);
  if (oils.length) rows.push(row("재생과 엔진오일", null, `한 번에 수명 ${(oils.reduce((a, v) => a + v, 0) / oils.length).toFixed(1)}% 감소`, `기록된 재생 ${oils.length}번의 평균. 재생이 잦을수록 엔진오일을 일찍 갈아야 합니다.`));
  const [pressure, pressureRoute] = lastOf((d) => d.pressure || null), all = H.drives.map((d) => d.pressure).filter(Boolean);
  if (pressure !== null) rows.push(row("필터 앞뒤 압력 차", null, `최고 ${pressure} kPa`, `${dates({ route: pressureRoute })}. 지난 주행 ${Math.min(...all)}~${Math.max(...all)} kPa. 세게 가속할수록 높고, 비슷하게 달려도 계속 높아지면 막히는 것일 수 있습니다.`));
  const codes = H.codes.filter((c) => c.dpf);
  rows.push(row("DPF 고장 코드", codes.some(codeActive) ? "bad" : "ok", codes.length ? codes.map((c) => c.code).join(", ") : "없음", codes.length ? "아래 고장 진단 코드를 보세요." : ""));
  $("health-dpf").replaceChildren(el("h3", {}, "DPF (매연 필터) 점검"), ...rows, ...pastLine((d) => d.soot, "% 매연"),
    el("p", {}, "매연량, 재생 뒤 남은 매연, 압력 차는 OBD 장치를 꽂은 주행에만 있습니다. 필터에 쌓인 재의 양은 기록에 없습니다."));
}

const codeActive = (c) => c.current && c.ago < CODE_DRIVES;
function drawCodes(told) {
  const rows = H.codes.map((c) => {
    const active = codeActive(c), level = c.lamp ? "bad" : "watch";
    const text = c.exact ? c.text : `${c.text} (자세한 뜻은 코드로 찾아보세요)`, when = `${whenOf(c.route)} 주행`;
    if (active) {
      if ((H.seen[c.key] || 0) < LEVEL[level]) told(`고장 코드 ${c.code}`, level, c.key, `${c.module}: ${text} (${when})`, c.note);
      else problems.push({ key: c.key, name: c.code, text, level: LEVEL[level] });
    }
    const [state, mark] = !active ? ["past", "지난 기록"] : c.lamp ? ["bad", "✕ 경고등 요청"] : ["watch", c.ago ? "! 최근에 있었음" : "! 지금 있음"];
    return el("div", { class: "code" }, el("b", {}, c.code, ...(c.kind ? [el("small", {}, c.kind.toString(16).toUpperCase().padStart(2, "0"))] : [])),
      el("div", {}, `${c.module}: ${text}`, el("small", {}, `마지막 ${when} · 주행 ${H.drives.length}번 중 ${c.drives}번`)), el("span", { class: `state ${state}` }, mark));
  });
  $("health-codes").replaceChildren(el("h3", {}, "고장 진단 코드"), ...(rows.length ? rows : [el("p", {}, "기록된 고장 코드가 없습니다.")]),
    ...[...new Set(H.codes.map((c) => c.note).filter(Boolean))].map((note) => el("p", {}, `${H.codes.filter((c) => c.note === note).map((c) => c.code).filter((c, i, all) => all.indexOf(c) === i).join(", ")}: ${note}`)),
    el("p", {}, "차의 제어기가 스스로 알린 코드와, OBD 장치가 물어본 엔진·변속기의 코드입니다. 재생기는 읽기만 하고 지우지 않습니다."));
}

const unconfirmed = () => problems.filter((p) => (H.seen[p.key] || 0) < p.level);
function showAlert() {
  const list = unconfirmed();
  $("health-alert").hidden = !list.length;
  $("health-alert").className = list.some((p) => p.level === LEVEL.bad) ? "bad" : "watch";
  $("health-problems").replaceChildren(...list.map((p) => el("li", {}, el("b", {}, p.name), ` ${p.text}`, ...(p.note ? [el("small", {}, p.note)] : []))));
}

async function saveSeen(seen) {
  const r = await fetch("/api/health/seen", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(seen) });
  if (!r.ok) throw new Error(`${r.status}`);
  H.seen = seen;
}

// Called with every look at the program's state: count goes up when the logs were read again
async function checkHealth(count) {
  if (!count || count === healthRead) return;
  const before = healthRead;
  healthRead = count;
  try {
    const data = await (await get("/api/health")).json();
    if (!data.drives.length) return;
    H = data;
    drawHealth();
    // what is over is forgotten, so that it is told when it comes back; what got better may be told when it gets worse again
    const now = Object.fromEntries(problems.filter((p) => H.seen[p.key]).map((p) => [p.key, Math.min(H.seen[p.key], p.level)]));
    if (JSON.stringify(Object.entries(now).sort()) !== JSON.stringify(Object.entries(H.seen).sort())) { await saveSeen(now); drawHealth(); }
    showAlert();
    if (!unconfirmed().length) return;
    pause();
    $("health-body").hidden = false;
    if (!$("health").open) $("health").showModal();
    $("health").scrollTop = 0;
  } catch { healthRead = before; }        // tried again with the next look
}

async function openHealth() {
  $("health").showModal();
  $("health-alert").hidden = true;
  $("health-body").hidden = true;
  $("health-sum").textContent = "불러오는 중 …";
  try { H = await (await get("/api/health")).json(); } catch { $("health-sum").textContent = "차량 상태를 읽지 못했습니다. 재생기를 다시 켜 주세요."; return; }
  if (!H.drives.length) { $("health-sum").textContent = "아직 읽은 주행이 없습니다. 왼쪽 위의 작업이 끝난 뒤 다시 열어 주세요."; return; }
  $("health-body").hidden = false;
  drawHealth();
  showAlert();
}
$("health-open").onclick = openHealth;
$("health-close").onclick = $("health-later").onclick = () => $("health").close();
$("health-seen").onclick = async () => {
  try { await saveSeen(Object.fromEntries(problems.map((p) => [p.key, p.level]))); } catch { $("health-sum").textContent = "저장하지 못했습니다. 다시 눌러 주세요."; return; }
  drawHealth();
  showAlert();
  $("health").close();
};
