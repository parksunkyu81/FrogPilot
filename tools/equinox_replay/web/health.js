"use strict";
// The state of the car at the end of the last drive (health.py), with how each value went over the drives on this PC.
const KPA_PER_PSI = 6.89476, psi = (kpa) => kpa / KPA_PER_PSI;
const TIRES = ["왼쪽 앞", "오른쪽 앞", "왼쪽 뒤", "오른쪽 뒤"];
const TIRE_LOW = 30, TIRE_DANGER = 26;       // [psi] TIRE_LOW_PSI, TIRE_DANGER_PSI in equinox_hud.cc
const TIRE_APART = 28;                       // [kPa] about 4 psi: one tire this far under the best one
// Only what is clearly out of line. In 79 drives charging was 12.5-15.1 V (the generator is let down at times) and the battery 12.1 V or more with the key on
const CHARGE_LOW = 12.2, REST_LOW = 11.8, REST_DANGER = 11.5;
const OIL_LOW = 20, OIL_DANGER = 5, FUEL_LOW = 8, FUEL_DANGER = 4, HOT = 105, HOT_DANGER = 115, SOOT_HIGH = 80;
const STATES = { ok: ["좋음", "✓"], watch: ["확인 필요", "!"], bad: ["점검 필요", "✕"] };
const limit = (v, low, danger) => v < danger ? "bad" : v < low ? "watch" : "ok";
let H = null;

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
  const told = (name, state) => { if (state && state !== "ok") found.push([name, state]); return state; };

  const [kpa, tireRoute] = lastOf((d) => d.tires), states = kpa && tireStates(kpa);
  $("health-tires").replaceChildren(...TIRES.map((name, i) => el("div", { class: `tire t${i}` + (kpa ? ` ${told(name + " 타이어", states[i])}` : "") }, el("h3", {}, name),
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
    const s = told("엔진오일", limit(oil, OIL_LOW, OIL_DANGER));
    cards.push(healthCard("엔진오일 수명", s, oil.toFixed(0), "%", ["계기판 값과 맞는지 아직 확인하지 않은 값입니다."], pastLine((d) => d.oil, "%"), oilRoute, oil));
  }
  const [charge, chargeRoute] = lastOf((d) => d.charge), [rest, restRoute] = lastOf((d) => d.rest);
  if (charge !== null || rest !== null) {
    const a = charge === null ? "ok" : limit(charge, CHARGE_LOW, 0), b = rest === null ? "ok" : limit(rest, REST_LOW, REST_DANGER);
    const s = told("배터리", [a, b].includes("bad") ? "bad" : [a, b].includes("watch") ? "watch" : "ok");
    cards.push(healthCard("배터리", s, charge === null ? "--" : charge.toFixed(1), "V 충전 중 (시동 켜짐)", [rest !== null && `시동 걸기 전 ${rest.toFixed(1)} V (${whenOf(restRoute)})`], pastLine((d) => d.charge, " V", 1), chargeRoute));
  }
  const [km] = lastOf((d) => d.odometer), [soot, sootRoute] = lastOf((d) => d.soot);
  if (km !== null) {
    const known = H.regen && H.regen.odometer <= km, since = known ? Math.round(km - H.regen.odometer) : null;
    const high = soot !== null && sootRoute === now.route && soot >= SOOT_HIGH;
    cards.push(healthCard("DPF (매연 필터)", null, known ? `${since}` : "--", "km 전에 재생", [known && (H.regen.route ? `마지막 재생: ${whenOf(H.regen.route)} 주행` : "그 주행의 기록은 이 PC에 없습니다"),
      soot !== null && `매연 ${soot}%` + (sootRoute === now.route ? "" : ` (${whenOf(sootRoute)})`) + (high ? ", 곧 재생할 수 있음" : "")], pastLine((d) => d.soot, "%")));
  }
  const [coolant, coolantRoute] = lastOf((d) => d.coolant), [outside] = lastOf((d) => d.outside);
  if (coolant !== null) {
    const s = told("냉각수 온도", coolant >= HOT_DANGER ? "bad" : coolant >= HOT ? "watch" : "ok");
    cards.push(healthCard("냉각수 온도", s, coolant.toFixed(0), "°C", [outside !== null && `바깥 온도 ${outside.toFixed(0)} °C`], pastLine((d) => d.coolant, " °C"), coolantRoute));
  }
  if (km !== null) {
    const first = H.drives.find((d) => d.odometer !== null);
    cards.push(healthCard("총 주행거리", null, Math.floor(km).toLocaleString("ko-KR"), "km", [`${whenOf(first.route).slice(0, 10)}부터 ${Math.round(km - first.odometer).toLocaleString("ko-KR")} km 주행`], pastLine((d) => d.odometer, " km")));
  }
  $("health-cards").replaceChildren(...cards);
  const worst = found.some(([, s]) => s === "bad") ? "bad" : found.length ? "watch" : "ok";
  $("health-sum").replaceChildren(stateMark(worst), found.length ? ` ${found.map(([n]) => n).join(", ")}` : " 기준을 벗어난 값이 없습니다", el("small", {}, `${whenOf(now.route)} 주행이 끝났을 때 기준`));
}

async function openHealth() {
  $("health").showModal();
  $("health-body").hidden = true;
  $("health-sum").textContent = "불러오는 중 …";
  try { H = await (await get("/api/health")).json(); } catch { $("health-sum").textContent = "차량 상태를 읽지 못했습니다. 재생기를 다시 켜 주세요."; return; }
  if (!H.drives.length) { $("health-sum").textContent = "아직 읽은 주행이 없습니다. 왼쪽 위의 작업이 끝난 뒤 다시 열어 주세요."; return; }
  $("health-body").hidden = false;
  drawHealth();
}
$("health-open").onclick = openHealth;
$("health-close").onclick = () => $("health").close();
