"use strict";
// *** every regeneration of the particulate filter, with the state of the car while it burnt (dpf_history.py) ***
const has = (v) => v !== null && v !== undefined;
const some = (v, unit, digits = 0) => has(v) ? fixed(v, digits, unit) : "--";
const mean = (list) => list.length ? list.reduce((a, v) => a + v, 0) / list.length : null;
const burnTime = (s) => has(s) ? `${Math.floor(s / 60)}분 ${String(Math.round(s % 60)).padStart(2, "0")}초` : "--";
const turnedTo = (a, b, digits = 0) => has(a) || has(b) ? `${has(a) ? a.toFixed(digits) : "?"} → ${has(b) ? b.toFixed(digits) : "?"}%` : "--";
const dateOf = (s) => { const d = new Date(s * 1000); return `${d.getFullYear()}-${String(d.getMonth() + 1).padStart(2, "0")}-${String(d.getDate()).padStart(2, "0")}`; };

function burnDate(b) {
  if (b.start) return `${dateOf(b.start)} ${wall(b.start, 0, false)}`;
  if (b.from && b.until) return dateOf(b.from) === dateOf(b.until) ? dateOf(b.from) : `${dateOf(b.from)} ~ ${dateOf(b.until).slice(5)}`;
  return b.until ? `${dateOf(b.until)} 이전` : "시각 모름";
}

async function watchBurn(b) {
  $("dpf").close();
  showView("play");
  if (!D || D.route !== b.route) await openDrive(b.route);
  if (!D || D.route !== b.route) return;
  leaveClip();
  seek(D.segments[0].t0 + b.at, true);
}

function burnState(b) {
  if (!b.route) return [el("p", {}, "이 재생의 주행 로그가 이 PC에 없습니다. 거리는 엔진이 OBD로 알려 준 값이고, 그때의 차 상태는 알 수 없습니다.")];
  if (!b.version) return [el("p", {}, "차 상태를 아직 읽는 중입니다. 잠시 뒤 다시 열어 주세요.")];
  const rows = [
    ["재생 중 달린 거리", some(b.distance, " km", 1)], ["평균 속도", some(b.speed, " km/h")], ["정차한 시간", has(b.stopped) ? `${b.stopped}%` : "--"], ["엔진 회전수 (중간값)", some(b.rpm, " rpm")],
    ["냉각수 온도", b.coolant ? `시작 ${b.coolant[0]} °C, 최고 ${b.coolant[1]} °C` : "--"], ["바깥 온도", some(b.outside, " °C", 1)], ["배터리 전압", some(b.volt, " V", 1)], ["시작할 때 남은 연료", some(b.fuel_left, " L")],
    ["타이어 (주행이 끝났을 때)", b.tires ? `앞 ${b.tires.slice(0, 2).map((v) => psi(v).toFixed(0)).join(" / ")}, 뒤 ${b.tires.slice(2).map((v) => psi(v).toFixed(0)).join(" / ")} psi` : "--"],
    ["이전 재생부터 찬 엔진으로 달린 시간", has(b.cold) ? `${b.cold}% (냉각수 75 °C 아래)` : "--"],
  ];
  const open = el("button", { onclick: () => watchBurn(b) }, "이 재생의 시작부터 보기");
  return [el("dl", {}, ...rows.map(([name, value]) => el("div", {}, el("dt", {}, name), el("dd", {}, value)))), ...(app.drives.some((r) => r.route === b.route) ? [open] : [])];
}

function showBurns(data) {
  const burns = [...data.burns].reverse(), logged = burns.filter((b) => b.length), gaps = burns.map((b) => b.km).filter(has);
  const oil = logged.filter((b) => b.oil && has(b.oil[0]) && has(b.oil[1])).map((b) => b.oil[0] - b.oil[1]), cut = logged.filter((b) => b.cut).length;
  $("dpf-note").textContent = burns.length ? "줄을 누르면 그때의 차 상태가 펼쳐집니다." + (data.reading ? ` 아직 읽지 않은 재생이 ${data.reading}번 있습니다. 잠시 뒤 다시 열어 주세요.` : "") : "이 PC에 받은 주행에는 DPF 재생이 없습니다.";
  for (const id of ["dpf-tiles", "dpf-table", "dpf-foot"]) $(id).hidden = !burns.length;
  if (!burns.length) return;

  const tiles = [
    ["재생 횟수", `${burns.length}번`, `주행 기록 있음 ${logged.length}번, 중간에 끊김 ${cut}번`],
    ["평균 걸린 시간", burnTime(mean(logged.map((b) => b.length))), logged.length ? `${burnTime(Math.min(...logged.map((b) => b.length)))} ~ ${burnTime(Math.max(...logged.map((b) => b.length)))}` : ""],
    ["평균 재생 간격", some(mean(gaps), " km"), gaps.length ? `최근 ${gaps[0]} km` : ""],
    ["재생 한 번의 엔진오일 수명", oil.length ? `-${mean(oil).toFixed(1)}%` : "--", oil.length ? `기록된 ${oil.length}번 합계 -${oil.reduce((a, v) => a + v, 0).toFixed(1)}%` : ""],
    ["마지막 재생 뒤", has(data.now) ? some(Math.max(0, data.now - burns[0].odometer), " km") : "--", burnDate(burns[0])],
  ];
  $("dpf-tiles").replaceChildren(...tiles.map(([name, value, note]) => el("div", {}, el("span", {}, name), el("b", {}, value), el("small", {}, note))));

  const head = ["재생 시작", "걸린 시간", "총 주행거리", "이전 재생부터", "매연량", "엔진오일 수명", "쓴 연료", "결과"], rows = [];
  burns.forEach((b, i) => {
    const more = el("tr", { class: "more" }, el("td", { colspan: head.length }, ...burnState(b)));
    more.hidden = i > 0;
    const name = el("button", { "aria-expanded": i === 0 }, burnDate(b));
    const values = [burnTime(b.length), some(Math.floor(b.odometer), " km"), some(b.km, " km"), turnedTo(b.soot_before, b.after), b.oil ? turnedTo(...b.oil, 1) : "--", some(b.fuel_used, " L", 2)];
    // a click on the button comes up here, too
    rows.push(el("tr", { class: "burn", onclick: () => { more.hidden = !more.hidden; name.setAttribute("aria-expanded", !more.hidden); } }, el("td", {}, name), ...values.map((x) => el("td", {}, x)),
      el("td", b.cut ? { class: "cut" } : {}, !b.length ? "로그 없음" : b.cut ? "중간에 끊김" : "끝까지 마침")), more);
  });
  $("dpf-table").replaceChildren(el("table", {}, el("thead", {}, el("tr", {}, ...head.map((x) => el("th", {}, x)))), el("tbody", {}, ...rows)));
}

async function openBurns() {
  for (const id of ["dpf-tiles", "dpf-table", "dpf-foot"]) $(id).hidden = true;
  $("dpf-note").textContent = "읽는 중 …";
  $("dpf").showModal();
  try { showBurns(await (await get("/api/dpf")).json()); } catch { $("dpf-note").textContent = "DPF 재생 이력을 읽지 못했습니다. 재생기를 껐다가 다시 켜 주세요."; }
}
$("dpf-open").onclick = openBurns;
$("dpf-close").onclick = () => $("dpf").close();
