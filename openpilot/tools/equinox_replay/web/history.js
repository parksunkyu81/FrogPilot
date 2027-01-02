"use strict";
// *** the drives by week and by month (sums in trip.py, with the car's own equinox_trip_history.py) ***
let sums = null, period = "week";
const PERIOD = { week: { now: "이번 주", last: "지난주", name: "주", bars: 12 }, month: { now: "이번 달", last: "지난달", name: "달", bars: 12 } };
const fixed = (x, n, unit) => x === null || x === undefined ? "--" : x.toLocaleString("en-US", { minimumFractionDigits: n, maximumFractionDigits: n }) + unit;
const FIELDS = [
  ["연비", (g) => fixed(g.km_l, 1, " km/L")],
  ["연료비", (g) => fixed(g.won, 0, "원")],
  ["퓨얼컷", (g) => fixed(g.cut_pct, 0, "%")],
  ["브레이크 (10 km당)", (g) => fixed(g.brakes_10km, 0, "회")],
];
const hours = (s) => { const m = Math.round(s / 60); return m < 60 ? `${m}분` : `${Math.floor(m / 60)}시간 ${m % 60}분`; };
const dayText = (d) => `${d.getMonth() + 1}/${d.getDate()}`;
const firstDay = (g) => new Date(g.from + "T00:00");

function periodName(g, short = false) {
  const d = firstDay(g);
  if (period === "month") return short ? `${d.getMonth() + 1}월` : `${d.getFullYear()}년 ${d.getMonth() + 1}월`;
  if (short) return dayText(d);
  const end = new Date(d);
  end.setDate(d.getDate() + 6);
  return `${dayText(d)} ~ ${dayText(end)}`;
}

/** The first day of this week or month, or of the one before, as the server writes it. */
function periodStart(back) {
  const d = new Date();
  if (period === "month") d.setMonth(d.getMonth() - back, 1);
  else d.setDate(d.getDate() - (d.getDay() + 6) % 7 - 7 * back);
  return `${d.getFullYear()}-${String(d.getMonth() + 1).padStart(2, "0")}-${String(d.getDate()).padStart(2, "0")}`;
}

async function openHistory() {
  sums = null;
  $("history").showModal();
  showHistory("읽는 중 …");
  try {
    sums = await (await get(`/api/history?price=${clamp(Math.round(+localStorage.getItem("fuel-price") || 0), 0, 9999)}`)).json();
    showHistory();
  } catch { showHistory("운행 기록을 읽지 못했습니다. 창을 닫았다가 다시 열어 주세요."); }
}

function showHistory(note = "") {
  const rows = sums ? sums[period] : [], P = PERIOD[period];
  for (const k of ["week", "month"]) $("history-" + k).setAttribute("aria-selected", k === period);
  if (sums && !note) note = rows.length ? ["이 PC에 받은 주행만 더한 값입니다.",
    sums.unpriced && sums.price ? `가격 기록이 없는 주행 ${sums.unpriced}번은 1 L ${sums.price.toLocaleString("en-US")}원으로 계산했습니다.` : "",
    sums.holes ? `로그가 빠진 주행 ${sums.holes}번은 남은 구간만 더했습니다.` : "",
    sums.missing ? `아직 계산하지 않은 주행이 ${sums.missing}번 있습니다. 계산이 끝난 뒤 다시 열어 주세요.` : ""].filter(Boolean).join(" ")
    : sums.missing ? "아직 계산 중입니다. 잠시 뒤 다시 열어 주세요." : "이 PC에 받은 주행이 없습니다.";
  $("history-note").textContent = note;
  for (const id of ["history-tiles", "history-title", "history-chart", "history-table"]) $(id).hidden = !rows.length;
  if (!rows.length) return;

  const at = (back) => rows.find((g) => g.from === periodStart(back)), now = at(0), last = at(1);
  $("history-tiles").replaceChildren(...FIELDS.map(([name, value]) =>
    el("div", {}, el("span", {}, `${P.now} ${name}`), el("b", {}, now ? value(now) : "--"), el("small", {}, `${P.last} ${last ? value(last) : "--"}`))));

  $("history-title").textContent = `${P.name}별 연비 (km/L)`;
  drawHistory(rows.slice(0, P.bars).reverse());
  const head = [period === "week" ? "기간" : "달", "운행", "거리", "운행 시간", ...FIELDS.map(([name]) => name)];
  $("history-table").replaceChildren(el("table", {}, el("thead", {}, el("tr", {}, ...head.map((x) => el("th", {}, x)))),
    el("tbody", {}, ...rows.map((g) => el("tr", {}, ...[periodName(g), `${g.drives}번`, fixed(g.distance / 1000, 0, " km"), hours(g.moving), ...FIELDS.map(([, value]) => value(g))].map((x) => el("td", {}, x)))))));
}

function drawHistory(rows) {
  const c = $("history-chart"), [g, w, h] = fit(c), top = Math.max(5, Math.ceil(Math.max(...rows.map((r) => r.km_l || 0)) / 5) * 5);
  const step = Math.min(90, (w - 52) / rows.length), X = (i) => 40 + (i + .5) * step, Y = (y) => h - 22 - y / top * (h - 44), wide = Math.min(24, step * .6);
  c.setAttribute("role", "img");
  c.setAttribute("aria-label", rows.map((r) => `${periodName(r)} ${FIELDS[0][1](r)}`).join(", "));
  g.textBaseline = "middle"; g.lineWidth = 1;
  for (let y = 0; y <= top; y += 5) {
    g.strokeStyle = C.line; g.beginPath(); g.moveTo(40, Math.round(Y(y)) + .5); g.lineTo(w - 12, Math.round(Y(y)) + .5); g.stroke();
    g.textAlign = "right"; g.fillStyle = C["ink-2"]; g.fillText(y, 34, Y(y));
  }
  g.textAlign = "center";
  rows.forEach((r, i) => {
    g.fillStyle = C["ink-2"]; g.fillText(periodName(r, true), X(i), h - 9);
    if (r.km_l === null) return;
    g.fillStyle = C.s1; g.beginPath(); g.roundRect(X(i) - wide / 2, Y(r.km_l), wide, Y(0) - Y(r.km_l), [4, 4, 0, 0]); g.fill();
    g.fillStyle = C.ink; g.fillText(r.km_l.toFixed(1), X(i), Y(r.km_l) - 9);
  });
  c.onpointermove = (p) => {
    const r = rows[Math.floor((p.clientX - c.getBoundingClientRect().left - 40) / step)];
    if (!r) return hideTip();
    showTip([[null, periodName(r), `${r.drives}번 · ${fixed(r.distance / 1000, 0, " km")}`], ...FIELDS.map(([name, value]) => [null, value(r), name])], p.clientX, p.clientY);
  };
  c.onpointerleave = hideTip;
}

$("history-open").onclick = openHistory;
$("history-close").onclick = () => $("history").close();
for (const k of ["week", "month"]) $("history-" + k).onclick = () => { period = k; showHistory(); };
addEventListener("resize", () => { if ($("history").open) showHistory(); });
