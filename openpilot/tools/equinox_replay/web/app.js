"use strict";
const $ = (id) => document.getElementById(id);
const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const C = Object.fromEntries(["surface", "raised", "line", "ink", "ink-2", "s1", "s2", "s3", "s4", "critical", "warning"].map((k) => [k, css("--" + k)]));
const el = (tag, attrs = {}, ...kids) => {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) k.startsWith("on") ? e.addEventListener(k.slice(2), v) : e.setAttribute(k, v);
  e.append(...kids);
  return e;
};
const get = async (url) => {
  const r = await fetch(url);
  if (!r.ok) throw new Error(`${url}: ${r.status}`);
  return r;
};
const mmss = (s) => { s = Math.max(0, Math.floor(s)); return `${Math.floor(s / 60)}:${String(s % 60).padStart(2, "0")}`; };
const wall = (start, t, seconds = true) => { const d = new Date((start + t) * 1000), two = (x) => String(x).padStart(2, "0"); return `${two(d.getHours())}:${two(d.getMinutes())}` + (seconds ? ":" + two(d.getSeconds()) : ""); };
const clamp = (x, a, b) => Math.min(b, Math.max(a, x));
const lower = (a, x) => { let l = 0, h = a.length; while (l < h) { const m = (l + h) >> 1; a[m] <= x ? l = m + 1 : h = m; } return Math.max(0, l - 1); };

let app = { drives: [], parts: {}, metrics: {} }, own = {}, version = -1;
let D = null, R = null, A = null;       // the open drive: signals, its score, and the ATC check
let cur = 0, playing = false, rate = 1, tab = "scenes", opening = 0;
let T = null;                           // the trip summary of the open drive
let clip = null;                        // only this part is played: {a, b} of the video, {from, to} of the fault itself
let seg = -1, F = null;                 // segment being played, and its overlay
const cache = new Map();                // overlay per segment
let front = $("va"), rear = $("vb");
let lastTick = 0, wantSeek = null, drawn = null;

// *** the driver's rating ***
const starText = (n) => "★".repeat(n) + "☆".repeat(5 - n);
function showRating() {
  const s = R && R.rating, c = s && s.compare, rows = $("rating-rows");
  $("rating-stars").textContent = s ? starText(s.stars) : "평가하지 않음";
  $("rating-stars").className = s ? "" : "none";
  $("rating-stars").setAttribute("aria-label", s ? `별 5개 중 ${s.stars}개` : "평가하지 않음");
  const day = (t) => { const d = new Date(t * 1000); return `${d.getMonth() + 1}월 ${d.getDate()}일 ${wall(t, 0, false)}에 평가`; };
  $("rating-note").textContent = !s ? "나쁘다는 뜻이 아닙니다. 주행을 마치고 P에서 별을 누르면 여기에 나옵니다."
    : [s.time ? day(s.time) : "", s.part ? `${s.km.toFixed(1)}km까지 달리고 매긴 평가` : "", c ? "" : "비교할 주행이 아직 모자랍니다"].filter(Boolean).join(" · ");
  rows.replaceChildren();
  if (!c) return;
  const more = c.rows.filter((r) => r.more), who = c.basis === "good" ? `별 4~5개 주행 ${c.n}개` : `비슷한 속도의 주행 ${c.n}개`;
  rows.append(el("p", {}, more.length ? `${who}보다 많았던 것 (10km마다)` : `${who}보다 눈에 띄게 많았던 것이 없습니다.`));
  for (const r of more) rows.append(el("div", { class: "metric" }, el("span", {}, r.name), el("span", {}, el("b", {}, `${r.value.toFixed(1)}번`), ` / ${r.usual.toFixed(1)}번`)));
  if (more.length) rows.append(el("p", {}, el("small", {}, "먼저 살펴볼 곳입니다. 평가의 원인이라는 뜻은 아닙니다.")));
}

// *** list of drives ***
async function loadDrives() {
  app = await (await get("/api/drives")).json();
  await loadMemory();
  version = app.version;
  const box = $("drives");
  box.replaceChildren();
  let day = "";
  for (const r of app.drives) {
    const d = r.start ? r.label.slice(0, 10) : "날짜 모름";
    if (d !== day) box.append(el("div", { class: "day" }, day = d));
    box.append(el("button", { class: "drive", role: "option", "data-route": r.route, "aria-selected": D && D.route === r.route, onclick: () => openDrive(r.route) },
      el("span", {}, r.start ? r.label.slice(11) : r.route.slice(0, 8)),
      el("b", {}, r.total === null ? "-" : r.total.toFixed(0)),
      el("small", { class: "rated" + (r.rating ? "" : " none") }, r.rating ? starText(r.rating.stars) : "평가 없음"),
      el("small", {}, `${r.km.toFixed(1)}km` + (r.atc ? driveCheck(r.atc) : "") + (r.total === null ? " · 2km 미만" : "") + (r.video ? "" : " · 영상 없음") + (r.analysed ? " · AI 분석" : ""))));
  }
  if (D) { R = app.drives.find((r) => r.route === D.route) || R; showScore(); loadCheck(D.route); loadTrip(D.route); loadBrakes(D.route); }
  else {
    const first = app.drives.find((r) => r.video && r.total !== null) || app.drives[0];
    if (first) openDrive(first.route);
  }
}

async function watchWork() {
  try {
    const s = await (await get("/api/state")).json();
    const w = s.state;
    showSync(s.sync);
    if (s.limits) showLimits(s.limits);
    showMemoryState(s.memory);
    checkHealth(w.health);
    if (s.version !== version) { await loadDrives(); if (!$("problems").hidden) loadProblems(); loadAnalysis(); }
    $("work").textContent = w.busy ? `${w.step}${w.total ? ` ${w.done}/${w.total}` : ""} …` : (w.error || (app.drives.length ? `주행 ${app.drives.length}개` : "이 PC에 주행이 없습니다. '콤마3에서 받기'를 누르세요."));
    $("refresh").disabled = w.busy;
    setTimeout(watchWork, w.busy || s.sync.step !== "idle" ? 700 : 4000);
  } catch {
    $("work").textContent = "프로그램이 꺼졌습니다. run.bat으로 다시 여세요.";
    setTimeout(watchWork, 3000);
  }
}

async function openDrive(route) {
  const mine = ++opening;
  pause();
  leaveClip();
  $("stage-note").textContent = "여는 중 …";
  let d;
  try { d = await (await get(`/api/drive/${route}`)).json(); }
  catch (e) { $("stage-note").textContent = "이 주행을 열지 못했습니다: " + e.message; return; }
  if (mine !== opening) return;
  D = d;
  R = app.drives.find((r) => r.route === route);
  showWhy(null);
  const by = {};
  for (const [t, k, v] of D.texts) (by[k] ??= { t: [], v: [] }, by[k].t.push(t), by[k].v.push(v));
  D.by = by;
  D.end = D.t[D.t.length - 1];
  D.plan = D.signals.dc.map((x, i) => D.signals.v[i] > 1 ? x * D.signals.v[i] ** 2 : 0);
  D.real = D.signals.c.map((x, i) => D.signals.v[i] > 1 ? x * D.signals.v[i] ** 2 : 0);
  D.kph = D.signals.v.map((x) => Math.max(0, x * 3.6));
  D.leadKph = D.signals.lead_v.map((x, i) => D.signals.lead[i] > 0 ? Math.max(0, x * 3.6) : null);
  D.capKph = D.signals.cap.map((x) => x > 0 && x < 200 ? x : null);
  D.cmd = D.signals.accel_cmd.map((x, i) => D.signals.long[i] > 0 ? x : null);
  D.planOn = D.plan.map((x, i) => D.signals.lat[i] > 0 ? x : null);
  A = null; D.capPc = D.t.map(() => null); D.latchPc = null;
  putMemory();
  loadCheck(route);
  T = null;
  loadTrip(route);
  brakes = null;
  loadBrakes(route);
  mapOpen();
  cache.clear();
  seg = -1; F = null; cur = 0; drawn = null;
  for (const v of [front, rear]) { v.classList.remove("on"); v.removeAttribute("src"); v.load(); v.seg = null; }
  document.querySelectorAll(".drive").forEach((b) => b.setAttribute("aria-selected", b.dataset.route === route));
  showScore();
  loadAnalysis();
  seek(D.segments[0].t0 + .1);
}

// *** score ***
function showScore() {
  const total = R && R.total !== null && R.total !== undefined;
  $("total").firstElementChild.textContent = total ? R.total.toFixed(0) : "-";
  $("total").lastElementChild.textContent = total ? (R.margin === null ? "점" : `점 (±${R.margin.toFixed(0)})`) : "";
  $("total-note").textContent = !total ? "2km보다 짧은 주행은 점수를 내지 않습니다."
    : (R.margin === null ? "짧은 주행이라 참고만 하세요. " : "") + `평소 주행이 70점 · ${R.km.toFixed(1)}km, ${R.minutes.toFixed(0)}분, 평균 ${R.speed.toFixed(0)}km/h`;
  const box = $("parts");
  box.replaceChildren();
  for (const [k, p] of Object.entries(app.parts)) {
    const x = total && R.parts[k];
    const bar = el("i");
    bar.style.width = (x ? x.points : 0) + "%";
    const row = el("div", { class: "part", tabindex: 0 }, el("span", {}, p.name), el("div", { class: "bar" }, bar), el("b", {}, x ? x.points.toFixed(0) : "-"));
    tipOn(row, () => x ? [[null, `${x.points.toFixed(1)}점`, p.name], [null, `${x.weight.toFixed(0)}%`, "종합에서 차지하는 비중"]] : [[null, "없음", k === "atc" ? "ATC로 돈 회전이 없습니다" : "잴 수 있는 구간이 없습니다"]]);
    box.append(row);
  }
  $("own-score").value = D && own[D.route] !== undefined ? own[D.route] : "";
  showRating();
  showList();
}

// *** trip summary, as the car shows it in P (valuesOf in equinox_trip_summary.cc) ***
async function loadTrip(route) {
  let got = null, error = "";
  if (!T) showTrip("계산 중 …");
  try { got = await (await get(`/api/trip/${route}`)).json(); }
  catch { error = "이 주행의 요약을 계산하지 못했습니다."; }
  if (!D || D.route !== route) return;
  T = got;
  showTrip(error);
}

function showTrip(note = "") {
  const box = $("trip-rows");
  box.replaceChildren();
  $("trip-price").hidden = !T || T.price > 0;
  $("trip-note").textContent = note;
  if (!T) return;
  const time = (m) => m < 60 ? `${m}분` : `${Math.floor(m / 60)}시간 ${m % 60}분`;
  // Whole minutes that add up: stopped is what the other two leave
  const total = Math.floor(T.total / 60), moving = Math.min(total, Math.round(T.moving / 60));
  const km = T.distance / 1000, known = T.fuel >= .005;
  // The price the car had on that drive, else the owner's, else the newest drive's that has one
  const typed = localStorage.getItem("fuel-price") || "", price = T.price || +typed || T.last_price;
  $("fuel-price").value = typed;
  $("fuel-price").placeholder = T.last_price || "";
  const row = (name, value, kind = "") => box.append(el("dt", {}, name), el("dd", kind ? { class: kind } : {}, value));
  row("총 운행 시간", time(total));
  row("정지 시간", time(total - moving), "stopped");
  row("운행 시간", time(moving), "moving");
  row("주행 거리", `${km.toFixed(1)} km`);
  row("연비", known ? `${(km / T.fuel).toFixed(1)} km/L` : "--");
  row("연료비", known ? `${price ? Math.round(T.fuel * price).toLocaleString("en-US") + "원" : "--"}(${T.fuel.toFixed(1)} L)` : "--");
  // As the car's 연료 잔량 in P: litres left at the end of the drive and, in brackets, used from a full tank
  const left = Math.min(T.tank, Math.round(T.left));
  row("연료", T.left > 0 ? `${left}(${T.tank - left}) L` : "--");
  // As in the car's summary: seconds too while short, and the share of the moving time
  const cut = Math.floor(T.cut), cutTime = cut >= 600 ? time(Math.floor(cut / 60)) : cut < 60 ? `${cut}초` : `${Math.floor(cut / 60)}분 ${cut % 60}초`;
  row("퓨얼컷", `${cutTime}(${T.moving > 0 ? clamp(Math.round(T.cut / T.moving * 100), 0, 99) : 0}%)`, "moving");
  if (T.dpf > 0) row("DPF 재생", `동작함(${T.dpf < 60 ? "1분 미만" : time(Math.floor(T.dpf / 60))})`, "dpf");
  if (T.holes) $("trip-note").textContent = "로그가 빠진 구간이 있어, 남은 구간만 더한 값입니다.";
}

function showList() {
  for (const k of ["scenes", "turns", "metrics"]) $("tab-" + k).setAttribute("aria-selected", tab === k);
  const box = $("list");
  box.replaceChildren();
  const none = (s) => box.append(el("p", {}, el("small", {}, s)));
  if (tab === "turns") return showTurns(box, none);
  if (!R || !R.scenes) return none("점수를 낸 주행이 아닙니다.");
  if (tab === "scenes") {
    for (const s of R.scenes) {
      const t = s.t - D.t0;
      box.append(el("button", { class: "item", onclick: () => seek(t - 5, true) }, el("span", {}, mmss(t)),
        el("span", {}, s.why[0], ...(s.why.length > 1 ? [el("small", {}, s.why.slice(1).join(", "))] : [])), el("span", {}, `-${s.points.toFixed(1)}`)));
    }
    if (!R.scenes.length) none("감점된 장면이 없습니다.");
  } else {
    for (const [k, m] of Object.entries(app.metrics)) {
      const names = { track: "계획한 길과의 차이", latjerk: "좌우 흔들림", center: "차로 안 흔들림 폭", jerk: "가감속 변화", harsh: "급한 가감속 비율", brake: "브레이크", gas: "가스", steer: "핸들 잡기" };
      const x = R.metrics[k];
      box.append(el("div", { class: "metric" }, el("span", {}, names[k] || m.name), el("span", {}, x === undefined ? "-" : `${x.toFixed(2)} ${m.unit}`)));
    }
  }
}

// *** playing ***
const segmentAt = (t) => { let k = 0; D.segments.forEach((s, i) => { if (s.t0 <= t) k = i; }); return k; };

function overlayOf(i) {
  const name = `${D.route}--${D.segments[i].n}`;
  if (!cache.has(name)) {
    cache.set(name, (async () => {
      const [b, times] = await Promise.all([
        get(`/api/frames/${name}`).then((r) => r.arrayBuffer()),
        D.segments[i].video ? get(`/api/times/${name}`).then((r) => r.json()).catch(() => null) : null]);
      const [frames, lines, points] = new Int32Array(b, 0, 4);
      const t = Array.from(new Float64Array(b, 16, frames), (x) => x - D.t0);
      const at = 16 + 8 * frames;
      return { frames, lines, points, t, times, lead: new Int16Array(b, at, frames * 3), prob: new Uint8Array(b, at + frames * 6, frames * 6), px: new Int16Array(b.slice(at + frames * 12)) };
    })());
    if (cache.size > 6) cache.delete(cache.keys().next().value);
  }
  return cache.get(name);
}

function attach(v, i) {
  if (v.seg === i) return;
  v.seg = i;
  if (D.segments[i].video) { v.src = `/api/video/${D.route}--${D.segments[i].n}.mp4`; v.load(); }
  else v.removeAttribute("src");
}

const CLIP_BEFORE = 2, CLIP_AFTER = 1.5;           // [s] around the fault, to see it begin and end
function playClip(from, to, title, text, moment = null) {
  from = clamp(from - D.t0, D.segments[0].t0, D.end); to = clamp(to - D.t0, from, D.end);
  clip = { a: Math.max(D.segments[0].t0, from - CLIP_BEFORE), b: Math.min(D.end - .1, to + CLIP_AFTER), from, to, moment };
  D.redo = null;
  showRedo(null);
  $("clip-title").textContent = title;
  $("clip-text").textContent = [text, `문제 구간 ${mmss(from)}~${mmss(to)} (${Math.max(1, Math.round(to - from))}초)`].filter(Boolean).join(" · ");
  $("clip").hidden = false;
  showWhy(moment);
  seek(clip.a, true);
}
function leaveClip() { clip = null; $("clip").hidden = true; if (D) D.redo = null; }
const hop = (s) => seek(clip ? clamp(cur + s, clip.a, clip.b) : cur + s);

async function seek(t, play = false) {
  if (!D) return;
  t = clamp(t, D.segments[0].t0, D.end);
  if (clip && (t < clip.a - .1 || t > clip.b + .1)) leaveClip();         // the owner went somewhere else in the drive
  const i = segmentAt(t), route = D.route, ticket = wantSeek = {};
  if (play) playing = true;
  cur = t;
  draw();
  let f;
  try { f = await overlayOf(i); } catch { f = null; }
  if (!D || D.route !== route || wantSeek !== ticket) return;
  if (i !== seg) {
    if (rear.seg === i) [front, rear] = [rear, front];
    attach(front, i);
    front.classList.add("on");
    rear.classList.remove("on");
    rear.pause();
    seg = i;
  }
  F = f;
  const hasVideo = D.segments[i].video && F && F.times;
  front.classList.toggle("on", !!hasVideo);
  $("stage-note").textContent = hasVideo ? "" : "이 구간은 영상이 없어 경로만 보여 줍니다.";
  if (hasVideo) {
    const k = lower(F.t, t);
    front.currentTime = (F.times[Math.min(k, F.times.length - 1)] || 0) + .01;
    front.playbackRate = rate;
    if (playing) front.play().catch(() => {});
  }
  wantSeek = null;
  if (i + 1 < D.segments.length) { overlayOf(i + 1).catch(() => {}); attach(rear, i + 1); }
  showPlay();
  draw();
}

function showPlay() { $("play").textContent = playing ? "❚❚ 멈춤" : "▶ 재생"; }
function pause() { playing = false; front.pause(); showPlay(); }
function toggle() {
  if (!D) return;
  playing = !playing;
  if (playing && clip && cur >= clip.b - .1) return seek(clip.a, true);
  if (playing && cur >= D.end - .2) return seek(D.segments[0].t0, true);
  if (videoOn()) playing ? front.play().catch(() => {}) : front.pause();
  showPlay();
}
const videoOn = () => D && seg >= 0 && front.classList.contains("on") && F && F.times;

function tick(now) {
  const dt = Math.min(.25, (now - lastTick) / 1000);
  lastTick = now;
  if (D && !wantSeek && seg >= 0) {
    const s = D.segments[seg];
    let over = false;
    if (videoOn()) {
      if (!front.seeking && front.readyState >= 2) {
        const k = lower(F.times, front.currentTime + .002);
        cur = F.t[Math.min(k, F.frames - 1)];
      }
      over = front.ended;
    } else if (playing) {
      cur += dt * rate;
      over = cur >= s.t1;
    }
    if (clip && playing && cur >= clip.b) pause();
    else if (over && playing) {
      if (seg + 1 < D.segments.length) seek(D.segments[seg + 1].t0 + .001, true);
      else pause();
    }
    if (drawn !== cur) draw();
  }
  requestAnimationFrame(tick);
}

// *** drawing ***
function fit(c) {
  const w = c.clientWidth, h = c.id === "overlay" || c.id === "map" ? c.clientHeight : +c.getAttribute("data-h") || (c.dataset.h = c.getAttribute("height"), +c.dataset.h);
  const k = devicePixelRatio || 1;
  if (c.width !== Math.round(w * k) || c.height !== Math.round(h * k)) { c.width = Math.round(w * k); c.height = Math.round(h * k); c.style.height = c.id === "overlay" || c.id === "map" ? "" : h + "px"; }
  const g = c.getContext("2d");
  g.setTransform(k, 0, 0, k, 0, 0);
  g.clearRect(0, 0, w, h);
  g.font = '11px "Segoe UI", "Malgun Gothic", sans-serif';
  return [g, w, h];
}
const at = (name) => D.signals[name][lower(D.t, cur)];
const textAt = (k, t = cur) => { const b = D.by[k]; return b && b.t[0] <= t ? b.v[lower(b.t, t)] : ""; };

function drawOverlay() {
  const [g, w, h] = fit($("overlay"));
  if (!F || !$("show-overlay").checked) return;
  // qcamera is 526 wide and 330 high: the overlay is computed in its pixels, in tenths
  const sx = w / 5260, sy = h / 3300, k = lower(F.t, cur), n = F.points;
  const base = k * F.lines * n * 2;
  const line = (j) => { const out = []; for (let i = 0; i < n; i++) { const p = base + (j * n + i) * 2; if (F.px[p] !== -32768) out.push([F.px[p] * sx, F.px[p + 1] * sy]); } return out; };
  const l = line(0), r = line(1), lat = at("lat") > 0;
  if (l.length > 1 && r.length > 1) {
    g.beginPath();
    [...l, ...r.reverse()].forEach(([x, y], i) => i ? g.lineTo(x, y) : g.moveTo(x, y));
    g.closePath();
    g.fillStyle = lat ? "rgba(10,172,35,.38)" : "rgba(190,190,190,.25)";
    g.fill();
  }
  for (let j = 0; j < 6; j++) {
    const p = F.prob[k * 6 + j] / 255;
    if (p < .2) continue;
    const q = line(j + 2);
    if (q.length < 2) continue;
    g.beginPath();
    q.forEach(([x, y], i) => i ? g.lineTo(x, y) : g.moveTo(x, y));
    g.strokeStyle = j < 4 ? `rgba(255,255,255,${p})` : `rgba(231,102,36,${p})`;
    g.lineWidth = 2;
    g.stroke();
  }
  if (F.lead[k * 3] !== -32768) {
    const x = F.lead[k * 3] * sx, y = F.lead[k * 3 + 1] * sy, s = clamp(F.lead[k * 3 + 2] * sx * .8, 7, 40);
    g.beginPath(); g.moveTo(x, y - s * .2); g.lineTo(x - s, y + s * .8); g.lineTo(x + s, y + s * .8); g.closePath();
    g.fillStyle = "rgba(251,179,21,.9)"; g.fill();
    g.font = "600 13px 'Segoe UI', sans-serif"; g.textAlign = "center"; g.lineWidth = 3; g.strokeStyle = "#000"; g.fillStyle = "#fff";
    const text = `${at("lead_d").toFixed(0)}m`;
    g.strokeText(text, x, y + s * .8 + 14); g.fillText(text, x, y + s * .8 + 14);
  }
}

const ATC = (s) => {
  if (!s || s === "none") return "없음";
  const side = /left/.test(s) ? "좌" : /right/.test(s) ? "우" : "";
  const kind = /^turn/.test(s) ? `${side}회전` : /fork/.test(s) ? `${side}측 갈림길` : /^atc/.test(s) ? `${side}측 차선으로` : /uturn|u-turn/.test(s) ? "유턴" : /straight/.test(s) ? "직진" : s;
  return kind + (/prepare/.test(s) ? " 준비" : "");
};
const SIGNAL = (x) => x > 0 ? (x === 1 ? "좌회전 켜짐" : "우회전 켜짐") : "꺼짐";
const TURN = { 1: "좌회전", 2: "우회전", 3: "왼쪽 갈림길", 4: "오른쪽 갈림길", 5: "로터리", 6: "요금소", 7: "유턴", 8: "도착" };

function drawHud() {
  const v = at("v") * 3.6, set = at("v_set"), cap = at("cap");
  $("hud-speed").firstElementChild.textContent = v.toFixed(0);
  $("hud-set").textContent = (set > 0 && set < 250 ? `설정 ${set.toFixed(0)}` : "") + (cap > 0 && cap < 200 ? `\n상한 ${cap.toFixed(0)}` : "");
  const lb = at("lb") > 0, rb = at("rb") > 0;
  $("hud-state").textContent = `조향 ${at("lat") > 0 ? "켜짐" : "꺼짐"}\n가감속 ${at("long") > 0 ? "켜짐" : "꺼짐"}\n핸들 ${Math.abs(at("wheel")) < 1 ? "가운데" : (at("wheel") > 0 ? "왼쪽 " : "오른쪽 ") + Math.abs(at("wheel")).toFixed(0) + "°"}` + (lb || rb ? `\n깜빡이 ${lb ? "◀" : ""}${rb ? "▶" : ""}` : "");
  $("hud-alert").textContent = textAt("alert");
  showPin();
  const info = at("info"), latch = at("latch"), target = at("atc_target"), acap = at("cap");
  const rows = [["안내", info > 0 ? `${TURN[info] || "안내 " + info} ${at("dist").toFixed(0)}m` : "없음"], ["단계", ATC(textAt("atc"))],
    ["속도", acap > 0 && acap < 200 ? `상한 ${acap.toFixed(0)}` + (target > 0 ? ` → 목표 ${target.toFixed(0)}km/h` : "km/h") : "제한 없음"],
    ["회전 신호", SIGNAL(latch)], ...(D.latchPc ? [["지금 코드", SIGNAL(D.latchPc[lower(D.t, cur)])]] : []), ...(D.latchMemory ? [["기억 켜면", SIGNAL(D.latchMemory[lower(D.t, cur)])]] : []), ["도로", textAt("road") || "-"], ["다음", textAt("tbt") || "-"]];
  $("atc-now").replaceChildren(...rows.flatMap(([a, b]) => [el("dt", {}, a), el("dd", { title: b }, b)]));
  $("clock").textContent = `${mmss(cur)} / ${mmss(D.end)}` + (D.start ? ` · ${wall(D.start, cur)}` : "");
}

const SPAN = 60;                        // [s] shown by the graphs, the cursor in the middle
// the same scene driven again with other code (problems.js): a line over the log's own
const redone = (name, title, dash = [7, 4]) => D.redo ? [[title, D.redo[name], C.s4, dash]] : [];
const graphs = {
  "g-speed": { legend: "lg-speed", unit: "km/h", digits: 0, min: 0, floor: 40, step: 20, lines: () => [...redone("kph", "다시 달린 속도"), ["속도", D.kph, C.s1], ["속도 상한", D.capKph, C.s2], ["앞차", D.leadKph, C.s3], ["상한 (지금 코드)", D.capPc, C.s2, [3, 4]]] },
  "g-steer": { legend: "lg-steer", unit: "m/s²", digits: 2, sym: 1, step: 1, lines: () => [...redone("side", "다시 달린 차"), ["실제", D.real, C.s1], ["계획", D.planOn, C.s2]] },
  "g-accel": { legend: "lg-accel", unit: "m/s²", digits: 2, sym: 2, step: 1, lines: () => [...redone("a", "다시 달린 차"), ...redone("cmd", "다시 달린 차의 명령", [2, 5]), ["실제", D.signals.a, C.s1], ["명령", D.cmd, C.s2]] },
};
const LEFT = 42;
const view = () => { const span = D.redo ? 24 : SPAN, a = clamp(cur - span / 2, 0, Math.max(0, D.end - span)); return [a, a + span]; };      // closer when two runs are compared
const xOf = (t, w) => { const [a, b] = view(); return LEFT + (t - a) / (b - a) * (w - LEFT - 6); };

function drawGraph(id) {
  const o = graphs[id], [g, w, h] = fit($(id)), [a, b] = view(), i0 = lower(D.t, a), i1 = Math.min(D.t.length - 1, lower(D.t, b) + 1), lines = o.lines();
  let lo = o.sym ? -o.sym : o.min, hi = o.sym || o.floor;
  for (const [, y] of lines) for (let i = i0; i <= i1; i++) if (y[i] !== null) { hi = Math.max(hi, y[i]); if (o.sym) lo = Math.min(lo, y[i]); }
  let step = o.step;
  while ((hi - lo) / step > 5) step *= 2;
  hi = Math.ceil(hi / step) * step; lo = Math.floor(lo / step) * step;
  const Y = (y) => 6 + (hi - y) / (hi - lo) * (h - 12);
  g.lineWidth = 1; g.textAlign = "right"; g.textBaseline = "middle";
  for (let y = lo; y <= hi + 1e-6; y += step) {
    g.strokeStyle = C.line; g.beginPath(); g.moveTo(LEFT, Math.round(Y(y)) + .5); g.lineTo(w - 6, Math.round(Y(y)) + .5); g.stroke();
    g.fillStyle = C["ink-2"]; g.fillText(String(Math.round(y * 100) / 100), LEFT - 6, Y(y));
  }
  g.lineWidth = 2; g.lineJoin = g.lineCap = "round";
  for (const [, y, color, dash] of [...lines].reverse()) {
    g.setLineDash(dash || []); g.strokeStyle = color; g.beginPath();
    let pen = false;
    for (let i = i0; i <= i1; i++) {
      if (y[i] === null || (i > i0 && D.t[i] - D.t[i - 1] > .5)) pen = false;
      if (y[i] === null) continue;
      const x = xOf(D.t[i], w);
      pen ? g.lineTo(x, Y(y[i])) : g.moveTo(x, Y(y[i]));
      pen = true;
    }
    g.stroke();
  }
  g.setLineDash([]);
  fault(g, w, h);
  cursor(g, w, h);
}
function fault(g, w, h) {
  if (!clip) return;
  const x = Math.max(LEFT, xOf(clip.from, w)), z = Math.min(w - 6, xOf(clip.to, w));
  if (z < LEFT || x > w - 6) return;
  g.globalAlpha = .16; g.fillStyle = C.critical; g.fillRect(x, 0, Math.max(3, z - x), h); g.globalAlpha = 1;
}
function cursor(g, w, h) {
  g.strokeStyle = C.ink; g.lineWidth = 1; g.beginPath(); g.moveTo(Math.round(xOf(cur, w)) + .5, 0); g.lineTo(Math.round(xOf(cur, w)) + .5, h); g.stroke();
}
const lanesNow = () => lanes.filter(([name]) => name === "기억 켜면" ? D.latchMemory : name === "위치 핀" ? brakes : true);        // only a drive that came to a known corner again
const lanes = [["조향", (i, s) => s.lat[i] > 0, "s1"], ["가감속", (i, s) => s.long[i] > 0, "s1"], ["회전 신호", (i, s) => s.latch[i] > 0, "s1"], ["지금 코드", (i) => D.latchPc && D.latchPc[i] > 0, "s3"], ["기억 켜면", (i) => D.latchMemory && D.latchMemory[i] > 0, "s4"], ["깜빡이", (i, s) => s.lb[i] > 0 || s.rb[i] > 0, "s2"],
  ["브레이크", (i, s) => s.brake[i] > 0, "s2"], ["위치 핀", (i) => brakes && brakes.pin[i] > 0, (i) => pinColor(i), (i) => PIN[brakes.pin[i]][0] + (brakes.car ? "" : " (지금 코드로 계산)")], ["가스", (i, s) => s.gas[i] > 0, "s2"], ["핸들 잡음", (i, s) => s.pressed[i] > 0, "s2"]];
function drawState() {
  const [g, w, h] = fit($("g-state")), [a, b] = view(), i0 = lower(D.t, a), i1 = lower(D.t, b), shown = lanesNow(), row = h / shown.length;
  g.textBaseline = "middle"; g.textAlign = "left";
  shown.forEach(([name, on, color], k) => {
    const y = k * row;
    g.fillStyle = C.raised; g.fillRect(LEFT + 12, y + row / 2 - 4, w - LEFT - 18, 8);
    const colorAt = (i) => typeof color === "function" ? color(i) : C[color];
    for (let i = i0; i <= i1;) {
      if (!on(i, D.signals)) { i++; continue; }
      let j = i;
      while (j < i1 && on(j + 1, D.signals) && colorAt(j + 1) === colorAt(i)) j++;
      g.fillStyle = colorAt(i);
      const x = Math.max(LEFT + 12, xOf(D.t[i], w)), z = xOf(D.t[j] + .1, w);
      g.fillRect(x, y + row / 2 - 4, Math.max(2, Math.min(z, w - 6) - x), 8);
      i = j + 1;
    }
    g.fillStyle = C.surface; g.fillRect(0, y, LEFT + 12, row);
    g.fillStyle = C["ink-2"]; g.fillText(name, 0, y + row / 2);
  });
  fault(g, w, h);
  cursor(g, w, h);
}
function drawScrub() {
  const [g, w, h] = fit($("scrub")), X = (t) => 6 + t / D.end * (w - 12), n = Math.floor(w), step = Math.max(1, Math.floor(D.t.length / n)), top = Math.max(60, ...D.kph.filter((_, i) => i % 10 === 0));
  g.beginPath(); g.moveTo(X(0), h);
  for (let i = 0; i < D.t.length; i += step) g.lineTo(X(D.t[i]), h - D.kph[i] / top * (h - 16));
  g.lineTo(X(D.end), h); g.closePath(); g.fillStyle = "#2b3f55"; g.fill();
  if (clip) { g.globalAlpha = .55; g.fillStyle = C.critical; g.fillRect(X(clip.from) - 1, 0, Math.max(4, X(clip.to) - X(clip.from)), h); g.globalAlpha = 1; }
  if (R && R.scenes) for (const s of R.scenes) { const x = X(s.t - D.t0); g.fillStyle = C.critical; g.beginPath(); g.moveTo(x - 5, 2); g.lineTo(x + 5, 2); g.lineTo(x, 11); g.fill(); }
  if (R && R.turns) { g.textAlign = "center"; g.textBaseline = "top"; g.fillStyle = C.ink; for (const q of R.turns) g.fillText(q.side === "left" ? "↰" : "↱", X(q.t - D.t0), 12); }
  g.fillStyle = C.ink; g.fillRect(X(cur) - 1, 0, 2, h);
}
function draw() {
  if (!D) return;
  drawn = cur;
  drawOverlay(); drawHud(); drawScrub(); drawState(); drawMap();
  Object.keys(graphs).forEach(drawGraph);
}

// *** tooltips ***
function showTip(rows, x, y) {
  const tip = $("tip");
  tip.replaceChildren(...rows.map(([color, value, name]) => {
    const key = el("i");
    if (color) key.style.background = color;
    return el("div", {}, ...(color ? [key] : []), el("b", {}, value), el("span", {}, name));
  }));
  tip.hidden = false;
  tip.style.left = clamp(x + 14, 0, innerWidth - tip.offsetWidth - 6) + "px";
  tip.style.top = clamp(y + 14, 0, innerHeight - tip.offsetHeight - 6) + "px";
}
const hideTip = () => { $("tip").hidden = true; };
function tipOn(e, rows) {
  e.addEventListener("pointermove", (p) => showTip(rows(), p.clientX, p.clientY));
  e.addEventListener("focus", () => { const b = e.getBoundingClientRect(); showTip(rows(), b.left, b.bottom); });
  e.addEventListener("pointerleave", hideTip);
  e.addEventListener("blur", hideTip);
}
const timeAt = (c, p) => { const b = c.getBoundingClientRect(), [a, z] = view(); return clamp(a + (p.clientX - b.left - LEFT) / (b.width - LEFT - 6) * (z - a), a, z); };
for (const id of [...Object.keys(graphs), "g-state"]) {
  const c = $(id), o = graphs[id];
  c.addEventListener("pointermove", (p) => {
    if (!D) return;
    draw();
    const t = timeAt(c, p), i = lower(D.t, t), g = c.getContext("2d"), x = xOf(D.t[i], c.clientWidth);
    g.strokeStyle = C["ink-2"]; g.lineWidth = 1; g.beginPath(); g.moveTo(x, 0); g.lineTo(x, c.clientHeight); g.stroke();
    const rows = o ? o.lines().map(([n, y, color]) => [color, y[i] === null ? "-" : `${y[i].toFixed(o.digits)} ${o.unit}`, n]) : lanesNow().filter(([, on]) => on(i, D.signals)).map(([n, , color, text]) => [typeof color === "function" ? color(i) : C[color], n, text ? text(i) : "켜짐"]);
    showTip([[null, mmss(D.t[i]), ""], ...rows], p.clientX, p.clientY);
  });
  c.addEventListener("pointerleave", () => { hideTip(); draw(); });
  c.addEventListener("click", (p) => D && seek(timeAt(c, p)));
  if (o) $(o.legend).append(...[["s1"], ["s2"], ["s3"]].slice(0, id === "g-speed" ? 3 : 2).flatMap(([k], j) => { const key = el("i"); key.style.background = C[k]; return [key, { "g-speed": ["속도", "속도 상한", "앞차"], "g-steer": ["실제", "계획"], "g-accel": ["실제", "명령"] }[id][j]]; }));
}
const scrubTo = (p) => { const b = $("scrub").getBoundingClientRect(); seek((p.clientX - b.left - 6) / (b.width - 12) * D.end); };
$("scrub").addEventListener("pointerdown", (p) => { if (D) { $("scrub").setPointerCapture(p.pointerId); scrubTo(p); } });
$("scrub").addEventListener("pointermove", (p) => { if (D && p.buttons & 1) scrubTo(p); });

// *** trend ***
function showTrend() {
  const rows = app.drives.filter((r) => r.total !== null && r.start).sort((a, b) => a.start - b.start);
  const mine = rows.filter((r) => own[r.route] !== undefined);
  $("trend-note").textContent = "점 하나가 주행 하나입니다. 10점 넘게 차이 날 때만 달라졌다고 볼 수 있습니다." +
    (mine.length ? ` 내가 느낀 점수와의 차이는 평균 ${(mine.reduce((s, r) => s + Math.abs(own[r.route] - r.total), 0) / mine.length).toFixed(0)}점입니다 (${mine.length}개).` : "");
  $("trend").showModal();
  const c = $("trend-chart"), [g, w, h] = fit(c), X = (i) => 40 + (i + .5) / rows.length * (w - 52), lo = Math.min(40, ...rows.map((r) => Math.floor(r.total / 10) * 10)), Y = (y) => 10 + (100 - y) / (100 - lo) * (h - 36);
  g.textBaseline = "middle"; g.textAlign = "right"; g.lineWidth = 1;
  for (let y = lo; y <= 100; y += 10) {
    g.strokeStyle = C.line; g.beginPath(); g.moveTo(40, Math.round(Y(y)) + .5); g.lineTo(w - 12, Math.round(Y(y)) + .5); g.stroke();
    g.fillStyle = C["ink-2"]; g.fillText(y, 34, Y(y));
  }
  g.strokeStyle = C["ink-2"]; g.lineWidth = 1.5; g.setLineDash([6, 4]); g.beginPath(); g.moveTo(40, Y(70)); g.lineTo(w - 12, Y(70)); g.stroke(); g.setLineDash([]);
  g.textAlign = "right"; g.fillStyle = C["ink-2"]; g.fillText("평소 70", w - 14, Y(70) - 9);
  let day = "", lastX = -99;
  rows.forEach((r, i) => {
    const d = r.label.slice(5, 10);
    if (d !== day && X(i) - lastX > 40) { g.textAlign = "center"; g.fillStyle = C["ink-2"]; g.fillText(d, X(i), h - 9); lastX = X(i); }
    day = d;
    if (r.margin !== null) { g.strokeStyle = "#1757ac"; g.lineWidth = 2; g.beginPath(); g.moveTo(X(i), Y(Math.min(100, r.total + r.margin))); g.lineTo(X(i), Y(Math.max(lo, r.total - r.margin))); g.stroke(); }
    g.fillStyle = C.s1; g.strokeStyle = C.surface; g.lineWidth = 2; g.beginPath(); g.arc(X(i), Y(r.total), 5, 0, 7); g.fill(); g.stroke();
  });
  const nearest = (p) => clamp(Math.floor((p.clientX - c.getBoundingClientRect().left - 40) / (w - 52) * rows.length), 0, rows.length - 1);
  c.onpointermove = (p) => { const r = rows[nearest(p)]; if (r) showTip([[null, `${r.total.toFixed(0)}점`, r.margin === null ? "" : `±${r.margin.toFixed(0)}`], [null, r.label, `${r.km}km`]], p.clientX, p.clientY); };
  c.onpointerleave = hideTip;
  c.onclick = (p) => { hideTip(); $("trend").close(); openDrive(rows[nearest(p)].route); };
  const head = ["주행", "거리", "종합", ...Object.values(app.parts).map((p) => p.name), "내 점수"];
  $("trend-table").replaceChildren(el("table", {}, el("thead", {}, el("tr", {}, ...head.map((x) => el("th", {}, x)))),
    el("tbody", {}, ...[...rows].reverse().map((r) => el("tr", {}, ...[r.label, `${r.km.toFixed(1)}km`, r.total.toFixed(0), ...Object.keys(app.parts).map((k) => r.parts[k] ? r.parts[k].points.toFixed(0) : "-"), String(own[r.route] ?? "-")].map((x) => el("td", {}, x)))))));
}

// *** controls ***
const jump = (dir) => {
  if (!D || !R || !R.turns || !R.turns.length) return;
  const starts = R.turns.map((q) => q.t - D.t0 - 15), t = dir > 0 ? starts.find((s) => s > cur + 1) : [...starts].reverse().find((s) => s < cur - 3);
  if (t !== undefined) seek(t, playing);
};
$("play").onclick = toggle;
$("back").onclick = () => hop(-5);
$("fwd").onclick = () => hop(5);
$("clip-again").onclick = (e) => { e.target.blur(); if (clip) seek(clip.a, true); };
$("clip-off").onclick = (e) => { e.target.blur(); leaveClip(); draw(); };
$("clip-back").onclick = () => showView(returnTo);
$("prev-turn").onclick = () => jump(-1);
$("next-turn").onclick = () => jump(1);
$("rate").onchange = (e) => { rate = +e.target.value; front.playbackRate = rate; e.target.blur(); };
$("show-overlay").onchange = () => D && draw();
$("refresh").onclick = () => { fetch("/api/refresh", { method: "POST" }); $("refresh").disabled = true; };
$("trend-open").onclick = showTrend;
$("trend-close").onclick = () => $("trend").close();
for (const k of ["scenes", "turns", "metrics"]) $("tab-" + k).onclick = () => { tab = k; showList(); };
$("own-score").onchange = async (e) => {
  if (!D) return;
  const x = e.target.value === "" ? null : clamp(Math.round(+e.target.value), 0, 100);
  const r = await fetch(`/api/own/${D.route}`, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ score: x }) });
  if (r.ok) { own = await r.json(); e.target.value = x ?? ""; }
};
$("fuel-price").onchange = (e) => {
  const x = clamp(Math.round(+e.target.value), 0, 9999);
  x ? localStorage.setItem("fuel-price", x) : localStorage.removeItem("fuel-price");
  showTrip();
};
addEventListener("keydown", (e) => {
  if (/INPUT|SELECT|TEXTAREA/.test(e.target.tagName) || !$("problems").hidden || !$("analysis").hidden || $("trend").open || $("check").open || $("sync").open || $("history").open || $("dpf").open) return;
  const keys = { " ": toggle, ArrowLeft: () => hop(e.shiftKey ? -.05 : -5), ArrowRight: () => hop(e.shiftKey ? .06 : 5), "[": () => jump(-1), "]": () => jump(1) };
  if (keys[e.key]) { e.preventDefault(); keys[e.key](); }
});
addEventListener("resize", () => D && draw());

async function begin() {
  own = await (await get("/api/own")).json().catch(() => ({}));
  requestAnimationFrame(tick);
  watchWork();
}
