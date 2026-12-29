"use strict";
// The map under the driven path. Drawn here from the map file on this PC: no position is sent anywhere.
const M = { tiles: new Map(), x: 127, y: 37.5, scale: 1, follow: true, all: true, places: [], have: true, big: false };
const UNIT = 1e-5, SIDE = [.25, .05];
const MAP = { ground: "#1b1c1e", water: "#17344c", green: "#1d2b20", rail: "#55505f", river: "#1f4766", label: "#b9b9b9", halo: "#141414",
  road: ["#8a6a35", "#77663f", "#6a6146", "#55575a", "#484a4d", "#3a3c3f", "#2f3133"], width: [5, 4.4, 4, 3.2, 2.6, 1.7, 1] };

const kx = () => Math.cos(M.y * Math.PI / 180);
const toScreen = (lon, lat, w, h) => [w / 2 + (lon - M.x) * kx() * M.scale, h / 2 - (lat - M.y) * M.scale];     // scale: pixels per degree of latitude
const toGround = (x, y, w, h) => [M.x + (x - w / 2) / M.scale / kx(), M.y - (y - h / 2) / M.scale];

function mapTile(level, i, j) {
  const key = `${level}/${i}/${j}`;
  let t = M.tiles.get(key);
  if (!t) {
    M.tiles.set(key, t = { data: null });
    fetch("/api/map/" + key).then((r) => { if (r.status === 404) { M.have = false; return {}; } return r.json(); })
      .then((d) => { t.data = d; drawMapSoon(); }).catch(() => M.tiles.delete(key));
    if (M.tiles.size > 260) M.tiles.delete(M.tiles.keys().next().value);
  }
  return t.data;
}
let mapQueued = false;
function drawMapSoon() { if (!mapQueued) { mapQueued = true; requestAnimationFrame(() => { mapQueued = false; if (D) drawMap(); }); } }

function mapOpen() {                   // a new drive: the whole path
  M.places = [];
  M.all = true;
  $("places").replaceChildren();
  $("place-now").textContent = "";
  const route = D.route;
  get(`/api/places/${route}`).then((r) => r.json()).then((p) => { if (D && D.route === route) { M.places = p.list; showPlaces(); drawMap(); } }).catch(() => {});
}
function mapFit(w, h) {
  let a = 90, b = -90, c = 180, d = -180;
  for (const [, y, x] of D.gps) { a = Math.min(a, y); b = Math.max(b, y); c = Math.min(c, x); d = Math.max(d, x); }
  M.x = (c + d) / 2; M.y = (a + b) / 2;
  M.scale = Math.min((w - 44) / Math.max((d - c) * kx(), 2e-3), (h - 44) / Math.max(b - a, 2e-3));
}

function drawMap() {
  const [g, w, h] = fit($("map")), p = D.gps;
  g.fillStyle = MAP.ground; g.fillRect(0, 0, w, h);
  if (p.length < 2) { g.fillStyle = C["ink-2"]; g.fillText("GPS 기록이 없습니다.", 8, 18); return; }
  const time = D.gpsTime ??= p.map((q) => q[0]), here = p[lower(time, cur)];
  if (M.all) mapFit(w, h);
  else if (M.follow) { M.x = here[2]; M.y = here[1]; }
  const metres = 111320 / M.scale;                 // per pixel
  const level = metres > 14 ? 0 : 1, side = SIDE[level];
  const [x0, y1] = toGround(0, 0, w, h), [x1, y0] = toGround(w, h, w, h), tiles = [];
  for (let i = Math.floor(x0 / side); i <= Math.floor(x1 / side); i++) for (let j = Math.floor(y0 / side); j <= Math.floor(y1 / side); j++) {
    const d = mapTile(level, i, j);
    if (d) tiles.push([d, i * side, j * side]);
  }
  const kk = kx() * M.scale * UNIT, ky = M.scale * UNIT;
  const trace = (flat, ox, oy) => { for (let k = 0; k < flat.length; k += 2) { const x = ox + flat[k] * kk, y = oy - flat[k + 1] * ky; k ? g.lineTo(x, y) : g.moveTo(x, y); } };
  const at0 = ([, lon, lat]) => toScreen(lon, lat, w, h);
  g.lineJoin = g.lineCap = "round";
  for (const kind of [1, 0]) {                     // green, then water
    g.fillStyle = kind ? MAP.green : MAP.water;
    for (const t of tiles) for (const a of t[0].area || []) if (a[0] === kind) { g.beginPath(); for (const ring of a[1]) trace(ring, ...at0(t)); g.fill("evenodd"); }
  }
  for (const t of tiles) for (const l of t[0].line || []) { g.strokeStyle = l[0] ? MAP.river : MAP.rail; g.lineWidth = l[0] ? 1.6 : 1; g.beginPath(); trace(l[1], ...at0(t)); g.stroke(); }
  const wide = level ? clamp(2.4 / metres, .55, 2.6) : .5, least = metres > 7 ? 5 : metres > 4 ? 6 : 7;
  for (let c = 6; c >= 0; c--) {
    if (c >= least) continue;
    g.strokeStyle = MAP.road[c]; g.lineWidth = Math.max(.7, MAP.width[c] * wide); g.beginPath();
    for (const t of tiles) for (const r of t[0].road || []) if (r[0] === c) trace(r[2], ...at0(t));
    g.stroke();
  }

  // the path: driven so far, and still to come
  const P = (q) => toScreen(q[2], q[1], w, h);
  const path = (from, to, color, width) => {
    g.strokeStyle = color; g.lineWidth = width; g.beginPath();
    for (let i = from; i <= to; i++) { const [x, y] = P(p[i]); i > from && p[i][0] - p[i - 1][0] < 20 ? g.lineTo(x, y) : g.moveTo(x, y); }
    g.stroke();
  };
  const now = lower(time, cur);
  path(0, p.length - 1, "#0d0d0d", 6);
  path(now, p.length - 1, "#8d8d8d", 3);
  path(0, now, C.s1, 4);

  // names: road names along the path first, then places
  const taken = [];
  const label = (text, x, y, size, color, bold) => {
    g.font = `${bold ? "600 " : ""}${size}px "Segoe UI", "Malgun Gothic", sans-serif`;
    const wide2 = g.measureText(text).width / 2 + 3, box = [x - wide2, y - size / 2 - 2, x + wide2, y + size / 2 + 2];
    if (box[0] < 0 || box[2] > w || box[1] < 0 || box[3] > h || taken.some((b) => b[0] < box[2] && b[2] > box[0] && b[1] < box[3] && b[3] > box[1])) return false;
    taken.push(box);
    g.textAlign = "center"; g.textBaseline = "middle"; g.lineWidth = 3; g.strokeStyle = MAP.halo; g.strokeText(text, x, y); g.fillStyle = color; g.fillText(text, x, y);
    return true;
  };
  const clock = (t) => D.start ? wall(D.start, t, false) : mmss(t);
  const marks = [[p[0], `출발 ${clock(p[0][0])}`], [p[p.length - 1], `도착 ${clock(p[p.length - 1][0])}`]];
  const turns = ((R && R.turns) || []).map((q) => [...P(p[lower(time, q.t - D.t0)]), q]), [cx, cy] = P(here);
  for (const [x, y] of [...turns, ...marks.map(([q]) => P(q)), [cx, cy]]) taken.push([x - 7, y - 7, x + 7, y + 7]);
  taken.push(...tapBoxes(w, h));
  for (const [q, text] of marks) {
    const [x, y] = P(q);
    g.fillStyle = C.ink; g.strokeStyle = MAP.halo; g.lineWidth = 2; g.beginPath(); g.arc(x, y, 5, 0, 7); g.fill(); g.stroke();
    [[0, 16], [0, -16], [46, 0], [-46, 0], [0, 34], [0, -34]].some(([dx, dy]) => label(text, x + dx, y + dy, 12, C.ink, true));
  }
  for (const [x, y, q] of turns) {
    const t = q.t - D.t0;
    g.fillStyle = C.s2; g.strokeStyle = MAP.halo; g.lineWidth = 2; g.beginPath(); g.arc(x, y, 5, 0, 7); g.fill(); g.stroke();
    if (M.big || metres < 8) [[0, -14], [0, 14], [26, 0], [-26, 0]].some(([dx, dy]) => label(`${q.side === "left" ? "↰" : "↱"} ${clock(t)}`, x + dx, y + dy, 11, C.ink));
  }
  for (const c of memory ? memory.corners : []) if (c.n > 1) {     // where the car began to turn: known well enough or not yet
    const [x, y] = toScreen(c.lo, c.la, w, h);
    if (x < 0 || y < 0 || x > w || y > h) continue;
    const here = turns.some(([a, b, q]) => q.side === c.side && Math.hypot(a - x, b - y) * metres < 35);        // turned there on this drive
    g.fillStyle = c.ready ? "#007d65" : "#6f6f6f"; g.strokeStyle = here ? C.s2 : MAP.halo; g.lineWidth = here ? 4 : 2;
    g.beginPath(); g.moveTo(x, y - 9); g.lineTo(x + 9, y); g.lineTo(x, y + 9); g.lineTo(x - 9, y); g.closePath(); g.stroke(); g.fill();
    const s = c.side === "left" ? -1 : 1;           // an arrow up and to the side it turns
    g.strokeStyle = g.fillStyle = "#fff"; g.lineWidth = 1.5;
    g.beginPath(); g.moveTo(x - 2 * s, y + 4); g.lineTo(x - 2 * s, y - 1); g.lineTo(x + 2 * s, y - 1); g.stroke();
    g.beginPath(); g.moveTo(x + 5 * s, y - 1); g.lineTo(x + 1.5 * s, y - 4); g.lineTo(x + 1.5 * s, y + 2); g.closePath(); g.fill();
    if (metres < 4) [[0, 18], [0, -18], [44, 0], [-44, 0]].some(([dx, dy]) => label(`${SIDES[c.side]} ${c.n}번${c.ready ? "" : ", 안 맞음"}`, x + dx, y + dy, 11, C.ink));
  }
  drawBrakes(g, w, h, metres);
  drawTaps(g, w, h, label, clock);
  const size = [15, 13.5, 12.5, 12, 11, 11], deepest = metres > 60 ? 1 : metres > 14 ? 2 : metres > 6 ? 3 : 5;
  const names = tiles.flatMap(([d, lon, lat]) => (d.place || []).map(([kind, name, [x, y]]) => [kind, name, ...toScreen(lon + x * UNIT, lat + y * UNIT, w, h)]));
  for (const [kind, name, x, y] of names.sort((a, b) => a[0] - b[0])) if (kind <= deepest) label(name, x, y, size[kind], kind === 5 ? "#8fb8e8" : MAP.label, kind <= 1);
  if (level) {
    const done = {};
    for (const [d, lon, lat] of tiles) for (const [c, name, flat] of d.road || []) {
      if (!name || c > (metres < 2 ? 5 : metres < 6 ? 4 : 2)) continue;
      const k = (flat.length >> 2) << 1, [x, y] = toScreen(lon + flat[k] * UNIT, lat + flat[k + 1] * UNIT, w, h);
      if ((done[name] ??= []).some(([a, b]) => Math.hypot(a - x, b - y) < 260)) continue;
      if (label(name, x, y, 10.5, "#cfc6b0")) done[name].push([x, y]);
    }
  }
  // the car, pointing where it goes
  const k = Math.min(now + 1, p.length - 1);
  let back = now;
  while (back > 0 && Math.hypot(...P(p[k]).map((v, i) => v - P(p[back])[i])) * metres < 8) back--;
  const [ax, ay] = P(p[back]), [bx, by] = P(p[k]), turn = Math.atan2(bx - ax, ay - by);
  g.save(); g.translate(cx, cy); g.rotate(turn); g.beginPath(); g.moveTo(0, -11); g.lineTo(8, 8); g.lineTo(0, 4); g.lineTo(-8, 8); g.closePath();
  g.fillStyle = C.s1; g.strokeStyle = "#fff"; g.lineWidth = 2; g.stroke(); g.fill(); g.restore();

  // scale and source
  let bar = 100000;
  for (const m of [50000, 20000, 10000, 5000, 2000, 1000, 500, 200, 100, 50, 20]) if (m / metres < 80) { bar = m; break; }
  g.font = '10px "Segoe UI", "Malgun Gothic", sans-serif'; g.textAlign = "left"; g.textBaseline = "alphabetic"; g.strokeStyle = C.ink; g.lineWidth = 1.5;
  g.beginPath(); g.moveTo(8, h - 12); g.lineTo(8, h - 7); g.lineTo(8 + bar / metres, h - 7); g.lineTo(8 + bar / metres, h - 12); g.stroke();
  g.fillStyle = C.ink; g.fillText(bar >= 1000 ? `${bar / 1000}km` : `${bar}m`, 12, h - 12);
  g.fillStyle = C["ink-2"]; g.textAlign = "right"; g.fillText(M.have ? "© OpenStreetMap" : "지도 파일이 없어 길만 표시합니다", w - 6, h - 6);
  showPlaceNow(here);
}

// *** places passed ***
const placeAt = (t) => { let k = -1; M.places.forEach((q, i) => { if (q.t <= t + .5) k = i; }); return k; };
const placeName = (q) => q ? [q.district, q.road].filter(Boolean).join(" · ") : "";
let placeShown = -2;
function showPlaceNow(here) {
  const k = placeAt(cur);
  $("place-now").textContent = `${k >= 0 ? placeName(M.places[k]) + "\n" : ""}위도 ${here[1].toFixed(5)}, 경도 ${here[2].toFixed(5)}`;
  if (k === placeShown) return;
  placeShown = k;
  [...$("places").children].forEach((e, i) => { e.setAttribute("aria-current", i === k); if (i === k) $("places").scrollTop = e.offsetTop - $("places").offsetTop - 40; });
}
function showPlaces() {
  placeShown = -2;
  $("places").replaceChildren(...M.places.map((q) => el("button", { class: "item", onclick: () => seek(q.t, playing) },
    el("span", {}, D.start ? wall(D.start, q.t, false) : mmss(q.t)),
    el("span", {}, q.road || "이름 없는 길", el("small", {}, q.district)), el("span", {}, q.km < 1 ? `${Math.round(q.km * 100) * 10}m` : `${q.km.toFixed(1)}km`))));
}

// *** moving the map ***
function zoomMap(by, x, y) {
  const c = $("map"), w = c.clientWidth, h = c.clientHeight, [lon, lat] = toGround(x ?? w / 2, y ?? h / 2, w, h);
  const keep = M.follow && !M.all && x === undefined;
  M.all = false;
  if (x !== undefined) M.follow = false;
  M.scale = clamp(M.scale * by, 900, 9e5);
  if (!keep && x !== undefined) { const [a, b] = toGround(x, y, w, h); M.x += lon - a; M.y += lat - b; }
  drawMap(); showMapState();
}
function showMapState() { $("map-all").setAttribute("aria-pressed", M.all); $("map-follow").setAttribute("aria-pressed", M.follow && !M.all); }
(() => {
  const c = $("map");
  let from = null;
  const spot = (e) => { const b = c.getBoundingClientRect(); return [e.clientX - b.left, e.clientY - b.top]; };
  const nearest = (e) => {
    const [x, y] = spot(e), w = c.clientWidth, h = c.clientHeight;
    let best = [15, -1];
    D.gps.forEach((q, i) => { const [a, b] = toScreen(q[2], q[1], w, h), far = Math.hypot(a - x, b - y); if (far < best[0]) best = [far, i]; });
    return best[1];
  };
  // the mark under the pointer: a remembered corner, or a turn of this drive
  const markAt = (e) => {
    const [x, y] = spot(e), w = c.clientWidth, h = c.clientHeight;
    const close = (list, place, reach) => list.map((q) => { const [a, b] = toScreen(...place(q), w, h); return [Math.hypot(a - x, b - y), q]; }).filter(([far]) => far < reach).sort((a, b) => a[0] - b[0])[0];
    const corner = close(memory ? memory.corners.filter((q) => q.n > 1) : [], (q) => [q.lo, q.la], 10);
    const turn = close((R && R.turns) || [], (q) => { const p = D.gps[lower(D.gpsTime, q.t - D.t0)]; return [p[2], p[1]]; }, 8);
    return corner && !(turn && turn[0] < corner[0]) ? { corner: corner[1] } : turn ? { turn: turn[1] } : null;
  };
  c.addEventListener("wheel", (e) => { if (!D || D.gps.length < 2) return; e.preventDefault(); zoomMap(e.deltaY < 0 ? 1.35 : 1 / 1.35, ...spot(e)); }, { passive: false });
  c.addEventListener("pointerdown", (e) => { from = [...spot(e), M.x, M.y, false]; c.setPointerCapture(e.pointerId); });
  c.addEventListener("pointermove", (e) => {
    if (!D || D.gps.length < 2) return;
    if (from && e.buttons & 1) {
      const [x, y] = spot(e);
      if (!from[4] && Math.hypot(x - from[0], y - from[1]) < 4) return;
      from[4] = true; M.all = M.follow = false; hideTip();
      M.x = from[2] - (x - from[0]) / M.scale / kx(); M.y = from[3] + (y - from[1]) / M.scale;
      drawMap(); showMapState();
      return;
    }
    const tap = tapAt(...spot(e), c.clientWidth, c.clientHeight);
    if (tap) {
      c.style.cursor = "pointer";
      return showTip(tapTip(tap), e.clientX, e.clientY);
    }
    const mark = markAt(e), brake = !mark && brakeAt(...spot(e), c.clientWidth, c.clientHeight);
    if (brake) {
      c.style.cursor = "pointer";
      return showTip(brakeTip(brake), e.clientX, e.clientY);
    }
    if (mark) {
      c.style.cursor = "pointer";
      return showTip(mark.corner ? cornerTip(mark.corner) : [[C.s2, "이 주행의 회전", `${SIDES[mark.turn.side]} ${mark.turn.angle}°`], [null, D.start ? wall(D.start, mark.turn.t - D.t0) : mmss(mark.turn.t - D.t0), "누르면 이 시점으로 이동"]], e.clientX, e.clientY);
    }
    const i = nearest(e);
    c.style.cursor = i >= 0 ? "pointer" : "grab";
    if (i < 0) return hideTip();
    const t = D.gps[i][0], q = M.places[placeAt(t)], rows = [[null, D.start ? wall(D.start, t) : mmss(t), `${D.kph[lower(D.t, t)].toFixed(0)}km/h`]];
    if (q) rows.push([null, q.road || "이름 없는 길", q.district]);
    rows.push([null, `${D.gps[i][1].toFixed(5)}, ${D.gps[i][2].toFixed(5)}`, "위도, 경도"]);
    showTip(rows, e.clientX, e.clientY);
  });
  c.addEventListener("pointerup", (e) => { const moved = from && from[4]; from = null; if (!D || moved || D.gps.length < 2) return; const mark = markAt(e), tap = tapAt(...spot(e), c.clientWidth, c.clientHeight);
    if (tap) { hideTip(); return openTap(tap); }
    if (mark && mark.corner) { hideTip(); return openCorner(mark.corner); }
    if (mark) return seek(mark.turn.t - D.t0, playing);
    const brake = brakeAt(...spot(e), c.clientWidth, c.clientHeight);
    if (brake && brake[2] === 1) return seek(brake[1].t - 2, playing);
    const i = nearest(e); if (i >= 0) seek(D.gps[i][0], playing); });
  c.addEventListener("pointerleave", hideTip);
  new ResizeObserver(drawMapSoon).observe(c);
  $("map-in").onclick = () => zoomMap(1.6);
  $("map-out").onclick = () => zoomMap(1 / 1.6);
  $("map-all").onclick = () => { M.all = true; if (D) drawMap(); showMapState(); };
  $("map-follow").onclick = () => { if (M.all) M.scale = Math.max(M.scale, 6e4); M.all = false; M.follow = true; if (D) drawMap(); showMapState(); };
  $("map-big").onclick = () => { M.big = !M.big; document.body.classList.toggle("map-big", M.big); $(M.big ? "beside" : "info").append($("places-box")); $("map-big").textContent = M.big ? "작게" : "크게"; if (D) draw(); };
  showMapState();
})();
