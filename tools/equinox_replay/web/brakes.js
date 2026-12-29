"use strict";
// The remembered braking places (brake_places.py): the brakes this drive saved, the places all drives add up to, and the pin of the car's 페달 상태 tile.
let brakes = null, brakePlaces = [], brakesOn = true;        // of the open drive, of all, and whether the map shows them
const PIN = { 1: ["위치 저장", "#ffb90f"], 2: ["기억한 곳 접근", "#c8c8c8"], 3: ["기억으로 감속 중", "#3cd2f0"] };
// drawPlacePin in equinox_hud.cc, in a box of 24
const PIN_SOLID = "M12 1a8.5 8.5 0 0 0-8.5 8.5C3.500 15.500 12 23.300 12 23.300S20.500 15.500 20.500 9.500A8.500 8.500 0 0 0 12 1Z";
const PIN_LINE = "M12 2.500a6.800 6.800 0 0 0-6.800 6.800C5.200 14.300 12 21.300 12 21.300S18.800 14.300 18.800 9.300A6.800 6.800 0 0 0 12 2.500Z";
const PIN_IN = { 1: "M12 5.700V13.300M8.200 9.500H15.800", 3: "M12 5.700V13.300M8.600 10.100L12 13.500L15.400 10.100" };
const pinPaths = Object.fromEntries(Object.entries({ solid: PIN_SOLID, line: PIN_LINE, ...PIN_IN }).map(([k, d]) => [k, new Path2D(d)]));

async function loadBrakes(route) {
  let got = null;
  try { got = await (await get(`/api/brakes/${route}`)).json(); } catch { /* not worked out yet */ }
  if (!D || D.route !== route) return;
  brakePlaces = got ? got.places : [];
  brakes = got && got.drive && { car: got.drive.car, brakes: got.drive.brakes.map(([t, la, lo]) => ({ t: t - D.t0, la, lo })) };
  if (brakes) {
    const pin = new Uint8Array(D.t.length);
    for (const [a, b, state] of got.drive.pins) for (let i = lower(D.t, a - D.t0); i < pin.length && D.t[i] < b - D.t0; i++) if (D.t[i] >= a - D.t0 - .1) pin[i] = state;
    brakes.pins = got.drive.pins.map(([a, b, state]) => [a - D.t0, b - D.t0, state]);
    brakes.pin = pin;
  }
  $("map-key-brakes").hidden = !brakes && !brakePlaces.length;
  draw();
}

// the pin with its point at x, y, size high
function drawPin(g, x, y, size, state) {
  const k = size / 24, color = PIN[state][1];
  g.save(); g.translate(x - 12 * k, y - 23 * k); g.scale(k, k); g.lineJoin = "miter"; g.lineCap = "butt";
  if (state === 2) {
    g.strokeStyle = MAP.halo; g.lineWidth = 5.5; g.stroke(pinPaths.line); g.fillStyle = "#000"; g.fill(pinPaths.line);
    g.strokeStyle = g.fillStyle = color; g.lineWidth = 2.6; g.stroke(pinPaths.line); g.beginPath(); g.arc(12, 9.3, 2.2, 0, 7); g.fill();
  } else {
    g.strokeStyle = MAP.halo; g.lineWidth = 3; g.stroke(pinPaths.solid); g.fillStyle = color; g.fill(pinPaths.solid);
    g.strokeStyle = "#000"; g.lineWidth = 2.1; g.stroke(pinPaths[state]);
  }
  g.restore();
}

// *** on the map: small dots from afar, pins from near ***
const brakesNear = (metres) => M.big ? metres < 14 : metres < 6;
function drawBrakes(g, w, h, metres) {
  if (!brakesOn) return;
  const near = brakesNear(metres), spots = [...brakePlaces.map((q) => [q, 2]), ...(brakes ? brakes.brakes.map((q) => [q, 1]) : [])];
  for (const [q, state] of spots) {
    const [x, y] = toScreen(q.lo, q.la, w, h);
    if (x < -12 || y < -4 || x > w + 12 || y > h + 26) continue;
    if (near) drawPin(g, x, y, state === 1 ? 24 : 21, state);
    else { g.beginPath(); g.arc(x, y, state === 1 ? 3 : 2.2, 0, 7); g.fillStyle = PIN[state][1]; g.strokeStyle = MAP.halo; g.lineWidth = 1.5; g.stroke(); g.fill(); }
  }
}
// what the pointer is on: [pixels away, brake or place, state]
function brakeAt(x, y, w, h) {
  if (!brakesOn) return null;
  const up = brakesNear(111320 / M.scale) ? 13 : 0;     // the middle of a pin
  const all = [...(brakes ? brakes.brakes.map((q) => [q, 1]) : []), ...brakePlaces.map((q) => [q, 2])];
  return all.map(([q, state]) => { const [a, b] = toScreen(q.lo, q.la, w, h); return [Math.hypot(a - x, b - up - y), q, state]; }).filter(([far]) => far < 10).sort((a, b) => a[0] - b[0])[0] || null;
}
const brakeTip = ([, q, state]) => state === 1
  ? [[PIN[1][1], "저장된 브레이크 위치", D.start ? wall(D.start, q.t) : mmss(q.t)], [null, `${D.kph[lower(D.t, q.t)].toFixed(0)}km/h`, "밟기 시작한 속도"], [null, "누르면 2초 전부터 보기", ""]]
  : [[PIN[2][1], "자주 브레이크 밟는 곳", `${q.passes}번 지나며 ${q.braked}번 밟음`], [null, "모든 주행을 더한 것", "같은 방향으로 지난 것만"]];

// *** the car's tile on the video, and the row of the graph ***
const pinNow = (t = cur) => { const q = brakes && brakes.pins.find(([a, b]) => a <= t && t < b); return q ? q[2] : 0; };
let pinShown = -1;
function showPin() {
  const state = pinNow();
  if (state === pinShown) return;
  pinShown = state;
  const box = $("hud-pin");
  box.hidden = !state;
  if (!state) return;
  const g = box.querySelector("canvas").getContext("2d");
  g.setTransform(1, 0, 0, 1, 0, 0); g.clearRect(0, 0, 80, 80);
  drawPin(g, 40, 76, 72, state);
  $("hud-pin-text").textContent = PIN[state][0];
}
$("map-brakes").onclick = () => { brakesOn = !brakesOn; $("map-brakes").setAttribute("aria-pressed", brakesOn); if (D) drawMap(); };
const pinColor = (i) => PIN[brakes.pin[i]][1];
