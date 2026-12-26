"use strict";
// *** bringing drives from the comma 3 ***
let SY = null, sizesShown = "";
const amount = (n) => n >= 1e9 ? `${(n / 1e9).toFixed(1)}GB` : `${Math.max(1, Math.round(n / 1e6))}MB`;
const howLong = (s) => s < 90 ? `${Math.max(1, Math.round(s))}초` : s < 5400 ? `${Math.round(s / 60)}분` : `${(s / 3600).toFixed(1)}시간`;

function showSync(s) {
  SY = s;
  const busy = s.step !== "idle", copying = s.step === "copying", part = s.total ? Math.min(1, s.done / s.total) : 0;
  $("sync-open").textContent = copying ? `받는 중 ${Math.floor(part * 100)}%` : s.host && s.drives ? `콤마3에서 받기 (새 주행 ${s.drives}개)` : "콤마3에서 받기";
  $("sync-open").classList.toggle("main", !!(s.host && s.drives) && !copying);
  if (!$("sync").open) return;

  $("sync-where").textContent = s.step === "checking" ? "콤마3를 찾고 있습니다 …" : s.host ? `콤마3 연결됨 (${s.host}) · ${s.driving ? "주행 중" : "정차 중"}` : "콤마3에 연결되지 않았습니다.";
  $("sync-new").textContent = !s.host || s.step === "checking" ? "" : s.drives ? `이 PC에 없는 주행 ${s.drives}개 (${s.segments}분, ${amount(s.bytes)})` : "콤마3의 주행이 이 PC에 모두 있습니다.";

  const key = s.sizes.join();
  if (key !== sizesShown || !$("sync-count").options.length) {
    sizesShown = key;
    const before = $("sync-count").value, sum = (n) => s.sizes.slice(0, n).reduce((a, b) => a + b, 0);
    $("sync-count").replaceChildren(...[1, 3, 5, 10].filter((n) => n < s.sizes.length).map((n) => el("option", { value: n }, `최근 ${n}개 (${amount(sum(n))})`)),
      el("option", { value: "" }, s.sizes.length ? `전부 (${amount(sum())})` : "전부"));
    if ([...$("sync-count").options].some((o) => o.value === before)) $("sync-count").value = before;
    else $("sync-count").value = "";
  }
  $("sync-count").disabled = busy || !s.drives;
  $("sync-go").disabled = busy || !s.host || !s.drives || s.driving;
  $("sync-check").disabled = busy;
  $("sync-stop").hidden = !copying;
  $("sync-progress").hidden = !copying;
  if (copying) {
    $("sync-bar").value = part;
    $("sync-how").textContent = `주행 ${s.drive}/${s.drive_count} · ${amount(s.done)} / ${amount(s.total)}` +
      (s.speed ? ` · 초당 ${(s.speed / 1e6).toFixed(1)}MB · 약 ${howLong((s.total - s.done) / s.speed)} 남음` : "");
  }
  $("sync-result").textContent = s.error || s.note || "";
  $("sync-result").classList.toggle("bad", !!s.error);
}

async function askSync(what, body = {}) {
  const r = await fetch(`/api/sync/${what}`, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
  if (r.ok) showSync(await r.json());
}
$("sync-open").onclick = () => {
  $("sync").showModal();
  if (SY) showSync(SY);
  if (!SY || SY.step === "idle") askSync("check");
};
$("sync-close").onclick = () => $("sync").close();
$("sync-check").onclick = () => askSync("check");
$("sync-stop").onclick = () => { $("sync-stop").disabled = true; askSync("stop").finally(() => { $("sync-stop").disabled = false; }); };
$("sync-go").onclick = () => askSync("start", { count: +$("sync-count").value || null });
