"use strict";
// Pathfinder arayüzü. window.Ornek varsa örnek araçla, yoksa gerçek sunucuyla (/api, /ws) çalışır.
const $ = (id) => document.getElementById(id);
const esc = (s) => String(s ?? "").replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));
const fmt = (v, n = 1) => (v == null || !Number.isFinite(+v)) ? "-" : (+v).toFixed(n).replace(".", ",");
const fDist = (m) => m == null ? "-" : m >= 1000 ? `${fmt(m / 1000, 2)} km` : `${Math.round(m)} m`;
const fTime = (s) => { if (s == null || !Number.isFinite(+s)) return "-"; s = Math.round(s); return s < 60 ? `${s} sn` : `${Math.floor(s / 60)} dk ${String(s % 60).padStart(2, "0")} sn`; };
const fClock = (s) => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, "0")}`;
const fSize = (mb) => mb >= 1000 ? `${fmt(mb / 1000, 1)} GB` : `${Math.round(mb)} MB`;
const dist = (a, b) => { const k = Math.PI / 180, x = (b.lon - a.lon) * k * Math.cos(a.lat * k), y = (b.lat - a.lat) * k; return Math.hypot(x, y) * 6378137; };
const store = { get(k, d) { try { return JSON.parse(localStorage.getItem("pf_" + k)) ?? d; } catch { return d; } }, set(k, v) { try { localStorage.setItem("pf_" + k, JSON.stringify(v)); } catch {} } };

function toast(msg, bad) { const d = document.createElement("div"); d.textContent = msg; if (bad) d.className = "bad"; $("toasts").append(d); setTimeout(() => d.remove(), bad ? 5000 : 2800); }
function ask({ title, html = "", ok = "Tamam", danger = false, input = null, blocked = false }) {
  const d = $("dlg"); $("dT").textContent = title; $("dB").innerHTML = html;
  $("dOk").textContent = ok; $("dOk").className = danger ? "danger" : "primary"; $("dOk").disabled = blocked;
  $("dI").hidden = input == null; $("dI").value = input ?? "";
  d.returnValue = "no"; d.showModal();
  return new Promise((res) => { d.onclose = () => { if (!d.open) res(d.returnValue === "ok" ? (input == null ? true : $("dI").value.trim()) : false); }; });
}
$("dI").onkeydown = (e) => { if (e.key === "Enter") { e.preventDefault(); $("dlg").close("ok"); } };

async function api(method, url, body) {
  if (window.Ornek) return window.Ornek.request(method, url, body);
  const r = await fetch(url, { method, headers: body ? { "Content-Type": "application/json" } : {}, body: body ? JSON.stringify(body) : undefined });
  const j = await r.json().catch(() => ({}));
  if (!r.ok || j.ok === false) throw new Error(j.error || `Sunucu hatası ${r.status}`);
  return j;
}
const post = (u, b) => api("POST", u, b || {});
async function run(p, okMsg) { try { const r = await p; if (okMsg) toast(okMsg); return r; } catch (e) { toast(e.message, true); return null; } }

// Harita kitaplığı yüklenemediyse boş bir yerine geçen kullanılır
const noMap = !window.L;
const L = window.L || (() => { const f = new Proxy(function () {}, { get: (_, k) => k === Symbol.toPrimitive ? () => NaN : k === "then" ? undefined : f, apply: () => f, set: () => true }); return f; })();
const S = { t: null, last: 0, tab: "gorev", wps: [], undo: [], mode: "PLANNER", home: null, pick: false, follow: true, trace: [], topics: [], sel: new Set(), recs: [], rev: null, events: [], nodes: [], batHidden: false, batLim: store.get("batLim", 25), missions: [], zones: [], zv: null, draw: null };
const active = () => !!(S.t && S.t.mission_active);
const paused = () => !!(S.t && S.t.mission && S.t.mission.paused);
const online = () => S.last && Date.now() - S.last < 2500;
const hasFix = (t) => !!t && Number.isFinite(t.lat) && Math.abs(t.lat) > 1e-6 && !/^(No GPS|UNKNOWN|No Fix|NO_FIX)$/.test((t.gps_status || {}).str || "UNKNOWN");
const moving = () => !!S.t && Math.abs((S.t.vehicle || {}).v ?? S.t.vx ?? 0) > 0.05;

/* ---------- Harita ---------- */
const lastPos = store.get("lastPos", null);
const map = L.map("map", { zoomControl: true, preferCanvas: true, maxZoom: 22 }).setView(lastPos ? [lastPos.lat, lastPos.lon] : [39, 35], lastPos ? 19 : 6);
const base = {
  street: L.tileLayer("https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png", { maxZoom: 22, maxNativeZoom: 19, attribution: "&copy; OpenStreetMap" }),
  sat: L.tileLayer("https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}", { maxZoom: 22, maxNativeZoom: 18, attribution: "Görüntü &copy; Esri, Maxar" }),
};
base.street.addTo(map);
const ROVER = `<svg class="roveri" viewBox="0 0 44 44"><circle cx="22" cy="22" r="19" fill="#2563eb" stroke="#fff" stroke-width="3"/><path d="M22 8 L31 32 L22 27 L13 32Z" fill="#fff"/></svg>`;
const HOME = `<svg class="homei" viewBox="0 0 34 34"><circle cx="17" cy="17" r="15" fill="#15803d" stroke="#fff" stroke-width="2.5"/><path d="M17 8 L26 16 H23.5 V24.5 H10.5 V16 H8Z" fill="#fff"/></svg>`;
const icon = (html, s) => L.divIcon({ html, className: "", iconSize: [s, s], iconAnchor: [s / 2, s / 2] });
const obsR = L.canvas({ padding: 0.3 });
const ly = {
  obs: L.layerGroup().addTo(map), wps: L.layerGroup().addTo(map),
  trace: L.polyline([], { color: "#0ea5e9", weight: 4, opacity: .75, interactive: false }).addTo(map),
  path: L.polyline([], { color: "#16a34a", weight: 5, opacity: .9, interactive: false }).addTo(map),
  plan: L.polyline([], { color: "#2563eb", weight: 3, dashArray: "7 7", interactive: false }).addTo(map),
  rev: L.polyline([], { color: "#a855f7", weight: 5, opacity: .85, interactive: false }).addTo(map),
  zones: L.layerGroup().addTo(map), draw: L.layerGroup().addTo(map),
  acc: L.circle([0, 0], { radius: 0, color: "#2563eb", weight: 1, fillOpacity: .12, interactive: false }),
};
const rover = L.marker(lastPos ? [lastPos.lat, lastPos.lon] : [0, 0], { icon: icon(ROVER, 44), interactive: false, zIndexOffset: 500 });
if (lastPos) rover.addTo(map);
if (noMap) $("mapNote").hidden = false;
let homeM = null, placed = !!lastPos;
function setRover(lat, lon, yaw, old) {
  rover.setLatLng([lat, lon]); if (!map.hasLayer(rover)) rover.addTo(map);
  const svg = rover.getElement().querySelector("svg"); svg.style.transform = `rotate(${yaw || 0}deg)`; svg.classList.toggle("old", !!old);
}
function drawObs(cells) { ly.obs.clearLayers(); for (const [a, o, fresh] of cells) L.circle([a, o], { radius: .14, renderer: obsR, stroke: false, interactive: false, fillColor: fresh ? "#ef4444" : "#f59e0b", fillOpacity: fresh ? .95 : .75 }).addTo(ly.obs); }
function setFollow(on) { S.follow = on; $("followBtn").classList.toggle("on", on); }
$("followBtn").onclick = () => { setFollow(!S.follow); if (S.follow) center(); };
function center() { if (map.hasLayer(rover)) map.setView(rover.getLatLng(), Math.max(map.getZoom(), 19), { animate: false }); else toast("Aracın konumu henüz bilinmiyor", true); }
$("gotoBtn").onclick = center;
map.on("dragstart", () => setFollow(false));
$("layersBtn").onclick = () => { const h = $("layers").hidden = !$("layers").hidden; $("layersBtn").setAttribute("aria-expanded", String(!h)); };
function seg(el, cb) { el.addEventListener("click", (e) => { const b = e.target.closest("button"); if (b) cb(b.dataset.v); }); }
const setSeg = (el, v) => el.querySelectorAll("button").forEach((b) => b.classList.toggle("on", b.dataset.v === String(v)));
seg($("baseSeg"), (v) => { setSeg($("baseSeg"), v); for (const k in base) k === v ? base[k].addTo(map) : base[k].remove(); });
const toggle = (id, l) => { $(id).onchange = (e) => { const x = l(); if (x) e.target.checked ? x.addTo(map) : x.remove(); }; };
toggle("lyObs", () => ly.obs); toggle("lyTrace", () => ly.trace);
$("clrObs").onclick = () => run(post("/api/obstacles/clear"), "Haritadaki engeller temizlendi");
$("clrTrace").onclick = async () => { if (await run(post("/api/clear_trace"), "İz temizlendi")) { S.trace = []; ly.trace.setLatLngs([]); } };

/* ---------- Rota ---------- */
const canEdit = () => !active() && !S.rev;
const pushUndo = () => { S.undo.push(JSON.stringify(S.wps)); if (S.undo.length > 40) S.undo.shift(); };
function change(fn) { if (!canEdit()) return; pushUndo(); fn(); renderPlan(); }
map.on("click", (e) => {
  if (S.alanDel) return alanTemizle(e.latlng);
  const p = { lat: e.latlng.lat, lon: e.latlng.lng };
  if (S.pick) { endPick(); return saveHome(p, "Seçtiğiniz nokta ev olarak kaydedilsin mi?"); }
  if (S.tab !== "gorev" || S.rev || noMap) return;
  if (S.draw) { S.draw.pts.push(p); return drawZone(); }
  if (active()) return toast("Görev sürerken rota değişmez");
  change(() => S.wps.push(p));
});
function planLen() { let d = 0, prev = hasFix(S.t) ? S.t : null; for (const w of S.wps) { if (prev) d += dist(prev, w); prev = w; } return d; }
function renderPlan() {
  const ed = canEdit(), n = S.wps.length, m = (S.t || {}).mission || {}, done = active() && m.n === n ? n - (m.remaining_points ?? n) : 0;
  ly.wps.clearLayers();
  if (!S.rev) S.wps.forEach((w, i) => {
    const mk = L.marker([w.lat, w.lon], { icon: icon(`<div class="wpi${i < done ? " done" : ""}">${i + 1}</div>`, 28), draggable: ed, zIndexOffset: 200, keyboard: false }).addTo(ly.wps);
    mk.on("dragstart", pushUndo);
    mk.on("drag", (e) => { w.lat = e.latlng.lat; w.lon = e.latlng.lng; drawPlan(); });
    mk.on("dragend", renderPlan);
  });
  $("wpEmpty").hidden = !!n;
  $("wps").innerHTML = S.wps.map((w, i) => {
    const prev = i ? S.wps[i - 1] : hasFix(S.t) ? S.t : null;
    return `<li><span class="wpi${i < done ? " done" : ""}">${i + 1}</span><span class="num">${prev ? `${fmt(dist(prev, w), 1)} m ${i ? "sonra" : "araçtan"}` : "Başlangıç"}</span>${ed ? `<button data-a="up" data-i="${i}" ${i ? "" : "disabled"}>Yukarı</button><button data-a="dn" data-i="${i}" ${i < n - 1 ? "" : "disabled"}>Aşağı</button><button data-a="del" data-i="${i}">Sil</button>` : ""}</li>`;
  }).join("");
  $("startBtn").disabled = !n || !ed; $("undoBtn").disabled = !S.undo.length || !ed; $("revBtn").disabled = n < 2 || !ed; $("wpClr").disabled = !n || !ed; $("misSave").disabled = !n;
  drawPlan();
}
function drawPlan() {
  ly.plan.setLatLngs(active() || S.rev ? [] : [...(hasFix(S.t) && S.wps.length ? [[S.t.lat, S.t.lon]] : []), ...S.wps.map((w) => [w.lat, w.lon])]);
  const d = planLen(); $("planSum").textContent = S.wps.length ? `${S.wps.length} nokta, ${fDist(d)}, yaklaşık ${fTime(d / .8)}` : "";
}
$("wps").onclick = (e) => { const b = e.target.closest("button"); if (!b) return; const i = +b.dataset.i, a = b.dataset.a; change(() => { if (a === "del") S.wps.splice(i, 1); else { const j = a === "up" ? i - 1 : i + 1;[S.wps[i], S.wps[j]] = [S.wps[j], S.wps[i]]; } }); };
$("undoBtn").onclick = () => { if (S.undo.length) { S.wps = JSON.parse(S.undo.pop()); renderPlan(); } };
$("revBtn").onclick = () => change(() => S.wps.reverse());
$("wpClr").onclick = () => change(() => { S.wps = []; });
const MODE = { PLANNER: "Engellerin çevresinden dolaşır, alan haritasını kullanır.", STRAIGHT: "Noktalar arasında düz gider, alan haritasındaki duvarlara bakmaz." };
const setMode = (v) => { S.mode = v; setSeg($("modeSeg"), v); $("modeHint").textContent = MODE[v]; };
seg($("modeSeg"), setMode); setMode("PLANNER");

function preflight(wps) {
  const t = S.t || {}, r = t.readiness || {}, v = t.vehicle || {}, gs = t.gps_status || {}, b = [], w = [];
  if (!online()) b.push("Araçla bağlantı yok.");
  if (t.stopped) b.push("STOP aktif. Önce kaldırın.");
  if (v.mode === 1) b.push("Araç kumandada. Kumandada SWA'yı aşağı alın.");
  else if (!r.vehicle) b.push("Araç hazır değil.");
  if (v.estop) b.push("Araçta acil stop basılı.");
  if (!hasFix(t)) b.push("GPS konumu yok.");
  wps.forEach((p, i) => { const z = S.zones.find((q) => inZone(p, q.noktalar)); if (z) b.push(`${i + 1}. nokta girilmez bölgede: ${z.ad}.`); });
  if (S.draw) b.push("Çizdiğiniz girilmez bölge kaydedilmedi. Kaydedin ya da vazgeçin.");
  if (!r.localization || !r.planner || !r.controller) b.push("Konum veya planlayıcı hazır değil. Durum sekmesine bakın.");
  if (hasFix(t) && !/RTK FIX/i.test(gs.str)) w.push(`GPS tam hassas değil: hata ${fmt(gs.hacc_m, 2)} m. Dar yerden kaçının.`);
  if (!r.obstacle_scan) w.push("Engel taraması kapalı. Araç engelleri göremez.");
  const soc = (v.battery || {}).soc; if (soc != null && soc <= S.batLim) w.push(`Batarya düşük: %${Math.round(soc)}.`);
  if (wps[0] && hasFix(t) && dist(t, wps[0]) > 150) w.push(`İlk nokta araçtan ${fDist(dist(t, wps[0]))} uzakta.`);
  return { b, w };
}
async function start(wps, title) {
  if (active()) return toast("Önce süren görevi iptal edin", true);
  const { b, w } = preflight(wps);
  let d = 0, p = hasFix(S.t) ? S.t : wps[0]; for (const x of wps) { d += dist(p, x); p = x; }
  const li = (a, c) => a.map((x) => `<li class="${c}">${esc(x)}</li>`).join("");
  const html = `<p class="num">${wps.length} nokta, toplam ${fDist(d)}.</p>${b.length + w.length ? `<ul>${li(b, "blk")}${li(w, "wrn")}</ul>` : "<p>Bütün kontroller tamam.</p>"}<p class="hint">Araç geri giderken arkasını görmez. Çevresinde kimse olmasın.</p>`;
  if (!await ask({ title, html, ok: "Başlat", blocked: !!b.length })) return;
  if (await run(post("/api/mission", { waypoints: wps.map((x) => ({ lat: x.lat, lon: x.lon })), mode: S.mode, auto_record: $("recAuto").checked, topics: [...S.sel] }), "Görev başladı")) setFollow(true);
}
$("startBtn").onclick = () => start(S.wps, "Görevi başlat");
$("pauseBtn").onclick = () => run(post(paused() ? "/api/resume" : "/api/pause"), paused() ? "Görev devam ediyor" : "Görev duraklatıldı");
$("cancelBtn").onclick = async () => { if (await ask({ title: "Görev iptal edilsin mi?", html: "<p>Araç durur. Rota haritada kalır.</p>", ok: "İptal et", danger: true })) run(post("/api/cancel"), "Görev iptal edildi"); };

/* Ev */
function showHome() {
  if (homeM) homeM.remove(); homeM = null;
  if (S.home) homeM = L.marker([S.home.lat, S.home.lon], { icon: icon(HOME, 34), interactive: false, zIndexOffset: 100 }).addTo(map);
  $("homeTxt").textContent = S.home ? `Kayıtlı ev haritada yeşil simgeyle görünür${hasFix(S.t) ? `, araçtan ${fDist(dist(S.t, S.home))} uzakta` : ""}.` : "Henüz ev kaydedilmedi.";
  $("goHome").disabled = !S.home || active();
}
async function saveHome(p, text) {
  const gs = (S.t || {}).gps_status || {}, here = p.here, weak = here && !/RTK FIX/i.test(gs.str);
  if (!await ask({ title: "Evi kaydet", html: `<p>${text}</p>${S.home ? "<p>Eski ev konumunun yerine geçer.</p>" : ""}${weak ? `<p class="wrn">GPS tam hassas değil. Ev yaklaşık ${fmt(gs.hacc_m, 2)} m kayabilir.</p>` : ""}`, ok: "Kaydet" })) return;
  const r = await run(post("/api/home", { lat: p.lat, lon: p.lon }), "Ev kaydedildi"); if (r) { S.home = r.home; showHome(); }
}
$("homeHere").onclick = () => hasFix(S.t) && online() ? saveHome({ lat: S.t.lat, lon: S.t.lon, here: true }, "Aracın şu anki yeri ev olarak kaydedilsin mi?") : toast("GPS konumu yok", true);
function endPick() { S.pick = false; $("map").classList.remove("pick"); $("homePick").textContent = "Haritadan seç"; note(); }
$("homePick").onclick = () => { if (S.pick) return endPick(); if (S.draw) return toast("Önce bölge çizimini bitirin", true); alanDelMod(false); S.pick = true; $("map").classList.add("pick"); $("homePick").textContent = "Vazgeç"; note(); };
const goHome = () => S.home ? start([S.home], "Eve dön") : toast("Önce ev konumunu kaydedin", true);
$("goHome").onclick = goHome; $("batHome").onclick = goHome;

/* Girilmez bölgeler */
const inZone = (p, n) => { let ic = false; for (let i = 0, j = n.length - 1; i < n.length; j = i++) if ((n[i].lat > p.lat) !== (n[j].lat > p.lat) && p.lon < (n[j].lon - n[i].lon) * (p.lat - n[i].lat) / (n[j].lat - n[i].lat) + n[i].lon) ic = !ic; return ic; };
const zll = (n) => n.map((p) => [p.lat, p.lon]);
function setZones(r) {
  S.zones = r.bolgeler; S.zv = r.surum; $("zCount").textContent = S.zones.length ? `(${S.zones.length})` : ""; ly.zones.clearLayers();
  S.zones.forEach((z, i) => { if (!S.draw || S.draw.i !== i) L.polygon(zll(z.noktalar), { color: "#dc2626", weight: 2, fillOpacity: .28, interactive: false }).addTo(ly.zones); });
  $("zones").innerHTML = S.zones.map((z, i) => `<div><span class="t"><b>${esc(z.ad)}</b><small>${z.noktalar.length} nokta</small></span><button data-a="show" data-i="${i}">Göster</button><button data-a="edit" data-i="${i}">Düzenle</button><button data-a="del" data-i="${i}">Sil</button></div>`).join("");
}
async function loadZones() { const r = await run(api("GET", "/api/bolgeler")); $("zNew").disabled = !r; if (r) setZones(r); }
async function saveZones(list, msg) { const r = await run(post("/api/bolgeler", { surum: S.zv, bolgeler: list }), msg); if (r) { S.draw = null; setZones(r); drawZone(); } return !!r; }
function drawZone() {
  const d = S.draw; ly.draw.clearLayers(); $("zEdit").hidden = !d; $("zNew").hidden = $("zHint").hidden = $("zones").hidden = !!d; note(); if (!d) return;
  const shape = L.polygon(zll(d.pts), { color: "#dc2626", weight: 3, dashArray: "6 6", fillOpacity: .2, interactive: false }).addTo(ly.draw);
  d.pts.forEach((p, i) => {
    const mk = L.marker([p.lat, p.lon], { icon: icon('<div class="zpt"></div>', 22), draggable: true, zIndexOffset: 600, keyboard: false }).addTo(ly.draw);
    mk.on("drag", (e) => { p.lat = e.latlng.lat; p.lon = e.latlng.lng; shape.setLatLngs(zll(d.pts)); });
    mk.on("click", () => { d.pts.splice(i, 1); drawZone(); });
  });
  $("zUndo").disabled = !d.pts.length; $("zSave").disabled = d.pts.length < 3;
}
function editZone(i) {
  if (active()) return toast("Görev sürerken bölge değişmez", true); if (S.rev) return toast("Önce kayıt incelemesini kapatın", true); if (S.pick) endPick();
  alanDelMod(false); $("zSec").open = true; const z = S.zones[i]; S.draw = { i, pts: z ? z.noktalar.map((p) => ({ ...p })) : [] }; $("zName").value = z ? z.ad : ""; setZones({ bolgeler: S.zones, surum: S.zv }); drawZone();
}
const showZone = (z) => { setFollow(false); map.fitBounds(L.latLngBounds(zll(z.noktalar)).pad(.5), { maxZoom: 21 }); };
// Araç gövdesi yandan 0,30 m; nokta gövdenin 10 cm dışına konur
function addSide(yan) {
  const t = S.t || {}, gs = t.gps_status || {}; if (!online() || !hasFix(t) || !Number.isFinite(t.yaw_deg)) return toast("Aracın konumu ya da yönü yok", true);
  const a = (t.yaw_deg + yan * 90) * Math.PI / 180, k = Math.PI / 180 * 6378137; S.draw.pts.push({ lat: t.lat + .4 * Math.cos(a) / k, lon: t.lon + .4 * Math.sin(a) / (k * Math.cos(t.lat * Math.PI / 180)) }); drawZone();
  const weak = !/RTK FIX/i.test(gs.str); $("zGps").hidden = !weak; $("zGps").textContent = weak ? `GPS tam hassas değil. Bu nokta yaklaşık ${fmt(gs.hacc_m, 2)} m kayabilir.` : "";
}
$("zNew").onclick = () => editZone(-1); $("zLeft").onclick = () => addSide(-1); $("zRight").onclick = () => addSide(1);
$("zUndo").onclick = () => { S.draw.pts.pop(); drawZone(); };
// Bolge listesi acik/kapali: tarayici hatirlar, ilk acilista kapali
try { $("zSec").open = localStorage.getItem("zSec") === "1"; } catch (e) { /* depolama kapali */ }
$("zSec").ontoggle = () => { try { localStorage.setItem("zSec", $("zSec").open ? "1" : "0"); } catch (e) { /* depolama kapali */ } };
try { $("aSec").open = localStorage.getItem("aSec") === "1"; } catch (e) { /* depolama kapali */ }
$("aSec").ontoggle = () => { try { localStorage.setItem("aSec", $("aSec").open ? "1" : "0"); } catch (e) { /* depolama kapali */ } if (!$("aSec").open) alanDelMod(false); };
$("zCancel").onclick = () => { S.draw = null; $("zGps").hidden = true; setZones({ bolgeler: S.zones, surum: S.zv }); drawZone(); };
$("zSave").onclick = async () => { const z = { ad: $("zName").value.trim() || `Bölge ${(S.draw.i < 0 ? S.zones.length : S.draw.i) + 1}`, noktalar: S.draw.pts }, l = [...S.zones]; if (S.draw.i < 0) l.push(z); else l[S.draw.i] = z; if (await saveZones(l, "Girilmez bölge kaydedildi")) $("zGps").hidden = true; };
$("zones").onclick = async (e) => {
  const b = e.target.closest("button"); if (!b) return; const i = +b.dataset.i, z = S.zones[i];
  if (b.dataset.a === "show") return showZone(z); if (b.dataset.a === "edit") { editZone(i); if (S.draw) showZone(z); return; }
  if (await ask({ title: "Bölge silinsin mi?", html: `<p>"${esc(z.ad)}" silinir. Araç bu alana yeniden girebilir.</p>`, ok: "Sil", danger: true })) saveZones(S.zones.filter((_, k) => k !== i), "Bölge silindi");
};

/* Alan haritası: kameranın gördüğü boş yerler (mavi), duvarlar (kırmızı), bir kez görülen engeller (sarı) */
const alanAd = (a) => `${a.slice(6, 8)}.${a.slice(4, 6)} ${a.slice(9, 11)}:${a.slice(11, 13)}`;
let alanLy = null, alanKey = null;
async function alanGoster(ad, zoom) {
  const r = await run(api("GET", "/api/alan/resim?ad=" + encodeURIComponent(ad || ""))); alanGizle(); if (!r) return;
  const [w, s, e, n] = r.sinir, b = [[s, w], [n, e]]; alanLy = L.imageOverlay(r.png, b, { opacity: .9 }).addTo(map); alanKey = ad || "";
  $("lyAlan").checked = true; if (zoom) { setFollow(false); map.fitBounds(b, { maxZoom: 21 }); } loadAlan();
}
function alanGizle() { if (alanLy) alanLy.remove(); alanLy = null; alanKey = null; $("lyAlan").checked = false; }
$("lyAlan").onchange = (e) => e.target.checked ? alanGoster("") : (alanGizle(), loadAlan());
$("alanShow").onclick = () => alanKey === "" ? (alanGizle(), loadAlan()) : alanGoster("", true);
async function loadAlan() {
  let r; try { r = await api("GET", "/api/alan"); } catch (e) { $("alanTxt").textContent = e.message; return; }
  $("alanOn").checked = r.kayit; const d = r.durum, var_ = r.surum !== "0";
  let s = "Açıkken kameranın gördüğü boş yerler ve duvarlar her sürüşte kaydedilir. Kapalıyken kayıt yapılmaz.";
  if (r.kayit) s = !d ? "Kayıt parçası çalışmıyor." : d.gps_iyi ? (d.tarama ? "Çevre kaydediliyor." : "GPS iyi, araç hareket edince kaydedecek.") : `Şu an kaydedilmiyor: ${d.neden}. Sürüş etkilenmez.`;
  if (d && d.uyum === "kayik") s += " GPS haritayla uyuşmuyor, kayıtlı duvarlar şimdilik kullanılmıyor.";
  $("alanTxt").textContent = s; $("aCount").textContent = r.bekleyen.length ? `(${r.bekleyen.length} onay bekliyor)` : ""; $("alanBos").hidden = var_ || r.bekleyen.length > 0;
  $("alanList").innerHTML = r.bekleyen.map((b) => `<div><span class="t"><b>${alanAd(b.ad)} sürüşü</b><small>${b.bozuk ? "okunamadı" : `${Math.round(b.bos_m2)} m² alan, onay bekliyor`}</small></span>${b.bozuk ? "" : `<button data-a="show" data-n="${b.ad}">${alanKey === b.ad ? "Gizle" : "Göster"}</button><button class="primary" data-a="ekle" data-n="${b.ad}">Ekle</button>`}<button data-a="sil" data-n="${b.ad}">Sil</button></div>`).join("");
  $("alanShow").disabled = $("alanDel").disabled = !var_; $("alanShow").textContent = alanKey === "" ? "Haritayı gizle" : "Haritayı göster"; $("alanUndo").disabled = !r.geri_var; $("lyAlan").disabled = !var_ && alanKey === null;
}
$("alanOn").onchange = async (e) => { await run(post("/api/alan/kayit", { acik: e.target.checked }), e.target.checked ? "Sürüşlerde çevre kaydedilecek" : "Çevre kaydı kapatıldı"); loadAlan(); };
$("alanList").onclick = async (e) => {
  const b = e.target.closest("button"); if (!b) return; const ad = b.dataset.n, a = b.dataset.a;
  if (a === "show") { if (alanKey === ad) { alanGizle(); return loadAlan(); } return alanGoster(ad, true); }
  if (a === "sil" && !await ask({ title: "Sürüş silinsin mi?", html: `<p>${alanAd(ad)} sürüşünün çevre kaydı silinir, haritaya eklenmez.</p>`, ok: "Sil", danger: true })) return;
  b.disabled = true; if (await run(post("/api/alan/" + a, { ad }), a === "ekle" ? "Haritaya eklendi, sonraki rotalar bunu kullanır" : "Sürüş silindi")) { if (a === "ekle") return alanGoster("", true); if (alanKey === ad) alanGizle(); } loadAlan();
};
$("alanUndo").onclick = async () => { if (await ask({ title: "Son değişiklik geri alınsın mı?", html: "<p>Alan haritası bir önceki hâline döner. Bu işlem bir adım geri gider.</p>", ok: "Geri al" }) && await run(post("/api/alan/geri_al"), "Harita önceki hâline döndü")) { if (alanKey === "") return alanGoster(""); } loadAlan(); };
function alanDelMod(on) { if (!!S.alanDel === on) return; S.alanDel = on; $("map").classList.toggle("pick", on); $("alanDel").textContent = on ? "Bitti" : "Duvar sil"; note(); }
$("alanDel").onclick = async () => { if (!S.alanDel && (S.pick || S.draw)) return toast("Önce haritadaki diğer işlemi bitirin", true); if (!S.alanDel && alanKey !== "") await alanGoster("", true); alanDelMod(!S.alanDel); };
async function alanTemizle(p) { const r = await run(post("/api/alan/temizle", { lat: p.lat, lon: p.lng })); if (!r) return; toast(r.silinen ? "Duvar silindi" : "Orada işaretli duvar yok"); if (r.silinen) alanGoster(""); }
setInterval(() => { if ((S.tab === "surus" || S.tab === "gorev") && !document.hidden) loadAlan(); }, 3000);

/* Kayıtlı görevler */
async function loadMissions() {
  const r = await api("GET", "/api/missions").catch(() => null); if (!r) return; S.missions = r.missions;
  $("missions").innerHTML = S.missions.length ? S.missions.map((m, i) => `<div><span class="t"><b>${esc(m.name)}</b><small>${m.waypoints.length} nokta</small></span><button data-a="load" data-i="${i}">Yükle</button><button data-a="del" data-i="${i}">Sil</button></div>`).join("") : `<p class="hint">Kayıtlı görev yok.</p>`;
}
$("missions").onclick = async (e) => {
  const b = e.target.closest("button"); if (!b) return; const m = S.missions[+b.dataset.i];
  if (b.dataset.a === "load") { if (!canEdit()) return toast("Görev sürerken rota değişmez", true); change(() => { S.wps = m.waypoints.map((w) => ({ ...w })); }); setFollow(false); map.fitBounds(L.latLngBounds(S.wps.map((w) => [w.lat, w.lon])).pad(.4), { maxZoom: 20 }); }
  else if (await ask({ title: "Görev silinsin mi?", html: `<p>"${esc(m.name)}" kalıcı olarak silinir.</p>`, ok: "Sil", danger: true })) { await run(api("DELETE", "/api/missions/" + encodeURIComponent(m.name)), "Görev silindi"); loadMissions(); }
};
$("misSave").onclick = async () => { const name = $("misName").value.trim(); if (!name) { $("misName").focus(); return toast("Görev adı yazın", true); }
  if (S.missions.some((m) => m.name === name) && !await ask({ title: "Üzerine yazılsın mı?", html: `<p>"${esc(name)}" adında bir görev var.</p>`, ok: "Üzerine yaz" })) return;
  if (await run(post("/api/missions", { name, mode: S.mode, waypoints: S.wps }), "Rota kaydedildi")) { $("misName").value = ""; loadMissions(); } };

/* ---------- Sürüş ---------- */
const joy = { on: false, x: 0, y: 0, timer: null };
const joyWhy = () => { const t = S.t || {}, v = t.vehicle || {}; return !online() ? "Araçla bağlantı yok." : S.rev ? "Kayıt inceleniyor. Sürmek için incelemeyi kapatın." : t.stopped ? "STOP aktif. Sürmek için önce kaldırın." : v.estop ? "Araçta acil stop basılı." : v.mode === 1 ? "Araç kumandada. Buradan sürmek için kumandada SWA'yı aşağı alın." : !v.online ? "Araç yanıt vermiyor." : active() && !paused() ? "Görev sürüyor. Elle sürmek için duraklatın veya iptal edin." : ""; };
function joySend() { const v = -joy.y * +$("maxV").value, w = -joy.x * +$("maxW").value; $("joyOut").textContent = joy.on ? `${fmt(v, 2)} m/s, ${fmt(w, 0)}°/sn` : "Bırakınca araç durur."; post("/api/cmd_vel_joy", { linear: v, angular: w }).catch(() => {}); }
function joyEnd() { if (!joy.on) return; joy.on = false; joy.x = joy.y = 0; clearInterval(joy.timer); $("knob").style.transform = ""; joySend(); }
function joyMove(e) { const r = $("joy").getBoundingClientRect(), m = r.width / 2 - 36; let x = e.clientX - r.left - r.width / 2, y = e.clientY - r.top - r.height / 2; const d = Math.hypot(x, y); if (d > m) { x *= m / d; y *= m / d; } joy.x = Math.abs(x / m) < .06 ? 0 : x / m; joy.y = Math.abs(y / m) < .06 ? 0 : y / m; $("knob").style.transform = `translate(${x}px,${y}px)`; }
$("joy").onpointerdown = (e) => { const why = joyWhy(); if (why) return toast(why, true); $("joy").setPointerCapture(e.pointerId); joy.on = true; joyMove(e); joySend(); joy.timer = setInterval(joySend, 100); };
$("joy").onpointermove = (e) => { if (joy.on) joyMove(e); };
$("joy").onpointerup = $("joy").onpointercancel = $("joy").onlostpointercapture = joyEnd;
addEventListener("blur", joyEnd); document.addEventListener("visibilitychange", () => { if (document.hidden) joyEnd(); });
const sl = (id, out, f) => { const u = () => { $(out).textContent = f(+$(id).value); }; $(id).addEventListener("input", u); u(); };
sl("maxV", "maxVo", (v) => `${fmt(v, 1)} m/s`); sl("maxW", "maxWo", (v) => `${v}°/sn`);
document.querySelectorAll("[data-turn]").forEach((s) => seg(s, (v) => run(post("/api/lights", { turn: +v }))));
$("parkLamp").onchange = (e) => run(post("/api/lights", { clearance: e.target.checked }));
$("relGo").onclick = async () => { const f = +$("relF").value || 0, l = +$("relL").value || 0, why = active() ? "Önce süren görevi iptal edin." : joyWhy(); if (why) return toast(why, true);
  const d = Math.hypot(f, l); if (!d || d > 15) return toast("Mesafe 0 ile 15 m arasında olmalı", true);
  if (await ask({ title: "Araç kendi gidecek", html: `<p>${fmt(f, 1)} m ileri, ${fmt(l, 1)} m sola.</p>`, ok: "Git" })) run(post("/api/relative_goal", { forward: f, left: l, mode: S.mode }), "Araç gidiyor"); };

const GEAR = { 1: "P", 2: "R", 3: "N", 4: "D" }, VMODE = { 0: "Otonom", 1: "Kumanda", 2: "Stop" }, TURN = { 0: "Kapalı", 1: "Sol", 2: "Sağ", 3: "Dörtlü", 4: "Otomatik", 255: "Araçta" };
const SRC = { NONE: "Boşta", JOYSTICK: "Joystick", NAV2: "Otonom", STOP: "STOP", PERCEPTION_LOSS: "Kamera kaybı" }, COL = { STANDBY: "Beklemede", NORMAL: "Yol açık", SLOW: "Yavaşlatıyor", STOP: "Durdurdu" };
const GPS = { "RTK FIX": "RTK Fixed", "RTK Float": "RTK Float", "3D FIX": "Normal GPS" };
const data = (rows) => `<div class="data">${rows.map(([k, v, c]) => `<div><span>${k}</span><b class="${c || ""}">${esc(v)}</b></div>`).join("")}</div>`;
const yes = (b, y, n) => b == null ? "-" : b ? y : n;

/* ---------- Kamera ---------- */
let cam = "rgb", pipKind = "rgb";
seg($("camSeg"), (v) => { cam = v; setSeg($("camSeg"), v); camera(); });
for (const k of ["cam", "pip"]) { $(k + "Img").onload = () => { $(k + "Ph").hidden = true; }; $(k + "Img").onerror = () => { $(k + "Ph").hidden = false; }; }
const pipOn = () => !$("pip").hidden && S.tab !== "kamera" && !S.rev;
// Görüntü yalnız ekrandayken istenir (mobil veri ve Pi yükü)
function feed(k, on, kind) {
  const img = $(k + "Img"), cv = $(k + "Cv"), want = on ? kind : "";
  if (window.Ornek) { cv.hidden = !on; $(k + "Ph").hidden = true; if (on) window.Ornek.camera(cv, kind); return; }
  img.hidden = !on; if (img.dataset.on === want) return; img.dataset.on = want; $(k + "Ph").hidden = false;
  on ? img.setAttribute("src", `/api/camera/${kind}.mjpg?${Date.now()}`) : img.removeAttribute("src");
}
function camera() { feed("cam", S.tab === "kamera" && !document.hidden, cam); feed("pip", pipOn() && !document.hidden, pipKind); }
document.addEventListener("visibilitychange", camera);
function setPip(on) { $("pip").hidden = !on; $("pipBtn").classList.toggle("on", on); $("pipBtn").setAttribute("aria-pressed", String(on)); camera(); }
$("pipBtn").onclick = () => S.tab === "kamera" ? toast("Kamera zaten yandaki sekmede açık") : setPip($("pip").hidden);
$("pipClose").onclick = () => setPip(false);
$("pipKind").onclick = () => { pipKind = pipKind === "rgb" ? "depth" : "rgb"; $("pipKind").textContent = pipKind === "rgb" ? "Derinliğe geç" : "Renkliye geç"; camera(); };
$("pipSize").onclick = () => { $("pipSize").textContent = $("pip").classList.toggle("big") ? "Küçült" : "Büyüt"; };

/* ---------- Kayıt ---------- */
const PRESET = { "Sürüş": (t) => t.group !== "Kamera", "Sürüş ve kamera": (t) => !t.heavy, "Hepsi": () => true, "Hiçbiri": () => false };
let saved = store.get("presets", {});
const rate = () => S.topics.reduce((a, t) => a + (S.sel.has(t.name) ? t.mb_min : 0), 0);
async function loadTopics() {
  const r = await api("GET", "/api/topics").catch(() => null); if (!r) return; const first = !S.topics.length; S.topics = r.topics; S.free = r.free_gb;
  if (first) S.sel = new Set(store.get("topics", null) || S.topics.filter(PRESET["Sürüş ve kamera"]).map((t) => t.name));
  renderTopics();
}
function renderTopics() {
  const g = {}; for (const t of S.topics) (g[t.group] ||= []).push(t);
  $("topics").innerHTML = Object.entries(g).map(([k, l]) => { const all = l.every((t) => S.sel.has(t.name)); return `<div class="tg"><div class="between"><b>${esc(k)}</b><button data-g="${esc(k)}">${all ? "Hiçbirini seçme" : "Hepsini seç"}</button></div>${l.map((t) => `<label class="tp"><input type="checkbox" data-t="${esc(t.name)}" ${S.sel.has(t.name) ? "checked" : ""}><span><b>${esc(t.title)}</b><small>${esc(t.name)}</small></span><span class="num">${t.live !== false && t.hz ? `${fmt(t.hz, t.hz < 10 ? 1 : 0)} Hz<br>${fmt(t.mb_min, 1)} MB/dk` : "Veri gelmiyor"}</span></label>`).join("")}</div>`; }).join("");
  topicSum();
}
function topicSum() {
  const r = rate(); $("topSum").textContent = `${S.sel.size}/${S.topics.length} seçili, ${fmt(r, 1)} MB/dk`;
  $("recFree").textContent = S.free != null ? `${Math.round(S.free)} GB boş${r > 0 ? `, yaklaşık ${Math.round(S.free * 1000 / r / 60)} saat` : ""}` : "";
  const same = (f) => S.topics.length && S.topics.every((t) => f(t) === S.sel.has(t.name));
  $("presets").innerHTML = Object.entries(PRESET).map(([k, f]) => `<button data-p="${esc(k)}" class="${same(f) ? "on" : ""}">${esc(k)}</button>`).join("") + Object.entries(saved).map(([k, l]) => `<button data-s="${esc(k)}" class="${same((t) => l.includes(t.name)) ? "on" : ""}">${esc(k)}</button>`).join("") + `<button data-new>Bu seçimi sakla</button>`;
  store.set("topics", [...S.sel]);
}
$("topics").onchange = (e) => { const n = e.target.dataset.t; e.target.checked ? S.sel.add(n) : S.sel.delete(n); renderTopics(); };
$("topics").onclick = (e) => { const b = e.target.closest("button"); if (!b) return; const l = S.topics.filter((t) => t.group === b.dataset.g), all = l.every((t) => S.sel.has(t.name)); l.forEach((t) => all ? S.sel.delete(t.name) : S.sel.add(t.name)); renderTopics(); };
$("presets").onclick = async (e) => { const b = e.target.closest("button"); if (!b) return;
  if (b.dataset.p) S.sel = new Set(S.topics.filter(PRESET[b.dataset.p]).map((t) => t.name));
  else if (b.dataset.s) S.sel = new Set(saved[b.dataset.s]);
  else { const n = await ask({ title: "Seçimi sakla", html: "<p>Bu veri seçimine bir ad verin.</p>", ok: "Sakla", input: "" }); if (!n) return; if (PRESET[n]) return toast("Bu ad hazır seçimlerde kullanılıyor", true); saved[n] = [...S.sel]; store.set("presets", saved); }
  renderTopics(); };
$("recAuto").checked = store.get("recAuto", false); $("recAuto").onchange = (e) => store.set("recAuto", e.target.checked);
const recOn = () => !!((S.t || {}).recording || {}).active;
$("recBtn").onclick = async () => {
  if (recOn()) { if (await run(post("/api/recording", { active: false }), "Kayıt tamamlandı")) loadRecs(); return; }
  if (!S.sel.size) return toast("En az bir veri seçin", true);
  if (await run(post("/api/recording", { active: true, topics: [...S.sel], name: $("recName").value.trim(), note: $("recNote").value.trim() }), "Kayıt başladı")) { $("recName").value = ""; $("recNote").value = ""; }
};
$("markBtn").onclick = async () => { const n = await ask({ title: "İşaret koy", html: "<p>Bu ana bir ad verin.</p>", ok: "Koy", input: "İşaret" }); if (n) run(post("/api/recording/mark", { label: n }), "İşaret konuldu"); };
$("recPill").onclick = () => tab("kayit");
/* Voltaj kaydı (guc_kayit) */
const gucOn = () => !!(((S.t || {}).health || {}).guc || {}).kayit;
async function loadGuc() {
  const r = await api("GET", "/api/guc").catch(() => null); if (!r || !r.ok) return; S.gucs = r.kayitlar;
  $("gucs").innerHTML = S.gucs.length ? S.gucs.map((x, i) => `<div><span class="t"><b>${esc(x.tarih)}${x.acik ? " (sürüyor)" : ""}</b><small class="num">${fTime(x.sure_s)}, ortalama ${fmt(x.ort, 2)} V, en düşük ${fmt(x.en_az, 2)} V</small></span><span class="acts"><button data-a="dl" data-i="${i}">İndir</button>${x.acik ? "" : `<button data-a="del" data-i="${i}">Sil</button>`}</span></div>`).join("") : `<p class="hint">Voltaj kaydı yok.</p>`;
}
$("gucBtn").onclick = async () => { const on = gucOn(); $("gucBtn").disabled = true; if (await run(post("/api/guc", { active: !on }), on ? "Voltaj kaydı tamamlandı" : "Voltaj kaydı başladı")) loadGuc(); $("gucBtn").disabled = false; };
$("gucs").onclick = async (e) => { const b = e.target.closest("button"); if (!b) return; const x = S.gucs[+b.dataset.i], u = "/api/guc/" + encodeURIComponent(x.ad);
  if (b.dataset.a === "dl") { const a = document.createElement("a"); a.href = u; a.download = x.ad; document.body.append(a); a.click(); a.remove(); return; }
  if (await ask({ title: "Voltaj kaydı silinsin mi?", html: `<p>${esc(x.tarih)} kaydı kalıcı olarak silinir.</p>`, ok: "Sil", danger: true })) { await run(api("DELETE", u), "Voltaj kaydı silindi"); loadGuc(); } };
async function loadRecs() {
  const r = await api("GET", "/api/recordings").catch(() => null); if (!r) return; S.recs = r.recordings;
  $("recs").innerHTML = S.recs.length ? S.recs.map((x, i) => `<div><span class="t"><b>${esc(x.name)}</b><small class="num">${esc(x.date)}, ${fTime(x.duration_s)}, ${fSize(x.size_mb)}${x.note ? `<br>${esc(x.note)}` : ""}</small></span><span class="acts"><button data-a="open" data-i="${i}">İncele</button><button data-a="dl" data-i="${i}">İndir</button><button data-a="ren" data-i="${i}">Adını değiştir</button><button data-a="del" data-i="${i}">Sil</button></span></div>`).join("") : `<p class="hint">Henüz kayıt yok.</p>`;
}
$("recs").onclick = async (e) => {
  const b = e.target.closest("button"); if (!b) return; const x = S.recs[+b.dataset.i], u = "/api/recordings/" + encodeURIComponent(x.id);
  if (b.dataset.a === "open") { const r = await run(api("GET", u + "/timeline")); if (r) openReview(x, r); }
  if (b.dataset.a === "dl") window.Ornek ? toast("Örnek sayfada indirilecek dosya yok") : (location.href = u + "/download");
  if (b.dataset.a === "ren") { const n = await ask({ title: "Kaydın adını değiştir", ok: "Kaydet", input: x.name }); if (n) { await run(post(u + "/rename", { name: n }), "Ad değişti"); loadRecs(); } }
  if (b.dataset.a === "del" && await ask({ title: "Kayıt silinsin mi?", html: `<p>"${esc(x.name)}" (${fSize(x.size_mb)}) kalıcı olarak silinir.</p>`, ok: "Sil", danger: true })) { if (S.rev && S.rev.rec.id === x.id) closeReview(); await run(api("DELETE", u), "Kayıt silindi"); loadRecs(); }
};
/* Kayıt inceleme: yalnız okur, araca komut göndermez */
let play = null;
function openReview(rec, d) {
  joyEnd(); S.rev = { rec, p: d.points, marks: d.marks || [], i: 0, cam: !!d.camera }; $("rvCam").hidden = !d.camera; $("rvImg").removeAttribute("src"); document.body.classList.add("reviewing"); setFollow(false);
  $("rvName").textContent = rec.name; $("rvRange").max = d.points.length - 1;
  $("rvMarks").innerHTML = S.rev.marks.map((m) => `<button data-t="${m.t}">${fClock(m.t)} ${esc(m.label)}</button>`).join("");
  if (!d.points.length) { S.rev = null; document.body.classList.remove("reviewing"); return toast("Bu kayıtta GPS konumu yok, haritada gösterilemez", true); }
  const pts = d.points.map((p) => [p.lat, p.lon]); $("review").hidden = false; camera(); ly.rev.setLatLngs(pts); map.fitBounds(L.latLngBounds(pts).pad(.25), { maxZoom: 21 });
  ly.trace.setLatLngs([]); ly.path.setLatLngs([]); $("chartSec").hidden = false; seek(0); renderPlan(); $("chartSec").scrollIntoView({ block: "nearest" });
}
function closeReview() { if (!S.rev) return; stopPlay(); S.rev = null; document.body.classList.remove("reviewing"); $("review").hidden = true; $("chartSec").hidden = true; ly.rev.setLatLngs([]); ly.trace.setLatLngs(S.trace); drawObs(S.obs || []); S.pathKey = ""; setFollow(true); if (S.t) onTel(S.t); renderPlan(); camera(); }
function stopPlay() { clearInterval(play); play = null; $("rvPlay").textContent = "Oynat"; }
function seek(i) { const R = S.rev; if (!R) return; R.i = Math.max(0, Math.min(R.p.length - 1, i)); const p = R.p[R.i]; $("rvRange").value = R.i; $("rvTime").textContent = `${fClock(p.t)} / ${fClock(R.p[R.p.length - 1].t)}`; setRover(p.lat, p.lon, p.yaw); ly.acc.remove(); drawObs(p.obs || []); drawCharts();
  if (R.cam && !R.imgT) R.imgT = setTimeout(() => { R.imgT = 0; if (S.rev === R) $("rvImg").src = `/api/recordings/${encodeURIComponent(R.rec.id)}/frame?t=${R.p[R.i].t}`; }, 400); }
$("rvRange").oninput = (e) => { stopPlay(); seek(+e.target.value); };
$("rvPlay").onclick = () => { if (play) return stopPlay(); if (S.rev.i >= S.rev.p.length - 1) seek(0); $("rvPlay").textContent = "Durdur"; play = setInterval(() => { if (S.rev.i >= S.rev.p.length - 1) stopPlay(); else seek(S.rev.i + 1); }, 100); };
$("rvMarks").onclick = (e) => { const b = e.target.closest("button"); if (b) { stopPlay(); const t = +b.dataset.t; seek(S.rev.p.findIndex((p) => p.t >= t)); } };
$("rvClose").onclick = closeReview;
const CH = [["v", "Hız", "m/s", 2], ["steer", "Direksiyon", "°", 1], ["soc", "Batarya", "%", 1], ["hacc", "GPS hatası", "m", 2]];
$("charts").innerHTML = CH.map(([k, n]) => `<div class="chart"><div class="between"><span>${n}</span><b class="num" id="cv_${k}"></b></div><canvas data-k="${k}"></canvas></div>`).join("");
function drawCharts() {
  if (S.tab !== "kayit" || !S.rev) return; const P = S.rev.p, dpr = devicePixelRatio || 1;
  for (const [k, , u, n] of CH) {
    const c = $("charts").querySelector(`[data-k=${k}]`), W = c.clientWidth, H = c.clientHeight, g = c.getContext("2d"); if (!W) continue;
    c.width = W * dpr; c.height = H * dpr; g.scale(dpr, dpr);
    const vals = P.map((p) => p[k] ?? 0); let lo = Math.min(...vals), hi = Math.max(...vals); if (k === "v" || k === "hacc") lo = Math.min(0, lo); if (hi - lo < .1) hi = lo + .1;
    const L0 = 38, X = (i) => L0 + (W - L0 - 5) * i / (P.length - 1), Y = (v) => H - 6 - (H - 14) * (v - lo) / (hi - lo);
    g.strokeStyle = "#28354a"; g.fillStyle = "#a3b0c4"; g.font = "11px system-ui"; g.textBaseline = "middle";
    for (const v of [lo, hi]) { g.beginPath(); g.moveTo(L0, Y(v)); g.lineTo(W, Y(v)); g.stroke(); g.fillText(fmt(v, 1), 0, Y(v)); }
    g.strokeStyle = "#60a5fa"; g.lineWidth = 2; g.lineJoin = "round"; g.beginPath(); vals.forEach((v, i) => i ? g.lineTo(X(i), Y(v)) : g.moveTo(X(i), Y(v))); g.stroke();
    const i = S.rev.i; g.strokeStyle = "#e8ecf3"; g.lineWidth = 1; g.beginPath(); g.moveTo(X(i), 2); g.lineTo(X(i), H - 2); g.stroke(); g.fillStyle = "#fff"; g.beginPath(); g.arc(X(i), Y(vals[i]), 4, 0, 7); g.fill();
    $("cv_" + k).textContent = `${fmt(vals[i], n)} ${u}`;
  }
}
$("charts").addEventListener("pointerdown", chartSeek); $("charts").addEventListener("pointermove", (e) => { if (e.buttons) chartSeek(e); });
function chartSeek(e) { const c = e.target.closest("canvas"); if (!c || !S.rev) return; stopPlay(); const r = c.getBoundingClientRect(); seek(Math.round((e.clientX - r.left - 38) / (r.width - 43) * (S.rev.p.length - 1))); }

/* ---------- Durum ---------- */
$("batLim").value = S.batLim; $("batLimO").textContent = `%${S.batLim}`;
$("batLim").oninput = (e) => { S.batLim = +e.target.value; store.set("batLim", S.batLim); $("batLimO").textContent = `%${S.batLim}`; S.batHidden = false; if (S.t) battery(S.t); };
$("batHide").onclick = () => { S.batHidden = true; $("batBar").hidden = true; };
function battery(t) { const soc = ((t.vehicle || {}).battery || {}).soc; if (soc != null && soc > S.batLim + 3) S.batHidden = false; const low = soc != null && soc <= S.batLim; $("batBar").hidden = !low || S.batHidden; $("batHome").hidden = !S.home || active(); if (low) $("batTxt").textContent = `Batarya %${Math.round(soc)}. Belirlediğiniz %${S.batLim} sınırının altında.`; }
const READY = [["vehicle", "Araç", "ESP bağlantısını ve kumandayı kontrol edin"], ["localization", "Konum", "GPS gelmesini bekleyin"], ["planner", "Planlayıcı", "Yeniden başlat sekmesinden Nav2'yi başlatın"], ["controller", "Sürüş kontrolü", "Yeniden başlat sekmesinden Nav2'yi başlatın"], ["gps_convert", "GPS harita dönüşümü", "Konum grubunu yeniden başlatın"], ["obstacle_scan", "Engel taraması", "Kamerayı yeniden başlatın"], ["gps_heading", "Yön", "2-3 m düz sürün"]];
function readyBad(t) { const r = t.readiness || {}; return READY.filter(([k]) => !r[k]); }
function status(t) {
  const v = t.vehicle || {}, b = v.battery || {}, gs = t.gps_status || {}, h = t.health || {}, c = h.camera_hz || {}, m = t.mission || {}, per = h.perception || {}, r = t.readiness || {}, bad = readyBad(t);
  $("readyT").textContent = t.stopped ? "STOP aktif" : bad.length ? `Hazır değil: ${bad.length} eksik` : "Araç göreve hazır";
  $("ready").innerHTML = READY.map(([k, n, how]) => `<div><i class="dot ${r[k] ? "ok" : "bad"}"></i><span>${n}</span><span class="mut">${r[k] ? "Hazır" : "Yok"}</span>${r[k] ? "" : `<small>${how}</small>`}</div>`).join("");
  const sec = (n, rows) => `<section><h2>${n}</h2>${data(rows)}</section>`;
  $("statData").innerHTML = sec("Araç", [["ESP bağlantısı", yes(v.esp, "Var", "Yok"), v.esp ? "" : "bad"], ["CAN", v.can == null ? "-" : /^(running|ok|Çalışıyor)$/i.test(v.can) ? "Çalışıyor" : `Sorun (${v.can})`, v.can == null || /^(running|ok|Çalışıyor)$/i.test(v.can) ? "" : "bad"], ["Mod", VMODE[v.mode] ?? "-"], ["Vites", GEAR[v.gear] ?? "-"], ["Hız", `${fmt(v.v, 2)} m/s`], ["Direksiyon", `${fmt(v.steer, 1)}°`], ["Toplam yol", `${fmt(v.odo_m, 1)} m`], ["Komut", yes(v.timeout, "Gelmiyor", "Geliyor")], ["Acil stop", yes(v.estop, "Basılı", "Yok"), v.estop ? "bad" : ""], ["Donanım stop", yes(v.hw_estop, "Var", "Yok"), v.hw_estop ? "bad" : ""], ["Yazılım stop", yes(v.sw_estop, "Var", "Yok"), v.sw_estop ? "bad" : ""], ["Tampon", yes(v.bumper, "Basılı", "Boş"), v.bumper ? "bad" : ""], ["Arıza seviyesi", v.fault_level ?? "-", v.fault_level ? "bad" : ""], ["Kumanda", !v.esp ? "-" : v.rc_off ? "Kapalı" : v.rc_lost ? "Sinyal yok" : "Açık", v.rc_off || v.rc_lost ? "warn" : ""], ["Sinyal", TURN[v.lamp_turn ?? v.turn_out] ?? "-"], ["Park lambası", yes(v.lamp_clear, "Açık", "Kapalı")]])
    + sec("Batarya", [["Doluluk", b.soc != null ? `%${Math.round(b.soc)}` : "-", b.soc <= S.batLim ? "bad" : ""], ["Voltaj", `${fmt(b.v, 1)} V`], ["Akım", `${fmt(b.a, 1)} A`], ["Sıcaklık", `${fmt(b.temp, 0)} °C`]])
    + sec("Konum", [["Enlem", fmt(t.lat, 7)], ["Boylam", fmt(t.lon, 7)], ["Yön", `${fmt(t.yaw_deg, 0)}°`], ["Dönüş hızı", `${fmt((t.vyaw || 0) * 57.3, 1)}°/sn`], ["GPS türü", GPS[gs.str] || "Yok", hasFix(t) ? "" : "bad"], ["Hata payı", `${fmt(gs.hacc_m, 2)} m`], ["Veri yaşı", `${fmt(gs.age_s, 1)} sn`], ["IMU", yes(r.imu, "Var", "Yok")]])
    + sec("Otonom sürüş", [["Görev", stateText(t)[0]], ["Kalan yol", active() ? fDist(m.remaining_m) : "-"], ["Kurtarma", m.recoveries ?? 0], ["Komut kaynağı", SRC[h.source] || h.source || "-"], ["Çarpışma koruması", COL[h.collision] || "-", h.collision === "STOP" ? "bad" : h.collision === "SLOW" ? "warn" : ""], ["En yakın engel", per.en_yakin_m != null ? `${fmt(per.en_yakin_m, 1)} m` : "Yok"], ["Haritadaki engel", (S.obs || []).length], ["Kayıtlı yol", (t.site_map || {}).anchored ? "Kullanılıyor" : "Kullanılmıyor"]])
    + sec("Kamera", [["Renkli", `${fmt(c.rgb, 1)} Hz`], ["Engel taraması", `${fmt(c.scan, 1)} Hz`, c.scan > 5 ? "" : "bad"]])
    + sec("Raspberry Pi", [["Sıcaklık", `${fmt(h.temp_c, 0)} °C`, h.temp_c > 75 ? "bad" : ""], ["Giriş voltajı", h.guc ? `${fmt(h.guc.pi_ort, 2)} V (en az ${fmt(h.guc.pi_min, 2)})` : "-", h.guc && h.guc.pi_min < 4.7 ? "bad" : ""], ["İşlemci yükü", fmt(h.load, 2)], ["Bellek", h.mem_pct != null ? `%${h.mem_pct}` : "-"], ["Boş disk", `${fmt(h.disk_free_gb, 0)} GB`], ["Besleme", h.undervoltage_now ? "Düşük voltaj" : h.undervoltage_seen ? "Arada düşmüş" : "Normal", h.undervoltage_now ? "bad" : h.undervoltage_seen ? "warn" : ""], ["Açık kalma", h.uptime_s != null ? fTime(h.uptime_s) : "-"]]);
  $("events").innerHTML = S.events.slice(0, 30).map((e) => `<li><span>${esc(e.t)}</span>${esc(e.m)}</li>`).join("") || `<li>Henüz olay yok.</li>`;
}

/* ---------- Yeniden başlat ---------- */
const rsWhy = () => !online() ? "Araçla bağlantı yok." : active() ? "Görev varken yeniden başlatılamaz. Önce görevi iptal edin." : moving() ? "Araç hareket ederken yeniden başlatılamaz." : recOn() ? "Kayıt sürüyor. Önce kaydı durdurun." : "";
async function loadNodes() { const r = await api("GET", "/api/nodes").catch(() => null); if (r) S.nodes = r.nodes; renderNodes(); }
const NST = { ok: ["ok", "Çalışıyor"], off: ["bad", "Durdu"], start: ["warn", "Başlıyor"] };
function renderNodes() {
  const why = rsWhy(), html = S.nodes.map((n) => { const [c, tx] = NST[n.state]; return `<div><i class="dot ${c}"></i><span class="t"><b>${esc(n.title)}</b><small>${tx}. ${esc(n.effect)}${n.members.length > 1 ? `<br>${esc(n.members.join(", "))}` : ""}</small></span><button data-n="${esc(n.id)}" ${why || n.state === "start" ? "disabled" : ""}>Yeniden başlat</button></div>`; }).join("");
  if (html !== S.nodeHtml) { S.nodeHtml = html; $("nodes").innerHTML = html; }
  $("rsLock").hidden = !why; $("rsLock").textContent = why; $("rsSys").disabled = $("rsPi").disabled = !!why;
}
$("nodes").onclick = async (e) => { const b = e.target.closest("button"); if (!b) return; const n = S.nodes.find((x) => x.id === b.dataset.n); if (await ask({ title: `${n.title} yeniden başlasın mı?`, html: `<p>${esc(n.effect)}</p>`, ok: "Yeniden başlat" })) { await run(post("/api/restart", { target: "node", id: n.id }), `${n.title} yeniden başlıyor`); loadNodes(); } };
$("rsSys").onclick = async () => { if (await ask({ title: "Tüm sistem yeniden başlasın mı?", html: "<p>Bütün rover yazılımı kapanıp açılır. Raspberry Pi açık kalır.</p><p>Bu sırada araç buradan yönetilemez.</p>", ok: "Sistemi yeniden başlat", danger: true })) run(post("/api/restart", { target: "system" }), "Tüm sistem yeniden başlıyor"); };
$("rsPi").onclick = async () => { if (await ask({ title: "Raspberry Pi yeniden başlasın mı?", html: "<p>Bilgisayar kapanıp açılır, sayfanın bağlantısı bir süre kopar. Ardından aracın tüm sistemleri kendiliğinden başlar.</p>", ok: "Pi'yi yeniden başlat", danger: true })) run(post("/api/restart", { target: "pi" }), "Raspberry Pi yeniden başlıyor"); };

/* ---------- Ortak ---------- */
function tab(n) {
  if (n !== "surus") joyEnd(); if (n !== "gorev") alanDelMod(false); if (n === "surus" || n === "gorev") loadAlan(); if (S.pick && n !== "gorev") endPick(); S.tab = n;
  $("tabs").querySelectorAll("button").forEach((b) => b.classList.toggle("on", b.dataset.tab === n));
  document.querySelectorAll(".pane").forEach((p) => p.classList.toggle("on", p.id === "p-" + n));
  camera(); if (n === "kayit") { loadTopics(); loadRecs(); loadGuc(); drawCharts(); } if (n === "yeniden") loadNodes(); if (S.t) panels(S.t);
}
$("tabs").onclick = (e) => { const b = e.target.closest("button"); if (b) tab(b.dataset.tab); };
$("alertBtn").onclick = () => tab("durum");
$("stopBtn").onclick = async () => { joyEnd(); try { await post("/api/stop"); toast("STOP verildi"); } catch (e) { toast("STOP araca ulaşmadı. Kumandayı kullanın.", true); } };
$("resumeStop").onclick = async () => { if (await ask({ title: "STOP kaldırılsın mı?", html: "<p>Araç kendiliğinden hareket etmez, yeni komut bekler.</p>", ok: "Kaldır" })) run(post("/api/stop", { action: "resume" }), "STOP kaldırıldı"); };

function stateText(t) {
  const v = t.vehicle || {}, h = t.health || {};
  if (t.stopped) return ["STOP", "bad"];
  if (v.estop) return ["Acil stop basılı", "bad"];
  if (!v.esp) return ["ESP bağlantısı yok", "bad"];
  if (v.mode === 1) return ["Kumandada", "warn"];
  if (active()) { if (paused()) return ["Duraklatıldı", "warn"]; if (h.collision === "STOP") return ["Engel bekleniyor", "warn"]; if ((v.v ?? t.vx) < -.05) return ["Geri çekiliyor, arkayı görmüyor", "warn"]; if (t.mission.planning) return ["Rota aranıyor", "acc"]; return ["Görevde", "acc"]; }
  if (!hasFix(t)) return ["GPS yok", "warn"];
  if (readyBad(t).length) return ["Hazır değil", "warn"];
  if (h.source === "JOYSTICK") return ["Elle sürülüyor", "acc"];
  return ["Hazır", "ok"];
}
function note() { let s = ""; if (noMap) s = "Harita yüklenemedi, internet bağlantısını kontrol edip sayfayı yenileyin. Diğer sekmeler çalışır."; else if (S.alanDel) s = "Silinecek duvarın üstüne dokunun."; else if (S.pick) s = "Ev olacak yere dokunun."; else if (S.draw && S.tab === "gorev") s = "Girilmez bölgenin çevresine dokunun."; else if (!S.rev && S.t && !hasFix(S.t)) s = map.hasLayer(rover) ? "GPS yok. Soluk simge aracın son bilinen yeri." : "GPS yok. Aracın yeri bilinmiyor."; $("mapNote").hidden = !s; $("mapNote").textContent = s; }
const LAMP = (v) => String(v.turn_req ?? v.turn_out);
let wasActive = false, wasDone = -1;
function panels(t) {
  const v = t.vehicle || {}, m = t.mission || {};
  if (S.tab === "gorev") {
    $("runBox").hidden = !active(); const n = m.n || 0, done = n - (m.remaining_points ?? n);
    if (active()) { $("runTitle").textContent = stateText(t)[0]; $("runPts").textContent = `Nokta ${Math.min(done + 1, n)}/${n}`; $("runBar").style.width = `${100 * done / n}%`; $("runSub").textContent = m.planning ? "Rota hazırlanıyor, araç birazdan yola çıkacak." : `${fDist(m.remaining_m)} kaldı, yaklaşık ${fTime(m.remaining_m / Math.max(m.speed || 0, .4))}`; $("pauseBtn").textContent = paused() ? "Devam et" : "Duraklat"; }
    showHomeText();
  }
  if (S.tab === "surus") {
    const why = joyWhy(); $("joyLock").hidden = !why; $("joyLock").textContent = why; $("joy").classList.toggle("locked", !!why); if (why) joyEnd();
    $("driveData").innerHTML = data([["Vites", GEAR[v.gear] ?? "-"], ["Hız", `${fmt(v.v, 2)} m/s`], ["Direksiyon", `${fmt(v.steer, 1)}°`], ["Kontrol", v.mode === 1 ? "Kumanda" : SRC[(t.health || {}).source] || "-"]]).replace(/^<div class="data">|<\/div>$/g, "");
    document.querySelectorAll("[data-turn] button").forEach((b) => b.classList.toggle("on", !!v.esp && LAMP(v) === b.dataset.v)); $("parkLamp").checked = !!(v.clear_req ?? v.clear_out);
  }
  if (S.tab === "kamera") $("camTxt").textContent = `${fmt(((t.health || {}).camera_hz || {}).rgb, 1)} kare/sn`;
  if (S.tab === "durum") status(t);
  if (S.tab === "yeniden") renderNodes();
}
function showHomeText() { $("goHome").disabled = !S.home || active(); if (S.home && hasFix(t0())) $("homeTxt").textContent = `Kayıtlı ev haritada yeşil simgeyle görünür, araçtan ${fDist(dist(t0(), S.home))} uzakta.`; }
const t0 = () => S.t;
function fact(id, txt, cls) { const e = $(id); e.className = cls || ""; e.querySelector("b").textContent = txt; }
function onTel(t) {
  S.t = t; S.last = Date.now(); const v = t.vehicle || {}, b = v.battery || {}, gs = t.gps_status || {}, h = t.health || {}, fix = hasFix(t);
  if (t.trace_reset) S.trace = []; if (t.trace_add && t.trace_add.length) S.trace.push(...t.trace_add); if (S.trace.length > 4000) S.trace = S.trace.slice(-4000);
  if (Array.isArray(t.obstacle_map)) S.obs = t.obstacle_map;
  if (Array.isArray(t.events)) S.events = t.events;
  const [tx, c] = stateText(t); $("sys").className = "sys " + c; $("sysTxt").textContent = tx;
  fact("fBat", b.soc != null ? `%${Math.round(b.soc)}` : "-", b.soc <= S.batLim ? "bad" : "");
  fact("fGps", fix ? `${GPS[gs.str] || gs.str}${gs.hacc_m != null ? `, ${gs.hacc_m < 1 ? Math.round(gs.hacc_m * 100) + " cm" : fmt(gs.hacc_m, 1) + " m"}` : ""}` : "Yok", !fix ? "bad" : /RTK FIX/i.test(gs.str) ? "" : "warn");
  fact("fSpd", `${fmt(v.v ?? t.vx, 1)} m/s`);
  const al = []; if (h.kopru_kopuk) al.push("Araca komut gitmiyor"); if (h.undervoltage_now) al.push("Pi düşük voltaj"); if (h.temp_c > 75) al.push("Pi çok sıcak"); if (v.fault_level) al.push(`Araç arızası ${v.fault_level}`); if (!(t.readiness || {}).obstacle_scan) al.push("Engel taraması yok"); if (h.disk_free_gb < 5) al.push("Disk dolmak üzere");
  $("alertBtn").hidden = !al.length; $("alertBtn").textContent = al.length > 1 ? `${al.length} uyarı` : al[0] || "";
  $("whyBar").hidden = !h.neden_durdu || !!t.stopped; $("whyBar").textContent = h.neden_durdu ? `Araç bekliyor: ${h.neden_durdu}` : "";
  $("stopBar").hidden = !t.stopped; $("stopBtn").classList.toggle("on", !!t.stopped); battery(t);
  const gu = h.guc; $("gucLive").textContent = gu ? `${gu.kayit ? `Kaydediliyor, ${fTime(gu.sure)}. ` : ""}Pi girişi ${fmt(gu.pi_ort, 2)} V, en düşük ${fmt(gu.pi_min, 2)} V` : "Pi giriş voltajı okunmuyor."; $("gucBtn").textContent = gu && gu.kayit ? "Voltaj kaydını durdur" : "Voltaj kaydını başlat"; $("gucBtn").classList.toggle("danger", !!(gu && gu.kayit));
  const rec = t.recording || {}; $("recPill").hidden = !rec.active; $("recBtn").textContent = rec.active ? "Kaydı durdur" : "Kaydı başlat"; $("recBtn").classList.toggle("primary", !rec.active); $("recBtn").classList.toggle("danger", !!rec.active); $("markBtn").hidden = !rec.active; $("recSetup").hidden = !!rec.active; $("topicSec").hidden = !!rec.active; $("recLive").hidden = !rec.active; $("recTitle").textContent = rec.active ? "Kaydediliyor" : "Yeni kayıt";
  if (rec.active) { $("recPill").querySelector("span").textContent = fClock(rec.duration_s); $("recLive").textContent = `${rec.name}, ${fClock(rec.duration_s)}, ${fmt(rec.size_mb, 1)} MB`; }
  if (!S.rev) {
    if (fix) { setRover(t.lat, t.lon, t.yaw_deg); if (gs.hacc_m > .3) ly.acc.setLatLng([t.lat, t.lon]).setRadius(gs.hacc_m).addTo(map); else ly.acc.remove();
      if (!placed) { placed = true; map.setView([t.lat, t.lon], 20, { animate: false }); }
      if (S.follow) { const p = map.latLngToContainerPoint([t.lat, t.lon]), z = map.getSize().divideBy(2); if (p.distanceTo(z) > 40) map.panTo([t.lat, t.lon], { animate: false }); }
      if (!S.posT || S.last - S.posT > 3000) { S.posT = S.last; store.set("lastPos", { lat: t.lat, lon: t.lon }); }
    } else { ly.acc.remove(); if (map.hasLayer(rover)) rover.getElement().querySelector("svg").classList.add("old"); }
    if (t.trace_reset || (t.trace_add && t.trace_add.length)) ly.trace.setLatLngs(S.trace);
    if (Array.isArray(t.obstacle_map)) drawObs(t.obstacle_map);
    const pk = t.path && t.path.length ? `${t.path.length}:${t.path[0].lat}` : ""; if (pk !== S.pathKey) { S.pathKey = pk; ly.path.setLatLngs((t.path || []).map((p) => [p.lat, p.lon])); }
  }
  const dn = active() ? (t.mission.remaining_points ?? 0) : -1;
  if (active() !== wasActive || dn !== wasDone) { if (wasActive && !active()) { const r = t.mission_state; toast(r === "MISSION_SUCCEEDED" ? "Görev tamamlandı" : r === "MISSION_ABORTED" ? "Görev başarısız oldu" : "Görev bitti", r === "MISSION_ABORTED"); } wasActive = active(); wasDone = dn; renderPlan(); }
  else if (S.wps.length && !active()) drawPlan();
  note(); panels(t);
}
setInterval(() => {
  const off = !online(); $("connBar").hidden = !off || !S.last; if (off) { $("sys").className = "sys bad"; $("sysTxt").textContent = "Bağlantı yok"; joyEnd(); if (S.tab === "yeniden") renderNodes(); }
}, 500);
setInterval(() => { if (S.tab === "yeniden" && online()) loadNodes(); if (S.tab === "kayit" && online() && !recOn() && !$("topics").contains(document.activeElement)) loadTopics(); }, 2500);
function connect() {
  if (window.Ornek) return window.Ornek.connect(onTel);
  const ws = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws?v=2`);
  ws.onmessage = (e) => { const t = JSON.parse(e.data); onTel(t); }; ws.onopen = () => { S.trace = []; }; ws.onclose = () => setTimeout(connect, 1500);
}
new ResizeObserver(() => { map.invalidateSize(); drawCharts(); }).observe($("map"));
api("GET", "/api/home").then((r) => { S.home = r.home; showHome(); }).catch(showHome);
loadZones(); loadMissions(); loadTopics(); renderPlan(); connect();
