"use strict";
/* Radar Capture V3 GUI — vanilla JS, no external dependencies (offline). */
const $ = id => document.getElementById(id);
const COLORS = {blue:"#4da3ff", red:"#ff5b5b", orange:"#ffa02e",
                cyan:"#39d5e8", magenta:"#e86ee8"};
let state = null, selectedId = null, playing = true, scenarios = [];
let filteredEvents = null;   // null = use events embedded in state

const esc = s => String(s ?? "").replace(/[&<>"']/g,
  c => ({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&#39;"}[c]));

async function api(path, body) {
  const opts = body === undefined ? {} : {
    method: "POST", headers: {"Content-Type": "application/json"},
    body: JSON.stringify(body)};
  const res = await fetch(path, opts);
  const data = await res.json().catch(() => ({}));
  if (!res.ok) throw new Error(data.error || ("HTTP " + res.status));
  return data;
}
async function act(path, body) {
  try { await api(path, body); } catch (e) { console.warn(e); }
  refresh();
}

/* ---------------- radar canvas ---------------- */
const radar = $("radar"), rg = radar.getContext("2d");
const CX = 460, CY = 460, SCALE = 430 / 4000;   // 4000 m zone fits canvas
const toPx = (x, y) => [CX + x * SCALE, CY - y * SCALE];

function drawTrack(g, t, now) {
  const [x, y] = toPx(t.x_m, t.y_m);
  const color = COLORS[t.color] || "#fff";
  // trail
  if (t.trail && t.trail.length > 1) {
    g.beginPath();
    t.trail.forEach(([tx, ty], i) => {
      const [px, py] = toPx(tx, ty);
      i ? g.lineTo(px, py) : g.moveTo(px, py);
    });
    g.strokeStyle = color + "55"; g.lineWidth = 2; g.stroke();
  }
  if (t.track_id === selectedId) {
    g.beginPath(); g.arc(x, y, 20 + 3 * Math.sin(now / 200), 0, 7);
    g.strokeStyle = "#ffffff"; g.lineWidth = 2; g.stroke();
  }
  g.fillStyle = color; g.strokeStyle = "#04101f"; g.lineWidth = 1.5;
  if (t.kind === "plane") {                 // triangle, nose = heading
    const a = (t.heading_deg - 90) * Math.PI / 180, r = 13;
    g.beginPath();
    for (let i = 0; i < 3; i++) {
      const ang = a + i * 2 * Math.PI / 3, rr = i === 0 ? r : r * 0.72;
      const px = x + rr * Math.cos(ang), py = y + rr * Math.sin(ang);
      i ? g.lineTo(px, py) : g.moveTo(px, py);
    }
    g.closePath(); g.fill(); g.stroke();
  } else if (t.kind === "drone") {          // cube (isometric-ish)
    const s = 9, d = 6;
    g.beginPath();                           // front face
    g.rect(x - s, y - s + d, 2 * s, 2 * s); g.fill(); g.stroke();
    g.beginPath();                           // top + side faces
    g.moveTo(x - s, y - s + d); g.lineTo(x - s + d, y - s);
    g.lineTo(x + s + d, y - s); g.lineTo(x + s, y - s + d);
    g.moveTo(x + s, y + s + d); g.lineTo(x + s + d, y + s);
    g.lineTo(x + s + d, y - s);
    g.fillStyle = color + "99"; g.fill(); g.stroke();
  } else {                                   // person / car: circle
    g.beginPath(); g.arc(x, y, t.kind === "car" ? 10 : 9, 0, 7);
    g.fill(); g.stroke();
    if (t.kind === "car") {                  // orange ring = vehicle
      g.beginPath(); g.arc(x, y, 14, 0, 7);
      g.strokeStyle = COLORS.orange; g.lineWidth = 2.5; g.stroke();
    }
  }
  g.fillStyle = "#e8f2ff"; g.font = "600 13px system-ui";
  g.fillText(`${t.track_id} · ${Math.round(t.distance_m)} m`, x + 16, y + 4);
}

function drawRadar(now) {
  const g = rg;
  g.clearRect(0, 0, 920, 920);
  const grad = g.createRadialGradient(CX, CY, 40, CX, CY, 460);
  grad.addColorStop(0, "#0a2138"); grad.addColorStop(1, "#050f1d");
  g.fillStyle = grad; g.fillRect(0, 0, 920, 920);
  // sweep
  const sweep = (now / 2400) % (2 * Math.PI);
  const sg = g.createConicGradient ? null : null;
  g.beginPath(); g.moveTo(CX, CY);
  g.arc(CX, CY, 430, sweep - 0.5, sweep); g.closePath();
  g.fillStyle = "rgba(57,213,232,0.07)"; g.fill();
  g.beginPath(); g.moveTo(CX, CY);
  g.lineTo(CX + 430 * Math.cos(sweep), CY + 430 * Math.sin(sweep));
  g.strokeStyle = "rgba(57,213,232,0.55)"; g.lineWidth = 2; g.stroke();
  // range rings + labelled zones 4000 / 2000 / 500
  const zones = [[4000, "#2b6cb0", "4000 m — detected"],
                 [3000, "#1b4066", "3000 m"],
                 [2000, "#ffb84d", "2000 m — warning"],
                 [1000, "#1b4066", "1000 m"],
                 [500, "#ff5b5b", "500 m — critical"]];
  g.font = "600 13px system-ui";
  for (const [r, col, label] of zones) {
    g.beginPath(); g.arc(CX, CY, r * SCALE, 0, 7);
    g.strokeStyle = col; g.lineWidth = (r === 500 || r === 2000) ? 2.5 : 1.2;
    g.stroke();
    g.fillStyle = col; g.fillText(label, CX + 8, CY - r * SCALE + 16);
  }
  // bearing spokes
  g.strokeStyle = "#14304f"; g.lineWidth = 1;
  for (let deg = 0; deg < 360; deg += 30) {
    const a = deg * Math.PI / 180;
    g.beginPath(); g.moveTo(CX, CY);
    g.lineTo(CX + 430 * Math.sin(a), CY - 430 * Math.cos(a)); g.stroke();
  }
  g.fillStyle = "#9db8d4"; g.font = "700 15px system-ui";
  g.fillText("N", CX - 5, 24); g.fillText("E", 892, CY + 5);
  g.fillText("S", CX - 5, 908); g.fillText("W", 14, CY + 5);
  if (!state) return;
  // RF sensor nodes (500 m ring)
  for (const n of state.jamming.rf_nodes) {
    const [x, y] = toPx(n.x_m, n.y_m);
    g.fillStyle = "#3ddc84"; g.fillRect(x - 3, y - 3, 6, 6);
  }
  // jamming bearing wedge
  const jam = state.jamming.assessment;
  if (jam && jam.level !== "none" && jam.bearing_deg !== null) {
    const a = jam.bearing_deg * Math.PI / 180, spread = 0.32;
    g.beginPath(); g.moveTo(CX, CY);
    g.arc(CX, CY, 430, a - Math.PI / 2 - spread, a - Math.PI / 2 + spread);
    g.closePath();
    g.fillStyle = jam.level === "confirmed"
      ? "rgba(255,60,60,0.13)" : "rgba(255,184,77,0.12)";
    g.fill();
  }
  // protected building
  g.fillStyle = "#ffffff"; g.fillRect(CX - 9, CY - 9, 18, 18);
  g.strokeStyle = "#04101f"; g.strokeRect(CX - 9, CY - 9, 18, 18);
  g.fillStyle = "#e8f2ff"; g.font = "700 13px system-ui";
  g.fillText("BUILDING", CX + 15, CY + 22);
  for (const t of state.tracks) drawTrack(g, t, now);
}

radar.addEventListener("click", ev => {
  if (!state) return;
  const rect = radar.getBoundingClientRect();
  const mx = (ev.clientX - rect.left) * 920 / rect.width;
  const my = (ev.clientY - rect.top) * 920 / rect.height;
  let best = null, bestD = 30;
  for (const t of state.tracks) {
    const [x, y] = toPx(t.x_m, t.y_m);
    const d = Math.hypot(x - mx, y - my);
    if (d < bestD) { bestD = d; best = t; }
  }
  selectedId = best ? best.track_id : null;
  renderPanels();
});

/* ---------------- floor canvas ---------------- */
function drawFloor() {
  const c = $("floor"), g = c.getContext("2d");
  g.clearRect(0, 0, 520, 360);
  g.fillStyle = "#071627"; g.fillRect(0, 0, 520, 360);
  if (!state || !state.tiles.length) return;
  const tiles = state.tiles;
  const minX = Math.min(...tiles.map(t => t.center_x_m - t.size_m / 2));
  const maxX = Math.max(...tiles.map(t => t.center_x_m + t.size_m / 2));
  const minY = Math.min(...tiles.map(t => t.center_y_m - t.size_m / 2));
  const maxY = Math.max(...tiles.map(t => t.center_y_m + t.size_m / 2));
  const sx = 500 / (maxX - minX), sy = 320 / (maxY - minY);
  const px = x => 10 + (x - minX) * sx, py = y => 350 - (y - minY) * sy;
  const recent = {};
  for (const s of state.recent_steps) recent[s.tile_id] = s;
  for (const t of tiles) {
    const step = recent[t.tile_id];
    const age = step ? state.sim_time_s - (step.sim_time_s ?? 0) : 999;
    g.fillStyle = !step ? "#0d2138"
      : step.color === "blue"
        ? `rgba(77,163,255,${Math.max(0.25, 1 - age / 25)})`
        : `rgba(255,91,91,${Math.max(0.25, 1 - age / 25)})`;
    g.fillRect(px(t.center_x_m - t.size_m / 2) + 1,
               py(t.center_y_m + t.size_m / 2) + 1,
               t.size_m * sx - 2, t.size_m * sy - 2);
  }
  g.strokeStyle = "#2b6cb0"; g.lineWidth = 2;
  g.strokeRect(px(minX), py(maxY), (maxX - minX) * sx, (maxY - minY) * sy);
  g.fillStyle = "#9db8d4"; g.font = "12px system-ui";
  g.fillText(`smart floor ${tiles.length} tiles · x ${minX}…${maxX} m · y ${minY}…${maxY} m`, 12, 18);
  const last = state.recent_steps[state.recent_steps.length - 1];
  if (last) {
    g.fillStyle = "#fff";
    g.beginPath(); g.arc(px(last.x_m), py(last.y_m), 7, 0, 7); g.fill();
  }
}

/* ---------------- panels ---------------- */
function renderPanels() {
  if (!state) return;
  $("clock").textContent = "T+" + state.sim_time_s.toFixed(1) + "s";
  $("count-detected").textContent = state.counts.detected;
  $("count-friend").textContent = state.counts.friend;
  $("count-unknown").textContent = state.counts.unknown;
  const jam = state.jamming.assessment;
  const badge = $("jam-badge");
  if (jam) {
    badge.textContent = jam.level === "none" ? "RF clear"
      : "RF " + jam.level.toUpperCase();
    badge.className = "badge " + (jam.level === "none" ? "ok"
      : jam.level === "suspected" ? "warn" : "crit");
  }
  // tracks table
  $("tracks").innerHTML = state.tracks.map(t => `
    <tr data-id="${esc(t.track_id)}" class="${t.track_id === selectedId ? "selected" : ""}">
      <td>${esc(t.track_id)}</td><td>${esc(t.kind)}</td>
      <td>${Math.round(t.distance_m)} m</td>
      <td>${t.speed_mps.toFixed(0)} m/s</td>
      <td><span class="zone ${esc(t.zone)}">${esc(t.zone)}</span></td>
      <td class="${t.classification === "friend" ? "blue" : "red"}">${esc(t.classification)}</td>
    </tr>`).join("") || `<tr><td colspan="6" class="small">No tracks in 4 km</td></tr>`;
  for (const row of $("tracks").querySelectorAll("tr[data-id]"))
    row.onclick = () => { selectedId = row.dataset.id; renderPanels(); };
  // detail
  const t = state.tracks.find(x => x.track_id === selectedId);
  $("track-detail").innerHTML = t ? `<dl>
      <dt>ID</dt><dd>${esc(t.track_id)}</dd>
      <dt>Type</dt><dd>${esc(t.kind)} (${esc(t.shape)})</dd>
      <dt>Class</dt><dd class="${t.classification === "friend" ? "blue" : "red"}">${esc(t.classification)}${t.shoe_tag_id ? " · " + esc(t.shoe_tag_id) : ""}</dd>
      <dt>Distance</dt><dd>${t.distance_m.toFixed(0)} m (${esc(t.zone)} zone)</dd>
      <dt>Position</dt><dd>x ${t.x_m.toFixed(0)} m, y ${t.y_m.toFixed(0)} m, alt ${t.altitude_m.toFixed(0)} m</dd>
      <dt>Speed</dt><dd>${t.speed_mps.toFixed(1)} m/s (${(t.speed_mps * 3.6).toFixed(0)} km/h)</dd>
      <dt>Heading</dt><dd>${t.heading_deg.toFixed(0)}° · bearing ${t.bearing_deg.toFixed(0)}°</dd>
      <dt>Source</dt><dd>${esc(t.source)}</dd></dl>`
    : "Click a track on the radar or in the table.";
  // jamming panel
  if (jam) {
    const pct = v => v === null || v === undefined ? "—" : Math.round(v * 100) + "%";
    $("jamming-panel").innerHTML = `
      <div class="kv"><span>Level</span><b>${esc(jam.level)}</b></div>
      <div class="meter"><i style="width:${Math.round(jam.score * 100)}%"></i></div>
      <div class="kv"><span>Score</span><b>${jam.score.toFixed(2)}</b></div>
      <div class="kv"><span>Spectrum / GPS / link</span>
        <b>${pct(jam.spectrum_score)} / ${pct(jam.gps_score)} / ${pct(jam.link_score)}</b></div>
      <div class="kv"><span>Noise rise (max / mean)</span>
        <b>${jam.max_noise_rise_db} dB / ${jam.mean_noise_rise_db} dB</b></div>
      <div class="kv"><span>Interference bearing</span>
        <b>${jam.bearing_deg === null ? "—" : jam.bearing_deg.toFixed(0) + "° (conf " + jam.bearing_confidence.toFixed(2) + ")"}</b></div>
      <div class="kv"><span>Passive RF nodes</span><b>${jam.node_count}</b></div>
      <div class="kv"><span>Simulated source</span>
        <b>${state.jamming.simulated_source_enabled ? "ON (simulation)" : "off"}</b></div>`;
  }
  // events
  const events = filteredEvents ?? state.events;
  $("events").innerHTML = [...events].reverse().slice(0, 120).map(e => `
    <li><span class="t">${e.sim_time_s === null ? "" : "T+" + Number(e.sim_time_s).toFixed(0) + "s"}</span>
      <span class="lvl ${esc(e.level)}">${esc(e.level)}</span>
      <span>${esc(e.message)}</span></li>`).join("")
    || `<li class="small">No events match the filter.</li>`;
  const st = state.event_stats;
  $("event-stats").textContent =
    `${st.total_in_memory} events in memory · seq ${st.last_seq}` +
    (st.path ? ` · persisted to ${st.path}` : " · in-memory only");
  drawFloor();
}

/* ---------------- controls ---------------- */
$("btn-play").onclick = () => {
  playing = !playing;
  $("btn-play").textContent = playing ? "⏸ Pause" : "▶ Play";
  act("/api/control", {action: playing ? "play" : "pause"});
};
$("btn-step").onclick = () => act("/api/control", {action: "step", seconds: 1});
$("btn-reset").onclick = () => { selectedId = null; act("/api/control", {action: "reset"}); };
$("speed").onchange = e => act("/api/control", {action: "speed", speed: Number(e.target.value)});
$("scenario").onchange = e => {
  selectedId = null;
  const s = scenarios.find(x => x.name === e.target.value);
  $("scenario-desc").textContent = s ? s.description : "";
  act("/api/scenario", {name: e.target.value});
};
for (const btn of document.querySelectorAll("[data-spawn]"))
  btn.onclick = () => act("/api/spawn", {kind: btn.dataset.spawn});
$("btn-floorstep").onclick = () => act("/api/step", {
  x_m: Math.random() * 5 - 2.5, y_m: Math.random() * 3 - 1.5,
  pressure: 0.9, shoe_tag_id: Math.random() > 0.5 ? "SHOE-FRIEND-001" : null});
$("btn-jammer").onclick = () => {
  const on = state && state.jamming.simulated_source_enabled;
  act("/api/jamming", {enabled: !on});
};

function filterParams() {
  const p = new URLSearchParams();
  if ($("filter-level").value) p.set("level", $("filter-level").value);
  if ($("filter-category").value) p.set("category", $("filter-category").value);
  if ($("filter-text").value.trim()) p.set("q", $("filter-text").value.trim());
  return p;
}
async function applyFilters() {
  const p = filterParams();
  filteredEvents = [...p.keys()].length
    ? (await api("/api/events?limit=300&" + p)).events : null;
  renderPanels();
}
for (const id of ["filter-level", "filter-category", "filter-text"])
  $(id).addEventListener("input", () => applyFilters().catch(console.warn));
$("export-json").onclick = () =>
  window.location = "/api/events/export?format=json&" + filterParams();
$("export-csv").onclick = () =>
  window.location = "/api/events/export?format=csv&" + filterParams();

/* ---------------- main loop ---------------- */
async function refresh() {
  try {
    state = await api("/api/state");
    if (filteredEvents !== null) await applyFilters();
    renderPanels();
  } catch (e) { console.warn("state poll failed", e); }
}
async function init() {
  scenarios = (await api("/api/scenarios")).scenarios;
  $("scenario").innerHTML = scenarios.map(s =>
    `<option value="${esc(s.name)}">${esc(s.title)}</option>`).join("");
  await refresh();
  if (state) {
    $("scenario").value = state.scenario.name;
    $("scenario-desc").textContent = state.scenario.description;
    playing = state.playing;
    $("btn-play").textContent = playing ? "⏸ Pause" : "▶ Play";
    $("speed").value = String(state.speed);
  }
  setInterval(refresh, 300);
  const loop = now => { drawRadar(now); requestAnimationFrame(loop); };
  requestAnimationFrame(loop);
}
init().catch(console.error);
