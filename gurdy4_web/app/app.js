// Gurdy 4.0 web UI: polls /api/state, draws the lab4_air map, chat, E-STOP, hold-to-talk (only with the speech service).
"use strict";
const token = (location.hash.match(/token=([^&]+)/) || [])[1] || "";
const H = { "Content-Type": "application/json", "X-Token": token };
let since = 0, MAP = null, ST = null, VOICE = false, SPEAK = false, firstPoll = true;
const sayQueue = [];
const $ = (id) => document.getElementById(id);

async function api(path, body) {
  const r = await fetch(path, { method: body === undefined ? "GET" : "POST", headers: H,
                                body: body === undefined ? undefined : (body instanceof Blob ? body : JSON.stringify(body)) });
  if (!r.ok) throw new Error((await r.text()) || r.status);
  return (r.headers.get("Content-Type") || "").includes("json") ? r.json() : r.blob();
}

function addMsg(m) {
  const d = document.createElement("div");
  d.className = "msg " + m.role;
  d.textContent = m.text;
  if (m.tag || m.confidence !== undefined) {
    const s = document.createElement("small");
    s.textContent = [m.tag, m.confidence !== undefined ? "heard " + Math.round(m.confidence * 100) + " %" : ""].filter(Boolean).join(" · ");
    d.appendChild(s);
  }
  $("chat").appendChild(d);
  $("chat").scrollTop = $("chat").scrollHeight;
}

function css(v) { return getComputedStyle(document.documentElement).getPropertyValue(v).trim(); }

function draw() {
  if (!MAP || !ST) return;
  const c = $("map"), g = c.getContext("2d"), W = c.width;
  const [x0, x1, y0, y1] = MAP.bounds, pad = 16, s = (W - 2 * pad) / Math.max(x1 - x0, y1 - y0);
  const P = (x, y) => [pad + (x - x0) * s, W - pad - (y - y0) * s];   // y up
  g.clearRect(0, 0, W, W);
  g.font = "12px system-ui"; g.lineWidth = 1;
  for (const [name, [a, b, cc, d]] of Object.entries(MAP.rooms)) {
    const [px, py] = P(a, d), w = (cc - a) * s, h = (d - b) * s;
    g.fillStyle = ST.avoid.includes(name) ? css("--avoid") : css("--room"); g.fillRect(px, py, w, h);
    g.strokeStyle = ST.avoid.includes(name) ? css("--stop") : css("--line"); g.strokeRect(px, py, w, h);
    g.fillStyle = css("--muted"); g.fillText(name + (ST.avoid.includes(name) ? " (avoided)" : ""), px + 6, py + 16);
  }
  for (const h of MAP.floor_holes || []) { const r = h.rect || h; if (r.length === 4) { const [px, py] = P(r[0], r[3]);
    g.fillStyle = "#555"; g.fillRect(px, py, (r[2] - r[0]) * s, (r[3] - r[1]) * s); g.fillStyle = css("--muted"); g.fillText("trench", px + 2, py - 3); } }
  for (const sp of MAP.landing_spots) {
    g.strokeStyle = "#f9a825"; g.lineWidth = 2;
    if (sp.rect) { const [px, py] = P(sp.rect[0], sp.rect[3]); g.strokeRect(px, py, (sp.rect[2] - sp.rect[0]) * s, (sp.rect[3] - sp.rect[1]) * s);
      g.fillStyle = css("--muted"); g.fillText(sp.name + " " + sp.top + " m", px + 3, py + 13); }
    else { const [px, py] = P(sp.x, sp.y); g.beginPath(); g.arc(px, py, 6, 0, 7); g.stroke(); }
    g.lineWidth = 1;
  }
  const col = { red: "#d32f2f", blue: "#1e63d6", green: "#2e9d3a", yellow: "#e0b400", orange: "#f57c00" };
  for (const o of MAP.objects) {
    const [px, py] = P(o.x, o.y), fp = o.footprint || {};
    g.fillStyle = col[o.color] || "#8d6e63";
    if (fp.shape === "cyl") { g.beginPath(); g.arc(px, py, Math.max(3, fp.r * s), 0, 7); g.fill(); }
    else { const sz = (fp.size || [0.1, 0.1]).map((v) => Math.max(5, v * s)); g.fillRect(px - sz[0] / 2, py - sz[1] / 2, sz[0], sz[1]); }
    g.fillStyle = css("--ink"); g.fillText(o.name.replace(/_/g, " "), px + 8, py + 4);
  }
  const people = MAP.people.map((p) => [p.x, p.y, p.name]);
  for (const r of ST.reported_people) for (const q of r.points) people.push([q[0], q[1], "reported person"]);
  for (const [x, y, n] of people) {
    const [px, py] = P(x, y);
    g.fillStyle = css("--nofly"); g.beginPath(); g.arc(px, py, MAP.no_fly_radius_m * s, 0, 7); g.fill();
    g.fillStyle = css("--stop"); g.beginPath(); g.arc(px, py, 6, 0, 7); g.fill(); g.fillText(n, px + 8, py - 8);
  }
  for (const l of ST.route) {
    const [a, b] = [P(...l.from), P(...l.to)];
    g.strokeStyle = l.mode === "fly" ? css("--fly") : css("--walk"); g.lineWidth = 4;
    g.setLineDash(l.mode === "fly" ? [10, 6] : []); g.beginPath(); g.moveTo(...a); g.lineTo(...b); g.stroke();
  }
  g.setLineDash([]); g.lineWidth = 1;
  const [rx, ry] = P(ST.x, ST.y);
  g.fillStyle = ST.flying ? css("--fly") : css("--walk"); g.strokeStyle = "#fff"; g.lineWidth = 2;
  if (ST.flying) { for (const [dx, dy] of [[-1, -1], [1, -1], [-1, 1], [1, 1]]) { g.beginPath(); g.arc(rx + dx * 9, ry + dy * 9, 6, 0, 7); g.fill(); g.stroke(); } }
  else { g.beginPath(); g.rect(rx - 9, ry - 9, 18, 18); g.fill(); g.stroke(); }
  g.fillStyle = css("--ink"); g.fillText(ST.flying ? "Gurdy (flying)" : "Gurdy (walking)", rx + 14, ry - 12);
}

function status(st) {
  $("s-mode").textContent = st.mode + (st.mode === "walking" && st.walk === "teleport" ? " (teleported: no gait in this run)" : "")
                           + (st.busy ? " · busy" : "");
  $("s-bat").textContent = st.battery_pct.toFixed(0) + " %";
  $("s-alt").textContent = st.z.toFixed(2) + " m (cap " + st.cap_m + " m)";
  $("s-claw").textContent = st.claw;
  $("s-pos").textContent = st.x.toFixed(2) + ", " + st.y.toFixed(2);
  const top = Math.max(MAP ? MAP.ceiling_m : 2.5, st.cap_m + 0.2);
  $("altfill").style.height = Math.min(100, 100 * st.z / top) + "%";
  $("altcap").style.bottom = (100 * st.cap_m / top) + "%";
  $("altlbl").textContent = st.z.toFixed(1);
}

async function poll() {
  try {
    const r = await api("/api/state?since=" + since);
    MAP = r.map; ST = r.status;
    for (const m of r.chat) {
      addMsg(m); since = Math.max(since, m.seq);
      if (!firstPoll && m.role === "robot") speak(m.text);      // only replies that arrive while the page is open
    }
    firstPoll = false;
    status(ST); draw();
    $("sim").textContent = ST.backend === "gazebo" ? "Gazebo robot (ROS 2 stack) · live pose" : "offline numpy robot · not Gazebo";
    $("campanel").hidden = !ST.camera;
    if (ST.camera) camTick();
    VOICE = r.voice;
    $("mic").disabled = !r.voice;
    $("speak").disabled = !r.voice;
    $("voice-note").textContent = r.voice ? "Voice on: hold the mic button and speak (\"stop\" always stops)."
                                          : "Voice off: " + (r.voice_note || "no speech service") + ". Text chat works.";
  } catch (e) { $("voice-note").textContent = "Not connected: " + e.message; }
  setTimeout(poll, 300);
}

$("form").addEventListener("submit", async (e) => {
  e.preventDefault();
  const t = $("text").value.trim(); if (!t) return;
  $("text").value = "";
  try { await api("/api/say", { text: t }); } catch (err) { addMsg({ role: "system", text: "send failed: " + err.message }); }
});
$("estop").addEventListener("click", () => api("/api/estop", {}).catch((e) => addMsg({ role: "system", text: "E-STOP failed: " + e.message })));

// camera panel (Gazebo belly camera when cameras are on): one frame at a time, about 2 per second
let camBusy = false, camLast = 0;
async function camTick() {
  if (camBusy || Date.now() - camLast < 500) return;
  camBusy = true; camLast = Date.now();
  try {
    const b = await api("/api/camera.png");
    const old = $("cam").src; $("cam").src = URL.createObjectURL(b); if (old) URL.revokeObjectURL(old);
  } catch (e) { /* no frame yet */ }
  camBusy = false;
}

// spoken replies (Piper via /api/tts), one at a time, only while the toggle is on
async function speak(text) {
  if (!SPEAK || !VOICE || !text) return;
  sayQueue.push(text);
  if (sayQueue.length > 1) return;
  while (sayQueue.length) {
    try {
      const wav = await api("/api/tts", { text: sayQueue[0] });
      const a = new Audio(URL.createObjectURL(wav));
      await new Promise((res) => { a.onended = res; a.onerror = res; a.play().catch(res); });
    } catch (e) { /* voice off: text stays */ }
    sayQueue.shift();
  }
}
$("speak").addEventListener("click", () => {
  SPEAK = !SPEAK;
  $("speak").setAttribute("aria-pressed", String(SPEAK));
  $("speak").textContent = SPEAK ? "🔊 Replies" : "🔇 Replies";
});

let rec = null, chunks = [];
async function micDown() {
  if ($("mic").disabled || rec) return;
  const stream = await navigator.mediaDevices.getUserMedia({ audio: true });
  rec = new MediaRecorder(stream); chunks = [];
  rec.ondataavailable = (e) => chunks.push(e.data);
  rec.onstop = async () => { stream.getTracks().forEach((t) => t.stop()); const b = new Blob(chunks, { type: rec.mimeType }); rec = null;
    try { await api("/api/voice", b); } catch (e) { addMsg({ role: "system", text: "voice failed: " + e.message }); } };
  rec.start();
}
function micUp() { if (rec && rec.state === "recording") rec.stop(); }
$("mic").addEventListener("pointerdown", micDown);
$("mic").addEventListener("pointerup", micUp);
$("mic").addEventListener("pointerleave", micUp);
poll();
