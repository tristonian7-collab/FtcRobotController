// Team Dashboard: Panels plugin frontend (plain JS, no build step).
//
// Panels loads this file (gzipped by TeamCode's gzipDashboardWeb task) as an ES module and calls
// its default export:
//   default("Manager")                 -> the Manager class (one instance per browser tab)
//   default(widgetId, target, props)   -> render widget `widgetId` into DOM element `target`;
//                                         props = { manager, info }
// Robot -> browser feeds (see DashboardBridge.java): "pose", "routeStatus", "views".
// Browser -> robot commands: "play", "stop", "setPose" (data = JSON string).

const PLUGIN_ID = "org.firstinspires.ftc.teamcode.telemetry.dashboard";
const FEEDS = ["pose", "routeStatus", "views"];

// ------------------------------------------------------------------------------------ manager

/** Same shape as the Panels core state store (the host's dev reload touches data/callbacks). */
class Store {
  constructor(id) { this.id = id; this.data = {}; }
  ensureExists(k) { return this.data[k] || (this.data[k] = { value: null, callbacks: [] }); }
  update(k, v) {
    const e = this.ensureExists(k);
    e.value = v;
    e.callbacks.slice().forEach((cb) => { try { cb(v); } catch (err) { console.error(`[${PLUGIN_ID}]`, err); } });
  }
  get(k) { return this.ensureExists(k).value; }
  /** Subscribes; calls back now if a value exists. Returns an unsubscribe function. */
  onChange(k, cb) {
    const e = this.ensureExists(k);
    e.callbacks.push(cb);
    if (e.value != null) cb(e.value);
    return () => { const i = e.callbacks.indexOf(cb); if (i >= 0) e.callbacks.splice(i, 1); };
  }
  mutate(k, f) { this.update(k, f(this.get(k))); }
}

class Manager {
  constructor(socket, config, settings, notifications) {
    this.socket = socket;
    this.config = config;
    this.settings = settings;
    this.notifications = notifications;
    this.state = new Store(socket && socket.id);
  }
  onInit() {
    for (const t of FEEDS) this.socket.addMessageHandler(t, (d) => this.state.update(t, d));
  }
  /** Sends a command to the robot. Data always goes as a JSON string. */
  send(type, obj) {
    this.socket.sendMessage(type, typeof obj === "string" ? obj : JSON.stringify(obj == null ? {} : obj));
  }
  static async getNewVersion() { return ""; }
}

// ------------------------------------------------------------------------------------ helpers

const CSS = `
.tdp{--ink:currentColor;--soft:rgba(128,128,128,.95);--line:rgba(128,128,128,.35);--panel:rgba(128,128,128,.12);
  --foam:rgba(128,128,128,.22);--seam:rgba(128,128,128,.55);--gold:#f2b51e;--red:#e0342a;--blue:#2f6fd6;--teal:#3cc4b8;--ok:#4cd38a;
  font:13px/1.4 system-ui,sans-serif;width:100%;height:100%;overflow:auto;box-sizing:border-box;container-type:inline-size}
.tdp *{box-sizing:border-box;min-width:0}
.tdp .muted{color:var(--soft)}
.tdp table{border-collapse:collapse;width:100%}
.tdp td{padding:2px 6px;vertical-align:top;border-bottom:1px solid var(--line)}
.tdp td.k{color:var(--soft);white-space:nowrap;width:1%}
.tdp td.v{font-family:ui-monospace,Consolas,monospace;white-space:pre-wrap}
.tdp .stale{color:var(--gold);font-size:12px;margin:2px 0 6px}
.tdp .btn{min-height:30px;padding:0 10px;border-radius:6px;border:1px solid var(--line);background:var(--panel);color:inherit;cursor:pointer;font:inherit;font-weight:600}
.tdp .btn.main{background:var(--gold);border-color:var(--gold);color:#121418}
.tdp .btn.stop{background:var(--red);border-color:var(--red);color:#fff}
.tdp .btn:disabled{opacity:.5;cursor:default}
.tdp input,.tdp select{font:inherit;color:inherit}
.tdp-rp{display:grid;grid-template-columns:minmax(250px,330px) minmax(0,1fr);gap:10px;height:100%;min-height:420px}
@container (max-width:640px){.tdp-rp{grid-template-columns:minmax(0,1fr);height:auto}}
.tdp-rp .left{overflow-y:auto;display:flex;flex-direction:column;gap:8px;padding-right:4px}
.tdp-rp .right{display:flex;flex-direction:column;gap:6px;min-height:0}
.tdp-rp svg.field{flex:1 1 auto;min-height:280px;width:100%;display:block;touch-action:none;user-select:none}
.tdp-rp .card{background:var(--panel);border:2px solid transparent;border-radius:8px;padding:6px 8px;display:grid;gap:5px}
.tdp-rp .card.sel{border-color:var(--gold)}
.tdp-rp .card .h{display:flex;justify-content:space-between;align-items:center;gap:6px}
.tdp-rp .card .h b{cursor:pointer}
.tdp-rp .card .h span{font:600 11px ui-monospace,monospace;color:var(--soft)}
.tdp-rp .xy{display:grid;grid-template-columns:36px minmax(0,1fr) minmax(0,1fr);gap:4px;align-items:center}
.tdp-rp .hd{display:grid;grid-template-columns:minmax(0,1fr) minmax(0,1fr);gap:4px;align-items:center}
.tdp-rp .hd label{display:grid;gap:1px}
.tdp-rp small{font-size:11px;color:var(--soft)}
.tdp-rp .card input[type=number]{width:100%;min-height:28px;font:600 13px ui-monospace,monospace;border-radius:5px;border:1px solid var(--line);background:transparent;padding:0 6px}
.tdp-rp .card select{min-height:28px;border-radius:5px;border:1px solid var(--line);background:transparent;padding:0 4px}
.tdp-rp .card select option{color:#121418}
.tdp-rp .te{display:flex;align-items:center;gap:6px;font-size:11px;color:var(--soft)}
.tdp-rp .te input{flex:1;accent-color:var(--gold)}
.tdp-rp details{border-top:1px solid var(--line);padding-top:6px}
.tdp-rp summary{font-weight:600;cursor:pointer}
.tdp-rp .row{display:flex;flex-wrap:wrap;gap:6px;align-items:center;margin-top:6px}
.tdp-rp .num{width:70px;min-height:28px;border-radius:5px;border:1px solid var(--line);background:transparent;padding:0 6px}
.tdp-rp pre{margin:6px 0 0;background:#121418;color:#e9ecf1;border-radius:8px;padding:8px;font:11.5px/1.45 ui-monospace,monospace;overflow-x:auto}
.tdp-rp .handle,.tdp-rp .knob{cursor:grab}
.tdp-rp .tag{font:600 9px system-ui,sans-serif}
.tdp-rp .tick{font:500 8.5px ui-monospace,monospace}
.tdp-rp .bar{display:flex;align-items:center;gap:8px;flex-wrap:wrap}
.tdp-rp .bar input[type=range]{flex:1 1 140px;accent-color:var(--gold)}
.tdp-rp .robot{padding:6px 8px;border-radius:8px;background:var(--panel);display:grid;gap:4px}
.tdp-rp .state{font-weight:700}
.tdp-rp .state.ready{color:var(--ok)}.tdp-rp .state.playing{color:var(--gold)}.tdp-rp .state.off{color:var(--soft)}.tdp-rp .state.err{color:var(--red)}
.tdp-rp .status{padding:5px 8px;border-radius:8px;font-weight:600}
.tdp-rp .status.ok{background:rgba(76,211,138,.15);color:var(--ok)}
.tdp-rp .status.bad{background:rgba(224,52,42,.15);color:#ff8a82}
.tdp-rp .status ul{margin:2px 0 0;padding-left:18px;font-weight:500}
.tdp-rp .stats{display:flex;flex-wrap:wrap;gap:4px 16px;font-size:11px;color:var(--soft)}
.tdp-rp .stats strong{font-size:15px;display:block;color:var(--ink)}
`;

function ensureStyle() {
  if (document.getElementById("tdp-style")) return;
  const s = document.createElement("style");
  s.id = "tdp-style";
  s.textContent = CSS;
  document.head.appendChild(s);
}

/**
 * Mounts a widget. The host cannot unmount plain-JS widgets, so cleanups run once the root
 * element has left the page.
 */
function mount(target, build) {
  ensureStyle();
  const root = document.createElement("div");
  root.className = "tdp";
  target.appendChild(root);
  const cleanups = [];
  try {
    build(root, (f) => cleanups.push(f));
  } catch (err) {
    console.error(`[${PLUGIN_ID}]`, err);
    root.textContent = "Widget error: " + err.message;
  }
  let seen = false;
  const timer = setInterval(() => {
    if (root.isConnected) { seen = true; return; }
    if (!seen) return;
    clearInterval(timer);
    cleanups.forEach((f) => { try { f(); } catch (e) { /* ignore */ } });
  }, 1500);
}

const esc = (s) => String(s == null ? "" : s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));

// ------------------------------------------------------------------------------------ view mirrors

const VIEW_HINT = {
  State: "shooters, gates, intake, drive powers",
  Vision: "hive fingerprint (los / brg / yaw), status light, camera",
  Odometer: "tile, field position, raw Pinpoint, IMU",
  Controller: "gamepad 1 inputs",
  Commands: "last executed commands",
};

function viewWidget(name) {
  return (root, onCleanup, manager) => {
    root.innerHTML = `<div class="muted">${esc(name)}: ${esc(VIEW_HINT[name] || "")}</div><div class="stale"></div><table></table>`;
    const table = root.querySelector("table"), stale = root.querySelector(".stale");
    let lastAt = 0;
    const render = (views) => {
      const lines = views && views[name];
      lastAt = Date.now();
      if (!lines) { table.innerHTML = `<tr><td class="muted">No ${esc(name)} data in this OpMode.</td></tr>`; return; }
      if (!lines.length) { table.innerHTML = `<tr><td class="muted">(empty)</td></tr>`; return; }
      table.innerHTML = lines.map((l) => l.k
        ? `<tr><td class="k">${esc(l.k)}</td><td class="v">${esc(l.v)}</td></tr>`
        : `<tr><td class="v" colspan="2">${esc(l.v)}</td></tr>`).join("");
    };
    const tick = () => {
      const age = lastAt ? (Date.now() - lastAt) / 1000 : Infinity;
      stale.textContent = age > 2 ? (lastAt ? `Not updating (${age.toFixed(0)} s old): no OpMode using RobotTelemetry is running.`
        : "Waiting for data: run an OpMode that uses RobotTelemetry.") : "";
    };
    if (!manager) { table.innerHTML = `<tr><td class="muted">Not connected.</td></tr>`; return; }
    onCleanup(manager.state.onChange("views", render));
    const iv = setInterval(tick, 1000); tick();
    onCleanup(() => clearInterval(iv));
  };
}

// ------------------------------------------------------------------------------------ route planner
// Port of route-planner.html: same field model, legs, heading rules and collision checks, plus the
// live robot pose and Play / Stop that drive the robot (OpMode "Dashboard: Route Player").

function routePlanner(root, onCleanup, manager) {
  const F = 365.75, T = F / 6, MID = F / 2, HW = 125.65, HD = 98.95, BAR = 4, MAXLEGS = 10;
  const KEY = "tdp-route-planner-v1";
  const hv = { x0: MID - HW / 2, x1: MID + HW / 2, y0: MID - HD / 2, y1: MID + HD / 2 };
  const bars = [
    [[hv.x0, hv.y0], [hv.x0 + BAR, hv.y0], [hv.x0 + BAR, hv.y1], [hv.x0, hv.y1]],
    [[hv.x1 - BAR, hv.y0], [hv.x1, hv.y0], [hv.x1, hv.y1], [hv.x1 - BAR, hv.y1]],
  ];
  const fy = (y) => F - y;
  const cols = "ABCDEF";
  const tile = (x, y) => cols[Math.min(5, Math.max(0, Math.floor(x / T)))] + (Math.min(5, Math.max(0, Math.floor(y / T))) + 1);
  const f1 = (v) => (Math.round(v * 10) / 10).toFixed(1);
  const nd = (h) => ((Math.round(h) % 360) + 360) % 360;
  const tc = (i) => (i + 0.5) * T;
  const RAD = Math.PI / 180;
  const wrap = (d) => ((d % 360) + 540) % 360 - 180;
  const clone = (o) => JSON.parse(JSON.stringify(o));

  const leg = (e, mode, hs, he, c, te) => ({ type: c ? "curve" : "line", c: c || null, e, mode: mode === "tangent" ? "tangent" : "set", hs, he: he == null ? hs : he, te: te == null ? 1 : te });
  const fixLeg = (L) => { if (L.mode !== "tangent") L.mode = "set"; if (L.he == null) L.he = L.hs; if (!L.te) L.te = 1; return L; };
  const presets = {
    "Part 1: C1 → A1": { start: [152.4, 22.9], h0: 90, legs: [
      leg([152.4, 91.4], "set", 90), leg([35, 91.4], "set", 90), leg([35, 22.9], "set", 90, 270, null, 0.7)] },
    "Part 2: A1 → C6 → A5": { start: [35, 22.9], h0: 270, legs: [
      leg([35, 91.4], "set", 270), leg([152.4, 91.4], "set", 270, 90, null, 0.8), leg([148, 300], "set", 90),
      leg([148, 330], "set", 90, 270), leg([22.9, 274.3], "set", 270)] },
    "Single leg": { start: [152.4, 22.9], h0: 90, legs: [leg([152.4, 91.4], "set", 90)] },
    "One curve": { start: [91.4, 91.4], h0: 90, legs: [leg([274.3, 274.3], "tangent", 0, 0, [91.4, 274.3])] },
  };
  let S = { u: 0, sel: 0, rw: 45.7, rl: 45.7, snap: "1", band: true, ghosts: true, maxPower: 0.5, runAnyway: false, trail: true,
    start: [152.4, 22.9], h0: 90, legs: [leg([152.4, 91.4], "set", 90)] };
  try {
    const d = JSON.parse(localStorage.getItem(KEY) || "null");
    if (d && Array.isArray(d.legs) && d.legs.length && d.start) S = Object.assign(S, d);
  } catch (e) { /* ignore */ }
  S.legs.forEach(fixLeg);

  root.innerHTML = `<div class="tdp-rp">
  <section class="left">
    <div class="robot">
      <div><span class="muted">Robot:</span> <span class="state off" data-id="rState">no Route Player</span></div>
      <div class="muted" data-id="rText">Start "Dashboard: Route Player" on the Driver Station.</div>
      <div class="bar">
        <button class="btn main" type="button" data-id="play">Play on robot</button>
        <button class="btn stop" type="button" data-id="stop">Stop</button>
      </div>
      <div class="bar"><small>Speed cap</small><input type="range" min="0.1" max="1" step="0.05" data-id="maxPower"><span data-id="mpOut"></span></div>
      <div class="bar">
        <button class="btn" type="button" data-id="here" title="Tell the robot it is standing at the Start pose below">Robot is at Start</button>
        <button class="btn" type="button" data-id="fromRobot" title="Copy the robot's live pose into Start">Start = robot pose</button>
      </div>
      <label class="muted"><input type="checkbox" data-id="runAnyway"> Run even if the plan collides</label>
    </div>
    <div data-id="legs"></div>
    <button class="btn" type="button" data-id="addLeg">Add leg</button>
    <p class="muted" style="margin:0">cm from the A1 corner, degrees (0 = toward blue, CCW +). Drag dots on the field; yellow knobs set the selected leg's facing. Arrow keys nudge a focused dot 1 cm (Shift 10).</p>
    <details><summary>Robot size</summary>
      <div class="row"><button class="btn" type="button" data-id="szStart">45.7 × 45.7</button><button class="btn" type="button" data-id="szMax">45.7 × 61.0</button></div>
      <div class="row"><label>W <input class="num" type="number" data-id="rw" step="0.1" min="10" max="61"></label><label>L <input class="num" type="number" data-id="rl" step="0.1" min="10" max="61"></label></div>
    </details>
    <details><summary>Options and presets</summary>
      <div class="row"><select data-id="snap"><option value="1">Snap to 1 cm</option><option value="tile">Snap to tile centers</option><option value="0">No snapping</option></select></div>
      <div class="row"><label><input type="checkbox" data-id="showBand"> Robot band</label><label><input type="checkbox" data-id="showGhost"> Facing markers</label><label><input type="checkbox" data-id="showTrail"> Robot trail</label>
        <button class="btn" type="button" data-id="clearTrail">Clear trail</button></div>
      <div class="row" data-id="presets"></div>
    </details>
    <details><summary>Java code (Route)</summary>
      <div class="row"><button class="btn" type="button" data-id="copy">Copy</button><span class="muted">for a RouteRunner auto (see RouteExampleAuto)</span></div>
      <pre data-id="code"></pre>
    </details>
  </section>
  <section class="right">
    <svg class="field" viewBox="-36 -10 412 414" preserveAspectRatio="xMidYMid meet" role="img" aria-label="Field"></svg>
    <div class="bar">
      <button class="btn" type="button" data-id="preview">Preview</button>
      <input type="range" data-id="tSlider" min="0" max="1" step="0.001" value="0" aria-label="Preview position along the route">
      <span data-id="tOut" class="muted"></span>
    </div>
    <div data-id="status" class="status ok"></div>
    <div class="muted" data-id="turns"></div>
    <div class="stats">
      <div><strong data-id="lenOut">0 cm</strong>route length</div>
      <div><strong data-id="liveOut">--</strong>robot (cm)</div>
      <div><strong data-id="liveHead">--</strong>robot heading</div>
      <div><strong data-id="liveTile">--</strong>robot tile</div>
      <div><strong data-id="poseOut">0, 0</strong>preview at</div>
    </div>
  </section>
</div>`;

  const $ = (id) => root.querySelector(`[data-id="${id}"]`);
  const svg = root.querySelector("svg.field");
  const legsEl = $("legs");

  const legStart = (i) => (i === 0 ? S.start : S.legs[i - 1].e);
  const ctrl = (i) => { const L = S.legs[i], s = legStart(i); return L.type === "curve" && L.c ? L.c : [(s[0] + L.e[0]) / 2, (s[1] + L.e[1]) / 2]; };
  const bez = (s, c, e, t) => {
    const a = [s[0] + (c[0] - s[0]) * t, s[1] + (c[1] - s[1]) * t], b = [c[0] + (e[0] - c[0]) * t, c[1] + (e[1] - c[1]) * t];
    return { a, b, q: [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t], d: [b[0] - a[0], b[1] - a[1]] };
  };
  const headAt = (L, t, d) => {
    if (L.mode === "tangent") return Math.hypot(d[0], d[1]) < 1e-6 ? 0 : Math.atan2(d[1], d[0]) / RAD;
    return L.hs + wrap(L.he - L.hs) * Math.min(1, t / L.te);
  };
  const box = (q, h) => {
    const fx = Math.cos(h * RAD), fyv = Math.sin(h * RAD), L = S.rl / 2, W = S.rw / 2;
    return [[1, 1], [1, -1], [-1, -1], [-1, 1]].map(([a, b]) => [q[0] + fx * L * a - fyv * W * b, q[1] + fyv * L * a + fx * W * b]);
  };
  const sat = (A, B) => {
    for (const P of [A, B]) for (let i = 0; i < 4; i++) {
      const p1 = P[i], p2 = P[(i + 1) % 4], ax = [p2[1] - p1[1], p1[0] - p2[0]];
      const pr = (Q) => Q.map((v) => v[0] * ax[0] + v[1] * ax[1]);
      const a = pr(A), b = pr(B);
      if (Math.max(...a) <= Math.min(...b) || Math.max(...b) <= Math.min(...a)) return false;
    }
    return true;
  };
  const check = (c) => {
    const w = [];
    if (c.some((v) => v[0] < -0.01 || v[1] < -0.01 || v[0] > F + 0.01 || v[1] > F + 0.01)) w.push("wall");
    if (c.some((v) => v[0] > MID + 0.01)) w.push("blue");
    if (bars.some((b) => sat(c, b))) w.push("hive");
    return w;
  };
  const poly = (c) => c.map((v) => v[0].toFixed(1) + "," + fy(v[1]).toFixed(1)).join(" ");

  // ---------- static field ----------
  let base = `<rect x="0" y="0" width="${F}" height="${F}" fill="var(--foam)"/>`;
  base += `<rect x="0" y="0" width="${MID}" height="${F}" fill="#e0342a" opacity=".07"/><rect x="${MID}" y="0" width="${MID}" height="${F}" fill="#2f6fd6" opacity=".07"/>`;
  for (let i = 1; i < 6; i++) base += `<line x1="${i * T}" y1="0" x2="${i * T}" y2="${F}" stroke="var(--seam)"/><line x1="0" y1="${i * T}" x2="${F}" y2="${i * T}" stroke="var(--seam)"/>`;
  base += `<line x1="${MID}" y1="0" x2="${MID}" y2="${F}" stroke="currentColor" stroke-width="1.2" stroke-dasharray="6 5" opacity=".5"/>`;
  base += `<rect x="${hv.x0}" y="${fy(hv.y1)}" width="${HW / 2}" height="${HD}" fill="#e0342a" opacity=".22"/><rect x="${MID}" y="${fy(hv.y1)}" width="${HW / 2}" height="${HD}" fill="#2f6fd6" opacity=".22"/>`;
  bars.forEach((b) => (base += `<polygon points="${poly(b)}" fill="currentColor"/>`));
  base += `<rect x="4.8" y="${fy(10)}" width="58.4" height="5.1" fill="#f2b51e"/><rect x="${F - 63.2}" y="4.9" width="58.4" height="5.1" fill="#f2b51e"/>`;
  base += `<rect x="0" y="${fy(302.3)}" width="27.9" height="58.4" fill="#e0342a" opacity=".25"/><rect x="${F - 27.9}" y="${fy(121.9)}" width="27.9" height="58.4" fill="#2f6fd6" opacity=".25"/>`;
  for (let c = 0; c < 6; c++) for (let r = 1; r <= 6; r++) base += `<text x="${c * T + 3.5}" y="${fy((r - 1) * T) - 3.5}" class="tag" fill="currentColor" opacity=".45">${cols[c]}${r}</text>`;
  base += `<rect x="0" y="0" width="${F}" height="${F}" fill="none" stroke="currentColor" stroke-width="2.5"/>`;
  for (let v = 0; v <= 360; v += 10) {
    const big = v % 50 === 0, len = big ? 7 : 3.5, sw = big ? 1.2 : 0.7;
    base += `<line x1="${v}" y1="${F}" x2="${v}" y2="${F + len}" stroke="currentColor" stroke-width="${sw}"/><line x1="0" y1="${fy(v)}" x2="${-len}" y2="${fy(v)}" stroke="currentColor" stroke-width="${sw}"/>`;
    if (big) base += `<text x="${v}" y="${F + 16}" text-anchor="middle" class="tick" fill="var(--soft)">${v}</text><text x="-9" y="${fy(v) + 3}" text-anchor="end" class="tick" fill="var(--soft)">${v}</text>`;
  }
  base += `<text x="${MID}" y="${F + 28}" text-anchor="middle" class="tag" fill="var(--soft)">x (cm) · AUDIENCE SIDE</text>`;
  base += `<text x="-30" y="${MID}" text-anchor="middle" class="tag" fill="var(--soft)" transform="rotate(-90 -30 ${MID})">y (cm) · RED WALL</text>`;
  svg.innerHTML = `<g>${base}</g><g data-dyn="1"></g><g data-live="1"></g>`;
  const dyn = svg.querySelector("[data-dyn]");
  const liveG = svg.querySelector("[data-live]");

  // ---------- simulation ----------
  function simulate() {
    const N = 60, out = [], turns = [];
    let prevH = S.h0, total = 0;
    S.legs.forEach((L, i) => {
      const s = legStart(i), c = ctrl(i), e = L.e;
      const first = bez(s, c, e, 0), h0 = headAt(L, 0, first.d), dh = wrap(h0 - prevH);
      if (Math.abs(dh) > 0.5) {
        turns.push({ leg: i, deg: dh });
        const steps = Math.max(2, Math.ceil(Math.abs(dh) / 6));
        for (let k = 0; k <= steps; k++) { const h = prevH + (dh * k) / steps, cc = box(s, h); out.push({ leg: i, t: 0, q: s, h, c: cc, why: check(cc), turn: true }); }
      }
      let prevQ = s;
      for (let k = 0; k <= N; k++) {
        const t = k / N, b = bez(s, c, e, t), h = headAt(L, t, b.d), cc = box(b.q, h);
        total += Math.hypot(b.q[0] - prevQ[0], b.q[1] - prevQ[1]); prevQ = b.q;
        out.push({ leg: i, t, q: b.q, h, c: cc, why: check(cc), turn: false, dist: total });
        prevH = h;
      }
    });
    return { poses: out, turns, total };
  }
  let sim = simulate();
  const collides = () => sim.poses.some((o) => o.why.length);

  function posAt(u) {
    const P = sim.poses; if (!P.length) return null;
    const target = u * (sim.total || 1);
    let best = P[0];
    for (const o of P) { if (o.turn) continue; best = o; if (o.dist >= target) break; }
    return best;
  }

  let saveT = 0;
  function save() {
    clearTimeout(saveT);
    saveT = setTimeout(() => { try { const c = clone(S); delete c.u; localStorage.setItem(KEY, JSON.stringify(c)); } catch (e) { /* ignore */ } }, 300);
  }

  function draw(skipPanel) {
    sim = simulate();
    const P = sim.poses;
    let g = "";
    if (S.band) {
      g += `<g opacity=".28">${P.filter((o) => !o.why.length).map((o) => `<polygon points="${poly(o.c)}" fill="#f2b51e"/>`).join("")}</g>`;
      g += `<g opacity=".5">${P.filter((o) => o.why.length).map((o) => `<polygon points="${poly(o.c)}" fill="#e0342a"/>`).join("")}</g>`;
    }
    if (S.ghosts) {
      P.forEach((o, i) => {
        if (o.turn ? i % 4 : Math.round(o.t * 60) % 15) return;
        const n = [o.q[0] + (Math.cos(o.h * RAD) * S.rl) / 2, o.q[1] + (Math.sin(o.h * RAD) * S.rl) / 2];
        g += `<polygon points="${poly(o.c)}" fill="none" stroke="${o.why.length ? "#e0342a" : "currentColor"}" stroke-width="1" opacity=".5"/>`;
        g += `<line x1="${o.q[0]}" y1="${fy(o.q[1])}" x2="${n[0]}" y2="${fy(n[1])}" stroke="#f2b51e" stroke-width="2" stroke-linecap="round"/>`;
      });
    }
    for (let i = 1; i < P.length; i++) {
      const a = P[i - 1], b = P[i]; if (b.turn) continue;
      const bad = a.why.length || b.why.length, selL = b.leg === S.sel;
      g += `<line x1="${a.q[0]}" y1="${fy(a.q[1])}" x2="${b.q[0]}" y2="${fy(b.q[1])}" stroke="${bad ? "#e0342a" : "currentColor"}" stroke-width="${bad ? 3 : selL ? 2.4 : 1.6}" stroke-linecap="round"/>`;
    }
    S.legs.forEach((L, i) => {
      if (L.type !== "curve") return;
      const s = legStart(i), c = ctrl(i);
      g += `<polyline points="${[s, c, L.e].map((v) => v[0] + "," + fy(v[1])).join(" ")}" fill="none" stroke="currentColor" stroke-width="1" stroke-dasharray="4 4" opacity="${i === S.sel ? 0.7 : 0.3}"/>`;
    });
    // preview robot (planned)
    const cur = posAt(S.u);
    if (cur) {
      const bad = cur.why.length, n = [cur.q[0] + (Math.cos(cur.h * RAD) * S.rl) / 2, cur.q[1] + (Math.sin(cur.h * RAD) * S.rl) / 2];
      g += `<polygon points="${poly(cur.c)}" fill="currentColor" fill-opacity=".08" stroke="${bad ? "#e0342a" : "currentColor"}" stroke-width="1.5" stroke-dasharray="4 3"/>`;
      g += `<line x1="${cur.q[0]}" y1="${fy(cur.q[1])}" x2="${n[0]}" y2="${fy(n[1])}" stroke="#f2b51e" stroke-width="2" stroke-linecap="round" opacity=".8"/>`;
    }
    // heading knobs for the selected leg
    const L = S.legs[S.sel];
    if (L && L.mode !== "tangent") {
      const s = legStart(S.sel);
      const knob = (pt, h, k, lbl) => {
        const r = 34, kx = pt[0] + Math.cos(h * RAD) * r, ky = pt[1] + Math.sin(h * RAD) * r;
        return `<line x1="${pt[0]}" y1="${fy(pt[1])}" x2="${kx}" y2="${fy(ky)}" stroke="#f2b51e" stroke-width="2" stroke-dasharray="3 3"/>
        <g class="knob" data-k="${k}" tabindex="0" role="slider" aria-label="${lbl} heading ${nd(h)} degrees"><circle cx="${kx}" cy="${fy(ky)}" r="14" fill="transparent"/><circle cx="${kx}" cy="${fy(ky)}" r="5.5" fill="#f2b51e" stroke="#121418" stroke-width="1.5"/>
        <text x="${kx + 8}" y="${fy(ky) + 3}" class="tag" fill="currentColor">${nd(h)}°</text></g>`;
      };
      g += knob(s, L.hs, "hs", "Start");
      g += knob(L.e, L.he, "he", "End");
    }
    // handles
    const H = [{ k: "start", p: S.start, lbl: "Start" }];
    S.legs.forEach((L2, i) => {
      if (L2.type === "curve") H.push({ k: "c" + i, p: ctrl(i), lbl: "C" + (i + 1), ctl: true, leg: i });
      H.push({ k: "e" + i, p: L2.e, lbl: String(i + 1), leg: i });
    });
    H.forEach((h) => {
      const selected = h.leg === S.sel || (h.k === "start" && S.sel === 0);
      const txt = selected ? `${h.lbl} ${f1(h.p[0])}, ${f1(h.p[1])}` : h.lbl;
      g += `<g class="handle" data-h="${h.k}" tabindex="0" role="slider" aria-label="${h.lbl} x ${f1(h.p[0])} y ${f1(h.p[1])} cm">
        <circle cx="${h.p[0]}" cy="${fy(h.p[1])}" r="16" fill="transparent"/>
        <circle cx="${h.p[0]}" cy="${fy(h.p[1])}" r="${h.ctl ? 5.5 : 6.5}" fill="${h.ctl ? "none" : "currentColor"}" stroke="${h.ctl ? "#f2b51e" : "#888"}" stroke-width="${h.ctl ? 3 : 1.5}"/>
        <text x="${h.p[0] + 9}" y="${fy(h.p[1]) - 8}" class="tag" fill="currentColor">${txt}</text></g>`;
    });
    dyn.innerHTML = g;
    readouts(cur);
    if (!skipPanel) syncPanel();
    save();
  }

  // ---------- live robot (from the robot's "pose" feed) ----------
  let live = null;
  const trail = [];
  function drawLive() {
    let g = "";
    if (S.trail && trail.length > 1) {
      g += `<polyline points="${trail.map((p) => p[0].toFixed(1) + "," + fy(p[1]).toFixed(1)).join(" ")}" fill="none" stroke="#3cc4b8" stroke-width="2" opacity=".7"/>`;
    }
    if (live && live.x != null && live.y != null && live.h != null) {
      const fresh = Date.now() - live.rx < 3000;
      const q = [live.x, live.y], c = box(q, live.h), n = [q[0] + (Math.cos(live.h * RAD) * S.rl) / 2, q[1] + (Math.sin(live.h * RAD) * S.rl) / 2];
      g += `<g opacity="${fresh ? 1 : 0.35}"><polygon points="${poly(c)}" fill="#3cc4b8" fill-opacity=".35" stroke="#3cc4b8" stroke-width="2.5"/>`;
      g += `<line x1="${q[0]}" y1="${fy(q[1])}" x2="${n[0]}" y2="${fy(n[1])}" stroke="#f2b51e" stroke-width="3.5" stroke-linecap="round"/><circle cx="${q[0]}" cy="${fy(q[1])}" r="3" fill="#3cc4b8"/>`;
      g += `<text x="${q[0] + 10}" y="${fy(q[1]) + 16}" class="tag" fill="#3cc4b8">ROBOT${fresh ? "" : " (old)"}</text></g>`;
      $("liveOut").textContent = f1(live.x) + ", " + f1(live.y);
      $("liveHead").textContent = nd(live.h) + "°";
      $("liveTile").textContent = tile(live.x, live.y);
    } else {
      $("liveOut").textContent = "--"; $("liveHead").textContent = "--"; $("liveTile").textContent = "--";
    }
    liveG.innerHTML = g;
  }

  // ---------- robot status ----------
  let rs = null;
  function drawRobotStatus() {
    const st = $("rState"), tx = $("rText");
    const fresh = rs && Date.now() - rs.rx < 3000 && rs.state !== "STOPPED";
    const state = fresh ? rs.state : "OFF";
    const label = { READY: "READY", PLAYING: "PLAYING" + (rs && rs.leg ? ` (leg ${rs.leg})` : ""), INIT: "INIT (press START on the DS)",
      NO_FORESIGHT: "pose only (Foresight not tuned)", OFF: "no Route Player running" }[state] || state;
    st.textContent = label;
    st.className = "state " + ({ READY: "ready", PLAYING: "playing", NO_FORESIGHT: "err" }[state] || "off");
    tx.textContent = fresh ? (rs.text || "") + (rs.error && state !== "READY" ? " — " + rs.error : "")
      : 'Start "Dashboard: Route Player" on the Driver Station (INIT, then START).';
    const blocked = collides() && !S.runAnyway;
    $("play").disabled = state !== "READY" || blocked;
    $("play").title = blocked ? "The plan collides (see below). Tick 'Run even if the plan collides' to allow." : "";
    $("stop").disabled = !fresh;
    $("here").disabled = !fresh || state === "PLAYING";
  }

  function readouts(cur) {
    const P = sim.poses, label = { wall: "hits a field wall", blue: "crosses into the blue half", hive: "hits a hive frame end" };
    const probs = [];
    S.legs.forEach((L, i) => {
      const kinds = {};
      P.filter((o) => o.leg === i).forEach((o) => o.why.forEach((w) => { (kinds[w] = kinds[w] || { turn: false, ts: [] }); if (o.turn) kinds[w].turn = true; else kinds[w].ts.push(o.t); }));
      for (const [w, v] of Object.entries(kinds)) {
        const where = [v.turn ? "while turning in place at its start" : "", v.ts.length ? `from t = ${Math.min(...v.ts).toFixed(2)} to ${Math.max(...v.ts).toFixed(2)}` : ""].filter(Boolean).join(" and ");
        probs.push(`Leg ${i + 1} ${label[w]} ${where}`);
      }
    });
    const st = $("status");
    if (!probs.length) { st.className = "status ok"; st.textContent = "Clear: stays on the red side, misses the walls and hive frame."; }
    else { st.className = "status bad"; st.innerHTML = "Collision on this route<ul>" + probs.map((p) => `<li>${esc(p)}</li>`).join("") + "</ul>"; }
    $("turns").textContent = sim.turns.length ? "Turns in place: " + sim.turns.map((t) => `before leg ${t.leg + 1}, ${Math.round(Math.abs(t.deg))}° ${t.deg > 0 ? "left" : "right"}`).join(" · ") : "No turns in place between legs.";
    $("lenOut").textContent = f1(sim.total) + " cm";
    if (cur) {
      $("poseOut").textContent = `${f1(cur.q[0])}, ${f1(cur.q[1])} · ${nd(cur.h)}°`;
      $("tOut").textContent = `leg ${cur.leg + 1} · t ${cur.t.toFixed(2)}`;
    }
    $("tSlider").value = S.u;
    $("rw").value = S.rw; $("rl").value = S.rl; $("snap").value = S.snap;
    $("showBand").checked = S.band; $("showGhost").checked = S.ghosts; $("showTrail").checked = S.trail;
    $("maxPower").value = S.maxPower; $("mpOut").textContent = Math.round(S.maxPower * 100) + "%";
    $("runAnyway").checked = S.runAnyway;
    $("addLeg").disabled = S.legs.length >= MAXLEGS;
    $("addLeg").textContent = S.legs.length >= MAXLEGS ? `Maximum of ${MAXLEGS} legs` : "Add leg";
    $("code").textContent = javaCode();
    drawRobotStatus();
  }

  function javaCode() {
    const n = (v) => f1(v);
    const d = (v) => String(Math.round(v));
    let code = `Route route = Route.start(${n(S.start[0])}, ${n(S.start[1])}, ${d(S.h0)})\n`;
    S.legs.forEach((L, i) => {
      const s = legStart(i), c = ctrl(i), cv = L.type === "curve";
      code += `        // leg ${i + 1}: ${tile(s[0], s[1])} -> ${tile(L.e[0], L.e[1])}\n`;
      const pts = (cv ? `${n(c[0])}, ${n(c[1])}, ` : "") + `${n(L.e[0])}, ${n(L.e[1])}`;
      if (L.mode === "tangent") code += `        .${cv ? "curve" : "line"}FacingPath(${pts})\n`;
      else if (Math.round(wrap(L.he - L.hs)) === 0) code += `        .${cv ? "curve" : "line"}(${pts}, ${d(L.hs)})\n`;
      else code += `        .${cv ? "curve" : "line"}(${pts}, ${d(L.hs)}, ${d(L.he)}${L.te < 1 ? ", " + L.te : ""})\n`;
    });
    return code.replace(/\n$/, ";");
  }

  /** The route as sent to the robot (RouteJson.java). */
  const routeMsg = () => ({ start: S.start, h0: S.h0, legs: S.legs.map((L, i) => ({ type: L.type, c: L.type === "curve" ? ctrl(i) : null, e: L.e, mode: L.mode, hs: L.hs, he: L.he, te: L.te })) });

  // ---------- left panel ----------
  function renderPanel() {
    const num = (k, i, v, lbl) => `<input type="number" step="any" data-k="${k}" data-i="${i}" value="${v}" aria-label="${lbl}">`;
    let h = `<div class="card" data-card="start"><div class="h"><b>Start</b><span data-tile="start"></span></div>
      <div class="xy"><small>x, y</small>${num("sx", -1, f1(S.start[0]), "Start x cm")}${num("sy", -1, f1(S.start[1]), "Start y cm")}</div>
      <div class="hd"><label><small>Facing °</small>${num("h0", -1, Math.round(S.h0), "Start heading")}</label></div></div>`;
    S.legs.forEach((L, i) => {
      h += `<div class="card${i === S.sel ? " sel" : ""}" data-card="${i}">
        <div class="h"><b data-pick="${i}">Leg ${i + 1}</b><span data-tile="${i}"></span>${S.legs.length > 1 ? `<button class="btn" type="button" data-rm="${i}">Remove</button>` : ""}</div>
        <div class="hd"><select data-k="type" data-i="${i}"><option value="line"${L.type === "line" ? " selected" : ""}>Straight line</option><option value="curve"${L.type === "curve" ? " selected" : ""}>Curve</option></select>
        <select data-k="mode" data-i="${i}"><option value="set"${L.mode === "set" ? " selected" : ""}>Set facing</option><option value="tangent"${L.mode === "tangent" ? " selected" : ""}>Face along path</option></select></div>
        ${L.type === "curve" ? `<div class="xy"><small>ctrl</small>${num("cx", i, f1(ctrl(i)[0]), "control x")}${num("cy", i, f1(ctrl(i)[1]), "control y")}</div>` : ""}
        <div class="xy"><small>end</small>${num("ex", i, f1(L.e[0]), "end x")}${num("ey", i, f1(L.e[1]), "end y")}</div>
        ${L.mode === "tangent" ? `<small data-tan="${i}"></small>` : `<div class="hd">
          <label><small>Start facing °</small>${num("hs", i, Math.round(L.hs), "start facing")}</label>
          <label><small>End facing °</small>${num("he", i, Math.round(L.he), "end facing")}</label></div>
        <div class="te">Turn done by t <input type="range" min="0.1" max="1" step="0.05" data-k="te" data-i="${i}" value="${L.te}"><span data-teout="${i}">${L.te.toFixed(2)}</span></div>`}
      </div>`;
    });
    legsEl.innerHTML = h;
    syncPanel();
  }
  function syncPanel() {
    const act = document.activeElement;
    legsEl.querySelectorAll("input[data-k]").forEach((inp) => {
      if (inp === act) return;
      const k = inp.dataset.k, i = +inp.dataset.i, L = S.legs[i];
      const v = { sx: () => f1(S.start[0]), sy: () => f1(S.start[1]), h0: () => Math.round(S.h0), cx: () => f1(ctrl(i)[0]), cy: () => f1(ctrl(i)[1]),
        ex: () => f1(L.e[0]), ey: () => f1(L.e[1]), hs: () => Math.round(L.hs), he: () => Math.round(L.he), te: () => L.te }[k];
      if (v) inp.value = v();
    });
    const ts = legsEl.querySelector('[data-tile="start"]'); if (ts) ts.textContent = tile(S.start[0], S.start[1]);
    S.legs.forEach((L, i) => {
      const tn = legsEl.querySelector(`[data-tan="${i}"]`);
      if (tn) { const ps = sim.poses.filter((o) => o.leg === i && !o.turn); if (ps.length) tn.textContent = `Faces along the path: ${nd(ps[0].h)}° → ${nd(ps[ps.length - 1].h)}°`; }
      const el = legsEl.querySelector(`[data-tile="${i}"]`); if (el) el.textContent = tile(legStart(i)[0], legStart(i)[1]) + " → " + tile(L.e[0], L.e[1]);
      const o = legsEl.querySelector(`[data-teout="${i}"]`); if (o) o.textContent = L.te.toFixed(2);
    });
  }
  const clampXY = (v) => Math.min(F, Math.max(0, v));
  legsEl.addEventListener("input", (e) => {
    const inp = e.target, k = inp.dataset.k; if (!k || k === "type" || k === "mode") return;
    const i = +inp.dataset.i, L = S.legs[i], v = parseFloat(inp.value);
    if (isNaN(v)) return;
    if (i >= 0 && S.sel !== i) { S.sel = i; legsEl.querySelectorAll(".card").forEach((c) => c.classList.toggle("sel", c.dataset.card === String(i))); }
    const set = { sx: () => (S.start[0] = clampXY(v)), sy: () => (S.start[1] = clampXY(v)), h0: () => (S.h0 = v),
      cx: () => { L.c = [clampXY(v), ctrl(i)[1]]; }, cy: () => { L.c = [ctrl(i)[0], clampXY(v)]; },
      ex: () => (L.e[0] = clampXY(v)), ey: () => (L.e[1] = clampXY(v)), hs: () => (L.hs = v), he: () => (L.he = v), te: () => (L.te = v) }[k];
    if (set) set();
    draw(true); syncPanel();
  });
  legsEl.addEventListener("change", (e) => {
    const inp = e.target, k = inp.dataset.k; if (!k) return;
    const i = +inp.dataset.i, L = S.legs[i];
    if (k === "type") { L.type = inp.value; if (L.type === "curve" && !L.c) L.c = ctrl(i); S.sel = i; renderPanel(); draw(); return; }
    if (k === "mode") {
      if (inp.value === "set" && L.mode === "tangent") { const ps = sim.poses.filter((o) => o.leg === i && !o.turn); if (ps.length) { L.hs = nd(ps[0].h); L.he = nd(ps[ps.length - 1].h); } }
      L.mode = inp.value; S.sel = i; renderPanel(); draw(); return;
    }
    draw();
  });
  legsEl.addEventListener("click", (e) => {
    const rm = e.target.closest("[data-rm]");
    if (rm) { S.legs.splice(+rm.dataset.rm, 1); S.sel = Math.min(S.sel, S.legs.length - 1); renderPanel(); draw(); return; }
    const card = e.target.closest("[data-card]");
    if (card && card.dataset.card !== "start" && !e.target.closest("input,select,button")) { S.sel = +card.dataset.card; renderPanel(); draw(); }
  });
  $("addLeg").addEventListener("click", () => {
    if (S.legs.length >= MAXLEGS) return;
    const last = S.legs[S.legs.length - 1], s = last ? last.e : S.start;
    const e = [clampXY(s[0]), clampXY(s[1] + T > F - 23 ? s[1] - T : s[1] + T)];
    let h = S.h0;
    if (last) {
      if (last.mode === "tangent") { const ps = sim.poses.filter((o) => o.leg === S.legs.length - 1 && !o.turn); h = ps.length ? nd(ps[ps.length - 1].h) : S.h0; }
      else h = last.he;
    }
    S.legs.push(leg(e, "set", h, h)); S.sel = S.legs.length - 1; renderPanel(); draw();
  });

  // ---------- dragging ----------
  const toField = (e) => { const pt = svg.createSVGPoint(); pt.x = e.clientX; pt.y = e.clientY; const m = pt.matrixTransform(svg.getScreenCTM().inverse()); return [m.x, fy(m.y)]; };
  const snapP = ([x, y]) => {
    x = clampXY(x); y = clampXY(y);
    if (S.snap === "tile") { x = tc(Math.min(5, Math.floor(x / T))); y = tc(Math.min(5, Math.floor(y / T))); }
    else if (S.snap === "1") { x = Math.round(x); y = Math.round(y); }
    return [x, y];
  };
  const setH = (k, p) => {
    if (k === "start") S.start = p;
    else if (k[0] === "c") { const i = +k.slice(1); S.legs[i].c = p; S.sel = i; }
    else { const i = +k.slice(1); S.legs[i].e = p; S.sel = i; }
  };
  const getH = (k) => (k === "start" ? S.start : k[0] === "c" ? ctrl(+k.slice(1)) : S.legs[+k.slice(1)].e);
  let drag = null;
  svg.addEventListener("pointerdown", (e) => {
    const kn = e.target.closest(".knob"), h = e.target.closest(".handle");
    if (kn) drag = { knob: kn.dataset.k }; else if (h) drag = { h: h.dataset.h }; else return;
    svg.setPointerCapture(e.pointerId); e.preventDefault(); e.stopPropagation();
  });
  svg.addEventListener("pointermove", (e) => {
    if (!drag) return;
    e.stopPropagation();
    const p = toField(e);
    if (drag.knob) {
      const L = S.legs[S.sel], o = drag.knob === "hs" ? legStart(S.sel) : L.e;
      const a = Math.round(Math.atan2(p[1] - o[1], p[0] - o[0]) / RAD / 5) * 5;
      L[drag.knob] = ((a % 360) + 360) % 360;
    } else setH(drag.h, snapP(p));
    draw();
  });
  const endDrag = () => { if (drag) { drag = null; renderPanel(); } };
  svg.addEventListener("pointerup", endDrag); svg.addEventListener("pointercancel", endDrag);
  svg.addEventListener("keydown", (e) => {
    const kn = e.target.closest(".knob"), h = e.target.closest(".handle");
    if (kn) {
      const d = { ArrowLeft: 5, ArrowUp: 5, ArrowRight: -5, ArrowDown: -5 }[e.key]; if (!d) return; e.preventDefault(); e.stopPropagation();
      const L = S.legs[S.sel]; L[kn.dataset.k] = (((L[kn.dataset.k] + d) % 360) + 360) % 360; draw();
      const again = svg.querySelector(`.knob[data-k="${kn.dataset.k}"]`); if (again) again.focus(); return;
    }
    if (!h) return;
    const step = S.snap === "tile" ? T : e.shiftKey ? 10 : 1;
    const d = { ArrowLeft: [-step, 0], ArrowRight: [step, 0], ArrowUp: [0, step], ArrowDown: [0, -step] }[e.key]; if (!d) return; e.preventDefault(); e.stopPropagation();
    const k = h.dataset.h, p = getH(k); setH(k, snapP([p[0] + d[0], p[1] + d[1]])); draw();
    const again = svg.querySelector(`.handle[data-h="${k}"]`); if (again) again.focus();
  });

  // ---------- other controls ----------
  $("rw").addEventListener("input", (e) => { const v = parseFloat(e.target.value); if (v > 0) { S.rw = v; draw(true); drawLive(); } });
  $("rl").addEventListener("input", (e) => { const v = parseFloat(e.target.value); if (v > 0) { S.rl = v; draw(true); drawLive(); } });
  $("szStart").addEventListener("click", () => { S.rw = 45.7; S.rl = 45.7; draw(); drawLive(); });
  $("szMax").addEventListener("click", () => { S.rw = 45.7; S.rl = 61; draw(); drawLive(); });
  $("snap").addEventListener("change", (e) => { S.snap = e.target.value; draw(); });
  $("showBand").addEventListener("change", (e) => { S.band = e.target.checked; draw(true); });
  $("showGhost").addEventListener("change", (e) => { S.ghosts = e.target.checked; draw(true); });
  $("showTrail").addEventListener("change", (e) => { S.trail = e.target.checked; save(); drawLive(); });
  $("clearTrail").addEventListener("click", () => { trail.length = 0; drawLive(); });
  $("maxPower").addEventListener("input", (e) => { S.maxPower = +e.target.value; $("mpOut").textContent = Math.round(S.maxPower * 100) + "%"; save(); });
  $("runAnyway").addEventListener("change", (e) => { S.runAnyway = e.target.checked; save(); drawRobotStatus(); });
  $("presets").innerHTML = Object.keys(presets).map((k) => `<button class="btn" type="button" data-k="${esc(k)}">${esc(k)}</button>`).join("");
  $("presets").addEventListener("click", (e) => {
    const b = e.target.closest("button"); if (!b) return;
    Object.assign(S, clone(presets[b.dataset.k])); S.legs.forEach(fixLeg); S.sel = 0; S.u = 0; renderPanel(); draw();
  });
  $("copy").addEventListener("click", async () => {
    try { await navigator.clipboard.writeText($("code").textContent); $("copy").textContent = "Copied"; }
    catch (e) { $("copy").textContent = "Select and copy"; }
    setTimeout(() => { $("copy").textContent = "Copy"; }, 1500);
  });

  // preview animation (planned path only; does not move the robot)
  let raf = 0, last = 0;
  const stopPreview = () => { cancelAnimationFrame(raf); raf = 0; last = 0; $("preview").textContent = "Preview"; };
  const tick = (ts) => {
    if (!root.isConnected) { stopPreview(); return; }
    if (!last) last = ts;
    S.u += (ts - last) / (1500 * Math.max(1, S.legs.length)); last = ts;
    if (S.u >= 1) { S.u = 1; stopPreview(); }
    draw(true);
    if (raf) raf = requestAnimationFrame(tick);
  };
  $("preview").addEventListener("click", () => { if (raf) { stopPreview(); return; } if (S.u >= 1) S.u = 0; $("preview").textContent = "Pause"; raf = requestAnimationFrame(tick); });
  $("tSlider").addEventListener("input", (e) => { stopPreview(); S.u = +e.target.value; draw(true); });
  onCleanup(stopPreview);

  // ---------- robot commands ----------
  $("play").addEventListener("click", () => {
    if (!manager) return;
    if (collides() && !S.runAnyway) return;
    trail.length = 0;
    manager.send("play", { route: routeMsg(), maxPower: S.maxPower });
    $("rText").textContent = "Play sent…";
  });
  $("stop").addEventListener("click", () => { if (manager) manager.send("stop", {}); });
  $("here").addEventListener("click", () => {
    if (!manager) return;
    trail.length = 0;
    manager.send("setPose", { x: S.start[0], y: S.start[1], h: S.h0 });
  });
  $("fromRobot").addEventListener("click", () => {
    if (!live || live.x == null) return;
    S.start = [Math.round(live.x * 10) / 10, Math.round(live.y * 10) / 10];
    S.h0 = nd(live.h);
    renderPanel(); draw();
  });
  // keep the grid layout from dragging the widget while editing
  root.addEventListener("pointerdown", (e) => { if (e.target.closest("input,select,button,textarea,pre")) e.stopPropagation(); });

  if (manager) {
    onCleanup(manager.state.onChange("pose", (p) => {
      live = Object.assign({}, p, { rx: Date.now() });
      if (p && p.x != null && p.y != null) {
        const lp = trail[trail.length - 1];
        if (!lp || Math.hypot(lp[0] - p.x, lp[1] - p.y) > 1) { trail.push([p.x, p.y]); if (trail.length > 600) trail.shift(); }
      }
      drawLive();
    }));
    onCleanup(manager.state.onChange("routeStatus", (s) => { rs = Object.assign({}, s, { rx: Date.now() }); drawRobotStatus(); }));
  }
  const iv = setInterval(() => { drawRobotStatus(); drawLive(); }, 1000);
  onCleanup(() => clearInterval(iv));

  renderPanel();
  draw();
  drawLive();
}

// ------------------------------------------------------------------------------------ docs

function homepage(root) {
  root.innerHTML = `<h2>Team Dashboard</h2>
  <p>Widgets from TeamCode (package <code>telemetry.dashboard</code>). Master switch:
  <code>LaptopDashboard.ENABLED</code>.</p>
  <ul>
    <li><b>RoutePlanner</b>: plan legs like route-planner.html. Run the OpMode
      <b>Dashboard: Route Player</b> (INIT, START on the Driver Station), then press
      <b>Play on robot</b>: the robot drives to the start pose and runs the legs.
      <b>Stop</b> (or the DS) stops it. The live robot pose is drawn in teal.</li>
    <li><b>State / Vision / Odometer / Controller / Commands</b>: live copies of the Driver Hub
      views, from any OpMode that uses RobotTelemetry.</li>
  </ul>`;
}

// ------------------------------------------------------------------------------------ entry

const WIDGETS = {
  RoutePlanner: routePlanner,
  State: viewWidget("State"),
  Vision: viewWidget("Vision"),
  Odometer: viewWidget("Odometer"),
  Controller: viewWidget("Controller"),
  Commands: viewWidget("Commands"),
  Homepage: homepage,
};

export default function select(name, target, props) {
  if (name === "Manager") return Manager;
  const build = WIDGETS[name];
  if (!target) return undefined;
  if (!build) { target.textContent = `Unknown widget: ${name}`; return undefined; }
  const manager = props && props.manager;
  mount(target, (root, onCleanup) => build(root, onCleanup, manager));
  return undefined;
}
