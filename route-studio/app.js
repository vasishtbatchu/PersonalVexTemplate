// 4610J Route Studio -- route planner for the RW-Template robot code.
// Field frame everywhere: (0,0) bottom-left, (144,144) top-right, X east, Y north.
// Heading: 0 north, 90 east, -90 west, 180 south (clockwise positive), same as RW.
{
"use strict";
const F = 144, D2R = Math.PI / 180, R2D = 180 / Math.PI;
const $ = id => document.getElementById(id);
const wrap180 = a => { a = ((a + 180) % 360 + 360) % 360 - 180; return a === -180 ? 180 : a; };
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const num = (v, d = 2) => { const p = 10 ** d; let n = Math.round(v * p) / p; if (Object.is(n, -0)) n = 0; return String(n); };
const esc = s => String(s).replace(/[&<>"']/g, c => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));
const uid = () => Math.random().toString(36).slice(2, 10);
const SESSION = uid();
let toastTimer = 0;
function toast(msg) { const t = $("toast"); t.textContent = msg; t.hidden = false; clearTimeout(toastTimer); toastTimer = setTimeout(() => t.hidden = true, 2200); }

// ---------------------------------------------------------------------------
// Step types: every one maps to an RW call (see genCall)
// ---------------------------------------------------------------------------
const timeF = d => ({ k: "time", l: "Time limit (ms)", kind: "num", d, step: 100 });
const exitF = { k: "exit", l: "Stop at end (exit)", kind: "bool", d: true };
const maxF = { k: "max", l: "Max volts", kind: "num", d: 12, step: 0.5 };
const dirF = { k: "dir", l: "Direction", kind: "sel", d: 1, opts: [[1, "Forward"], [-1, "Backward"]] };
const faceF = { k: "dir", l: "Point with", kind: "sel", d: 1, opts: [[1, "Front"], [-1, "Back"]] };
const tdirF = { k: "tdir", l: "Turn way", kind: "sel", d: 0, opts: [[0, "Shortest"], [1, "Clockwise"], [-1, "Counter-clockwise"]] };
const sdirF = { k: "sdir", l: "Swing driving", kind: "sel", d: 1, opts: [[1, "Forward"], [-1, "Backward"]] };
const overF = { k: "over", l: "Overturn", kind: "bool", d: false };
// Chained moves (exit off): keep at least this many volts through the end instead of slowing to settle
const carryF = { k: "carry", l: "Carry volts when exit is off (0 = slow down)", kind: "num", d: 8, step: 0.5 };
const decelF = { k: "decel", l: "Slow down into point: decel in/s² (0 = off)", kind: "num", d: 0, step: 5 };
const earlyF = { k: "early", l: "Exit off: hand off this close (in, 0 = at point)", kind: "num", d: 0, step: 0.5 };
const xF = { k: "x", l: "X (in)", kind: "num", d: 72, step: 0.5 };
const yF = { k: "y", l: "Y (in)", kind: "num", d: 72, step: 0.5 };
const aF = { k: "a", l: "Heading (°)", kind: "num", d: 90, step: 1 };
const distF = { k: "dist", l: "Distance (in, − backs up)", kind: "num", d: 24, step: 0.5 };
const TYPES = {
  drive: { g: "Basic PID", l: "Drive", f: [distF, timeF(1500), exitF, maxF], ev: "in", zone: true, slew: true },
  turn: { g: "Basic PID", l: "Turn to angle", f: [aF, tdirF, timeF(1000), exitF, maxF], ev: "deg", zone: true },
  swing: { g: "Basic PID", l: "Swing turn", f: [aF, sdirF, timeF(1200), exitF, maxF], ev: "deg", zone: true },
  curve: { g: "Basic PID", l: "Arc (curveCircle)", f: [{ ...aF, l: "End heading (°)" }, { k: "r", l: "Radius (in, + curves right)", kind: "num", d: 18, step: 0.5 }, timeF(2000), exitF, maxF, carryF], ev: "deg", zone: true, slew: true },
  ptp: { g: "Odometry", l: "Drive to point", f: [xF, yF, dirF, timeF(2000), exitF, maxF, overF, decelF, carryF, earlyF], pt: true, ev: "in", zone: true, slew: true },
  ttp: { g: "Odometry", l: "Turn to point", f: [xF, yF, faceF, timeF(1000)], pt: true, ev: "deg" },
  cptp: { g: "Odometry", l: "Drive to point (speed curve)", f: [xF, yF, dirF, timeF(2500), { k: "endV", l: "Speed at the point, in/s (0 = stop there)", kind: "num", d: 0, step: 1 }], pt: true, ev: "in", curve: true },
  stp: { g: "Odometry", l: "Swing to point", f: [xF, yF, faceF, sdirF, timeF(1200), exitF, maxF], pt: true, ev: "deg", zone: true },
  pose: { g: "Odometry", l: "Drive to pose", f: [xF, yF, { ...aF, l: "End heading (°)" }, dirF, { k: "lead", l: "Lead (0–0.6)", kind: "num", d: 0.4, step: 0.05 }, timeF(2500), exitF, maxF, overF, carryF, earlyF], pt: true, hd: true, ev: "in", zone: true, slew: true },
  dprof: { g: "Motion profiling", l: "Drive (profiled)", f: [distF, timeF(2000), exitF, { k: "vmax", l: "Top speed in/s (0 = default)", kind: "num", d: 0, step: 1 }], ev: "in", pacc: "in" },
  tprof: { g: "Motion profiling", l: "Turn (profiled)", f: [aF, tdirF, timeF(1200), exitF, { k: "vmax", l: "Top speed °/s (0 = default)", kind: "num", d: 0, step: 10 }], ev: "deg", pacc: "deg" },
  path: { g: "Pure pursuit", l: "Follow path", f: [{ k: "rev", l: "Drive backward", kind: "bool", d: false }, { k: "ramsete", l: "Use RAMSETE instead", kind: "bool", d: false }, timeF(4000), exitF, { k: "vmax", l: "Top speed in/s (0 = default)", kind: "num", d: 0, step: 1 }, { k: "look", l: "Lookahead in (0 = default)", kind: "num", d: 0, step: 1 }], wps: true, ev: "in", pacc: "in" },
  reset: { g: "Localization", l: "Lidar reset", f: [{ k: "sF", l: "Front lidar", kind: "bool", d: true }, { k: "sB", l: "Back lidar", kind: "bool", d: false }, { k: "sL", l: "Left lidar", kind: "bool", d: false }, { k: "sR", l: "Right lidar", kind: "bool", d: false }] },
  action: { g: "Mechanisms + notes", l: "Action", f: [{ k: "code", l: "Code (runs here, in order)", kind: "code", d: "" }] },
  loop: { g: "Loops", l: "Repeat start", f: [{ k: "count", l: "Times to run the steps until Repeat end", kind: "num", d: 2, step: 1 }] },
  loopEnd: { g: "Loops", l: "Repeat end", f: [] },
  wait: { g: "Mechanisms + notes", l: "Wait", f: [{ k: "ms", l: "Time (ms)", kind: "num", d: 250, step: 50 }] },
};
const PRESETS = [
  "cascade_pid(300);", "cascade_pid(0);", "cascade_wait();", "cascade_run_toggler();", "cascade_stop_toggler();",
  "manip.set(ManipState::FIELD_PICKUP);", "manip.set(ManipState::WALL_PICKUP);", "manip.set(ManipState::MATCHLOADING);",
  "manip.set(ManipState::OPEN);", "manip.set(ManipState::CLOSED);", "manip.set(ManipState::RELEASE);", "manip.set(ManipState::IDLE);",
  "manip.wait();", "claw_open();", "claw_close();", "Intake.spin(fwd, 12, volt);", "Intake.stop(coast);",
  "BackToggle.spin(fwd, 12, volt);", "BackToggle.stop(coast);",
];

// ---------------------------------------------------------------------------
// Override field layout (match), read off the field drawing, in our frame
// ---------------------------------------------------------------------------
function baseLayout(mode) {
  const L = [];
  [[24, 120], [48, 96], [96, 48], [120, 24]].forEach(p => L.push({ t: "cross", x: p[0], y: p[1] }));
  [[48, 120], [24, 96], [72, 72], [120, 48], [96, 24]].forEach(p => L.push({ t: "goal", x: p[0], y: p[1], c: "n" }));
  [[96, 120], [120, 96]].forEach(p => L.push({ t: "goal", x: p[0], y: p[1], c: "b" }));
  [[24, 48], [48, 24]].forEach(p => L.push({ t: "goal", x: p[0], y: p[1], c: "r" }));
  [[72, 96], [48, 72], [96, 72], [72, 48]].forEach(p => L.push({ t: "cup", x: p[0], y: p[1], c: "rb" }));
  [[96, 96], [48, 48], [120, 120], [24, 24]].forEach(p => L.push({ t: "cup", x: p[0], y: p[1], c: "w", pin: true }));
  [44.5, 48, 51.5, 92.5, 96, 99.5].forEach((v, i) => {
    const pin = i === 1 || i === 4;
    L.push({ t: "cup", x: v, y: 142, c: "w", pin }); L.push({ t: "cup", x: v, y: 2, c: "w", pin });
    L.push({ t: "cup", x: 2, y: v, c: "w", pin }); L.push({ t: "cup", x: 142, y: v, c: "w", pin });
  });
  L.push({ t: "loader", x: 72, y: 143, r: 0 }, { t: "loader", x: 72, y: 1, r: 0 }, { t: "loader", x: 1, y: 72, r: 90 }, { t: "loader", x: 143, y: 72, r: 90 });
  L.push({ t: "zone", c: "r", x0: 0, y0: 119, x1: 11.2, y1: 144 }, { t: "zone", c: "r", x0: 0, y0: 0, x1: 11.2, y1: 24.5 });
  L.push({ t: "zone", c: "b", x0: 132.8, y0: 119, x1: 144, y1: 144 }, { t: "zone", c: "b", x0: 132.8, y0: 0, x1: 144, y1: 24.5 });
  // Skills: same field objects; nothing changes on the field itself.
  return L;
}

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------
const DEFAULT_CFG = {
  track: 11, v: 60, a: 150, w: 360, fw: 15, fl: 15,
  up: "+Z", yaw: 0, cx: 0, cy: 0, units: "auto",
  lidar: { front: [0, 6], left: [-6.32025, 5.1484375], right: [4.921875, -2.75], back: [4.5, -3.625] },
};
let cfg = JSON.parse(JSON.stringify(DEFAULT_CFG)), hadLocalCfg = false;
try { const c = JSON.parse(localStorage.getItem("rs.cfg") || "null"); if (c) { cfg = { ...cfg, ...c }; hadLocalCfg = true; } } catch (e) {}

function exampleRoutine() {
  return {
    name: "Example (edit me)", fn: "auton_1", field: { mode: "match", rot: 0, mirror: false },
    start: { x: 13, y: 60, h: 135 },
    steps: [
      { id: uid(), t: "ptp", x: 24, y: 48.5, dir: 1, time: 1500, exit: true, max: 12, over: false, note: "Drive up to red goal 2", ev: [{ at: 6, code: "cascade_pid(300);", note: "Lift while driving" }] },
      { id: uid(), t: "action", code: "manip.set(ManipState::OPEN);", note: "Drop the stack" },
      { id: uid(), t: "drive", dist: -8, time: 1000, exit: true, max: 12, note: "" },
      { id: uid(), t: "path", rev: false, ramsete: false, time: 3500, exit: true, vmax: 0, look: 0, note: "Swing out to the pin stack", pts: [{ x: 30, y: 70 }, { x: 24, y: 88 }], ev: [] },
      { id: uid(), t: "reset", sF: false, sB: false, sL: true, sR: false, note: "Re-zero X off the left wall" },
    ],
  };
}

let routines = [];          // [{id, name}]
let cur = null, curId = null;
let sel = -1;               // selected step index (-1 = start pose)
let sim = null;
let undoStack = [];
let db = null, assets = null, canWrite = true, pendingSave = 0;

// ---------------------------------------------------------------------------
// Simulation (kinematic, mirrors what each RW function does)
// ---------------------------------------------------------------------------
function catmull(pts, spacing = 0.5) {
  // centripetal Catmull-Rom through pts, sampled about every `spacing` in (like RW pathFromPoints)
  if (pts.length < 2) return pts.slice();
  const P = [pts[0], ...pts, pts[pts.length - 1]], out = [];
  for (let i = 1; i < P.length - 2; i++) {
    const p0 = P[i - 1], p1 = P[i], p2 = P[i + 1], p3 = P[i + 2];
    const d = (a, b) => Math.max(Math.sqrt(Math.hypot(b.x - a.x, b.y - a.y)), 1e-4);
    const t0 = 0, t1 = t0 + d(p0, p1), t2 = t1 + d(p1, p2), t3 = t2 + d(p2, p3);
    const n = Math.max(2, Math.ceil(Math.hypot(p2.x - p1.x, p2.y - p1.y) / spacing));
    for (let k = 0; k < n; k++) {
      const t = t1 + (t2 - t1) * k / n;
      const L = (a, b, ta, tb) => ({ x: (tb - t) / (tb - ta) * a.x + (t - ta) / (tb - ta) * b.x, y: (tb - t) / (tb - ta) * a.y + (t - ta) / (tb - ta) * b.y });
      const A1 = L(p0, p1, t0, t1), A2 = L(p1, p2, t1, t2), A3 = L(p2, p3, t2, t3);
      const B1 = L(A1, A2, t0, t2), B2 = L(A2, A3, t1, t3);
      out.push(L(B1, B2, t1, t2));
    }
  }
  out.push(pts[pts.length - 1]);
  return out;
}

// Top speed of a step's motion at `volts` (in/s for driving, deg/s for turning moves)
function capFor(s, volts) {
  const v = cfg.v * clamp(volts == null ? 12 : +volts, 0, 12) / 12;
  switch (s.t) {
    case "turn": return cfg.w * clamp(volts == null ? 12 : +volts, 0, 12) / 12;
    case "swing": case "stp": return v / cfg.track * R2D;
    case "curve": return v / (Math.abs(+s.r || 0.01) + cfg.track / 2) * R2D;
  }
  return v;
}
// A step's speed changes, in order, with the volts each one switches to
function zonesOf(s) {
  if (!TYPES[s.t] || !TYPES[s.t].zone || !s.zones) return [];
  let m = s.max == null ? 12 : +s.max;
  return s.zones.filter(z => +z.at > 0).map(z => ({ ...z, at: +z.at })).sort((a, b) => a.at - b.at)
    .map(z => { m = z.max === "" || z.max == null ? m : clamp(+z.max, 0, 12); return { at: z.at, max: m, min: z.min === "" || z.min == null ? null : clamp(+z.min, 0, 12) }; });
}
// speed curve of a "Drive to point (speed curve)" step: points {d in from start, v in/s} + the end speed at the point
function curvePts(s, total) {
  const pts = (s.curve || []).map(p => ({ d: clamp(+p.d || 0, 0, total), v: Math.max(0, +p.v || 0) })).filter(p => p.d < total - 0.05).sort((a, b) => a.d - b.d);
  if (!pts.length || pts[0].d > 0) pts.unshift({ d: 0, v: pts.length ? pts[0].v : 0 });
  pts.push({ d: total, v: Math.max(0, +s.endV || 0) });
  return pts;
}
function curveAt(pts, d) {
  if (d <= pts[0].d) return pts[0].v;
  for (let i = 1; i < pts.length; i++) if (d <= pts[i].d) { const a = pts[i - 1], b = pts[i], u = (d - a.d) / Math.max(b.d - a.d, 1e-6); return a.v + (b.v - a.v) * u; }
  return pts[pts.length - 1].v;
}
function simulate(r) {
  const dt = 0.01;
  let x = r.start.x, y = r.start.y, h = r.start.h, t = 0;
  let si = -1, rev = false, traveled = 0, turned = 0, evs = [], evi = 0, tick_n = 0, t0 = 0, lim = 1e9, timedOut = false;
  // speed state for the running step: zone list, current max volts, accel limits, last speeds
  let zs = [], zi = 0, curMax = 12, curStep = null, unit = null, accL = cfg.a, decL = 2 * cfg.a, lastV = 0, lastW = 0, dTot = 0;
  const prog = () => unit === "deg" ? turned : traveled;
  let curCurve = null;
  const capNow = () => curCurve ? curveAt(curCurve, traveled) : curStep && TYPES[curStep.t] && TYPES[curStep.t].zone ? capFor(curStep, curMax) : null;
  const frames = [{ t, x, y, h, si, rev, v: 0, w: 0, d: 0, p: 0, c: null }], starts = [], ends = [], marks = [], resets = [];
  const rec = () => frames.push({ t, x, y, h, si, rev, v: lastV, w: lastW, d: dTot, p: prog(), c: capNow() });
  const out = () => { if (t - t0 >= lim) { timedOut = true; return true; } return false; };
  function tick(dx, dy, dh) {
    x += dx; y += dy; h += dh; t += dt;
    const ds = Math.hypot(dx, dy);
    traveled += ds; turned += Math.abs(dh); dTot += ds; lastV = ds / dt; lastW = Math.abs(dh) / dt;
    while (evi < evs.length && (evs[evi].unit === "in" ? traveled : turned) >= evs[evi].at) { marks.push({ x, y, si, kind: "ev", ev: evs[evi], fi: frames.length }); evi++; }
    while (zi < zs.length && prog() >= zs[zi].at) { curMax = zs[zi].max; marks.push({ x, y, si, kind: "zone", z: zs[zi], fi: frames.length }); zi++; }
    if (++tick_n % 2 === 0) rec();
  }
  const vcap = m => cfg.v * clamp(m == null ? 12 : m, 0, 12) / 12;
  const capF = s => () => capFor(s, curMax);
  function straight(dist, vcf, chained) {
    const sg = Math.sign(dist) || 1, L = Math.abs(dist); let s = 0, v = 0; rev = sg < 0;
    const stopA = Math.min(cfg.a, decL);
    while (s < L - 0.02) {
      if (out()) break;
      const vc = vcf();
      const target = Math.min(vc, chained ? vc : Math.sqrt(2 * stopA * (L - s)) + 1);
      v = v < target ? Math.min(target, v + accL * dt) : Math.max(target, v - decL * dt);
      const ds = Math.min(Math.max(v, 2) * dt, L - s); s += ds;
      tick(sg * ds * Math.sin(h * D2R), sg * ds * Math.cos(h * D2R), 0);
    }
  }
  function rotateTo(target, wcf, alpha = 1800) {
    let w = 0;
    while (Math.abs(target - h) > 0.2) {
      if (out()) break;
      const rem = Math.abs(target - h), sg = Math.sign(target - h);
      const wt = Math.min(wcf(), Math.sqrt(2 * alpha * rem) + 5);
      w = w < wt ? Math.min(wt, w + alpha * dt) : Math.max(wt, w - 1.5 * alpha * dt);
      tick(0, 0, sg * Math.min(w * dt, rem));
    }
  }
  function rotAbout(px, py, dh) {
    const vx = x - px, vy = y - py, c = Math.cos(dh * D2R), s = Math.sin(dh * D2R);
    return [px + vx * c + vy * s, py - vx * s + vy * c];
  }
  function pivotTurn(target, pxFn, wcf, alpha = 900, floorW = 0) {
    let w = 0;
    while (Math.abs(target - h) > 0.2) {
      if (out()) break;
      const rem = Math.abs(target - h), sg = Math.sign(target - h);
      const wt = Math.max(Math.min(wcf(), Math.sqrt(2 * alpha * rem) + 5), Math.min(floorW, wcf()));
      w = w < wt ? Math.min(wt, w + alpha * dt) : Math.max(wt, w - 1.5 * alpha * dt);
      const dh = sg * Math.min(w * dt, rem), [px, py] = pxFn();
      const [nx, ny] = rotAbout(px, py, dh);
      tick(nx - x, ny - y, dh);
    }
  }
  function swingTo(target, driveDir, wcf) {
    const turnLeft = target < h, holdLeft = driveDir > 0 ? turnLeft : !turnLeft, half = cfg.track / 2;
    rev = driveDir < 0;
    pivotTurn(target, () => {
      const rx = Math.cos(h * D2R), ry = -Math.sin(h * D2R), s = holdLeft ? -1 : 1;
      return [x + s * half * rx, y + s * half * ry];
    }, wcf);
  }
  function chase(getT, dir, vcf, overturn, chained, carryV = 0, early = 0, earlyF = null) {
    let v = 0, best = 1e9; rev = dir < 0;
    const carry = chained && carryV > 0, floorV = carry ? capFor({ t: "ptp" }, carryV) : 0;
    for (;;) {
      if (out()) break;
      const vc = vcf();
      const T = getT(), dist = Math.hypot(T.ex - x, T.ey - y);
      if (dist < (earlyF ? earlyF() : carry ? Math.max(1, early) : chained ? Math.max(1, early) : 0.5)) break;
      if (dist > best + 0.4 && dist < 4) break;     // passed it
      best = Math.min(best, dist);
      let b = Math.atan2(T.cx - x, T.cy - y) * R2D; if (dir < 0) b += 180;
      const e = wrap180(b - h);
      let sc = Math.cos(e * D2R); if (!overturn && Math.abs(e) > 90) sc = 0;
      // RW with exit off and dir_change on slows down like a stop (no carry); speed::carry keeps min volts
      const vt = (carry ? Math.max(Math.min(vc, Math.max(5, 2.4 * dist)), Math.min(floorV, vc)) : Math.min(vc, Math.max(5, 2.4 * dist))) * Math.max(sc, 0);
      v = v < vt ? Math.min(vt, v + accL * dt) : vt;
      const w = dist < 2 ? 0 : clamp(e * 7, -cfg.w, cfg.w);
      const ds = v * dt * dir;
      if (v < 0.01 && Math.abs(w) < 0.01) break;
      tick(ds * Math.sin(h * D2R), ds * Math.cos(h * D2R), w * dt);
    }
  }
  function pursue(pts, reverse, vc, look) {
    const P = catmull(pts); const S = [0];
    for (let i = 1; i < P.length; i++) S.push(S[i - 1] + Math.hypot(P[i].x - P[i - 1].x, P[i].y - P[i - 1].y));
    const total = S[S.length - 1]; let ci = 0, v = 0; rev = reverse;
    for (;;) {
      if (out()) break;
      let bi = ci, bd = 1e9;
      for (let i = ci; i < Math.min(P.length, ci + 80); i++) { const d = Math.hypot(P[i].x - x, P[i].y - y); if (d < bd) { bd = d; bi = i; } }
      ci = bi;
      const remaining = total - S[ci], endD = Math.hypot(P[P.length - 1].x - x, P[P.length - 1].y - y);
      if (remaining < 0.8 && endD < 1.2) break;
      let li = ci; while (li < P.length - 1 && S[li] - S[ci] < look) li++;
      const hf = h + (reverse ? 180 : 0), dx = P[li].x - x, dy = P[li].y - y, Ld = Math.max(Math.hypot(dx, dy), 0.5);
      const lr = dx * Math.cos(hf * D2R) - dy * Math.sin(hf * D2R);
      const k = 2 * lr / (Ld * Ld);
      const vt = Math.min(vc, Math.sqrt(2 * accL * Math.max(remaining, endD)) + 2, Math.sqrt(120 / Math.max(Math.abs(k), 1e-3)));
      v = v < vt ? Math.min(vt, v + accL * dt) : vt;
      const ds = Math.max(v, 3) * dt;
      tick(ds * Math.sin(hf * D2R), ds * Math.cos(hf * D2R), clamp(ds * k * R2D, -cfg.w * dt, cfg.w * dt));
    }
  }
  const shortest = a => h + wrap180(a - h);
  function turnTarget(a, way) {
    if (!way) return shortest(a);
    if (way > 0) { let d = ((a - h) % 360 + 360) % 360; if (d > 355) d -= 360; return h + d; }
    let d = ((h - a) % 360 + 360) % 360; if (d > 355) d -= 360; return h - d;
  }

  const runStep = (s, i) => {
    const T = TYPES[s.t]; if (!T) { starts[i] = { x, y, h }; ends[i] = { t, x, y, h, dur: 0 }; return; }
    si = i; traveled = 0; turned = 0; evi = 0; timedOut = false; t0 = t;
    lim = s.time ? s.time / 1000 : 1e9;
    evs = (T.ev && s.ev ? s.ev : []).map(e => ({ ...e, at: +e.at || 0, unit: T.ev })).sort((a, b) => a.at - b.at);
    // speed changes part-way through, and this motion's accel/decel limits
    curStep = s; unit = T.ev || null; curMax = s.max == null ? 12 : clamp(+s.max, 0, 12); zi = 0;
    zs = zonesOf(s); accL = cfg.a; decL = 2 * cfg.a;
    if (T.slew) { if (+s.up > 0) accL = Math.min(cfg.a, cfg.v * 1000 / +s.up); if (+s.dn > 0) decL = Math.min(2 * cfg.a, cfg.v * 1000 / +s.dn); }
    if (T.pacc === "in" && +s.pacc > 0) accL = decL = +s.pacc;
    const angA = T.pacc === "deg" && +s.pacc > 0 ? +s.pacc : 1800;
    lastV = 0; lastW = 0;
    starts[i] = { x, y, h }; rec();
    const chained = s.exit === false;
    const vcf = capF(s);
    switch (s.t) {
      case "drive": straight(+s.dist || 0, vcf, chained); break;
      case "dprof": straight(+s.dist || 0, () => s.vmax > 0 ? +s.vmax : cfg.v * 0.8, chained); break;
      case "turn": rotateTo(turnTarget(+s.a || 0, +s.tdir), vcf); break;
      case "tprof": rotateTo(turnTarget(+s.a || 0, +s.tdir), () => s.vmax > 0 ? +s.vmax : 360, angA); break;
      case "swing": swingTo(shortest(+s.a || 0), +s.sdir || 1, vcf); break;
      case "stp": { let b = Math.atan2(s.x - x, s.y - y) * R2D + (s.dir < 0 ? 180 : 0); swingTo(shortest(b), +s.sdir || 1, vcf); break; }
      case "ttp": { let b = Math.atan2(s.x - x, s.y - y) * R2D + (s.dir < 0 ? 180 : 0); rotateTo(shortest(b), () => cfg.w); break; }
      case "curve": {
        const tgt = shortest(+s.a || 0), R = +s.r || 0.01, dlt = tgt - h;
        rev = !((R > 0 && dlt > 0) || (R < 0 && dlt < 0));
        const rx = Math.cos(h * D2R), ry = -Math.sin(h * D2R), cxp = x + R * rx, cyp = y + R * ry;
        pivotTurn(tgt, () => [cxp, cyp], vcf, Math.min(900, accL / (Math.abs(R) + cfg.track / 2) * R2D), chained && +s.carry > 0 ? capFor(s, +s.carry) : 0); break;
      }
      case "cptp": {
        // speed::curveTo: steer at the point, speed from the curve (drive limits still apply)
        const total = Math.hypot(s.x - x, s.y - y); curCurve = curvePts(s, total);
        const sg = +s.dir < 0 ? -1 : 1, endV = curCurve[curCurve.length - 1].v; rev = sg < 0;
        let v = 0; const ux = (s.x - x) / Math.max(total, 1e-6), uy = (s.y - y) / Math.max(total, 1e-6);
        for (;;) {
          if (out()) break;
          const dx = s.x - x, dy = s.y - y, dist = Math.hypot(dx, dy);
          if (dist < 0.5 || dx * ux + dy * uy <= 0) break;
          let vt = Math.min(curveAt(curCurve, traveled), cfg.v);
          vt = Math.max(vt, Math.min(endV > 1 ? endV : 4, dist * 4));
          v = v < vt ? Math.min(vt, v + cfg.a * dt) : Math.max(vt, v - 2 * cfg.a * dt);
          let b = Math.atan2(dx, dy) * R2D + (sg < 0 ? 180 : 0);
          const w = dist > 6 ? clamp(wrap180(b - h) * 7, -cfg.w, cfg.w) : 0;
          const ds = Math.min(v * dt, dist) * sg;
          tick(ds * Math.sin(h * D2R), ds * Math.cos(h * D2R), w * dt);
        }
        curCurve = null; break;
      }
      case "ptp": {
        const A = +s.decel || 0;
        if (A > 0) {
          // speed::decelInto: drive at speed, then brake evenly at A in/s^2 onto the point
          const dcf = () => { const v = lastV; return v * v / (2 * A) + 0.5; };
          chase(() => ({ ex: s.x, ey: s.y, cx: s.x, cy: s.y }), +s.dir || 1, vcf, !!s.over, true, s.max == null ? 12 : +s.max, 0, dcf);
          let v = lastV; const sg = +s.dir < 0 ? -1 : 1; rev = sg < 0;
          const ang = Math.atan2(s.x - x, s.y - y);
          for (let rem = Math.hypot(s.x - x, s.y - y); rem > 0.05;) {
            if (out()) break;
            v = Math.min(v, Math.sqrt(2 * A * rem)); if (v < 1.5) v = Math.min(1.5, rem / dt);
            const ds = Math.min(v * dt, rem); rem -= ds;
            tick(ds * Math.sin(ang), ds * Math.cos(ang), 0);
          }
        } else chase(() => ({ ex: s.x, ey: s.y, cx: s.x, cy: s.y }), +s.dir || 1, vcf, !!s.over, chained, +s.carry || 0, +s.early || 0);
        break;
      }
      case "pose": {
        const add = s.dir < 0 ? 180 : 0, lead = clamp(+s.lead || 0, 0, 0.6);
        chase(() => { const hyp = Math.hypot(s.x - x, s.y - y); return { ex: s.x, ey: s.y, cx: s.x - hyp * Math.sin((+s.a + add) * D2R) * lead, cy: s.y - hyp * Math.cos((+s.a + add) * D2R) * lead }; }, +s.dir || 1, vcf, !!s.over, chained, +s.carry || 0, +s.early || 0);
        break;
      }
      case "path": pursue([{ x, y }, ...(s.pts || [])], !!s.rev, s.vmax > 0 ? +s.vmax : cfg.v * 0.8, s.look > 0 ? +s.look : 12); break;
      case "wait": { const n = Math.round((+s.ms || 0) / 1000 / dt); for (let k = 0; k < n; k++) tick(0, 0, 0); break; }
      case "reset": resets.push({ si: i, x, y, h, s }); break;
      case "action": marks.push({ x, y, si: i, kind: "act" }); break;
    }
    while (evi < evs.length) { marks.push({ x, y, si: i, kind: "ev", ev: evs[evi], late: true, fi: frames.length }); evi++; }
    lastV = 0; lastW = 0; rec(); ends[i] = { t, x, y, h, timedOut, dur: t - t0, prog: prog(), unit, zLate: zs.length - zi };
    curStep = null; unit = null;
  };
  // walk the steps; Repeat start / Repeat end jump back until the count runs out
  const stack = []; let pc = 0, guard = 0;
  while (pc < r.steps.length && guard++ < 20000) {
    const s = r.steps[pc];
    if (s.t === "loop" || s.t === "loopEnd") {
      if (!starts[pc]) starts[pc] = { x, y, h };
      ends[pc] = { t, x, y, h, dur: 0 };
      if (s.t === "loop") { stack.push({ at: pc, left: Math.max(1, Math.round(+s.count || 1)) }); pc++; continue; }
      const top = stack[stack.length - 1];
      if (top && --top.left > 0) { pc = top.at + 1; continue; }
      stack.pop(); pc++; continue;
    }
    runStep(s, pc); pc++;
  }
  return { frames, starts, ends, marks, resets, total: t };
}
function poseAt(t) {
  const fr = sim.frames; if (!fr.length) return { x: 0, y: 0, h: 0 };
  if (t <= fr[0].t) return fr[0];
  let lo = 0, hi = fr.length - 1;
  if (t >= fr[hi].t) return fr[hi];
  while (hi - lo > 1) { const m = (lo + hi) >> 1; if (fr[m].t <= t) lo = m; else hi = m; }
  const a = fr[lo], b = fr[hi], u = (t - a.t) / Math.max(b.t - a.t, 1e-6);
  return { x: a.x + (b.x - a.x) * u, y: a.y + (b.y - a.y) * u, h: a.h + (b.h - a.h) * u, si: a.si, v: a.v + (b.v - a.v) * u, w: a.w + (b.w - a.w) * u, d: a.d + (b.d - a.d) * u };
}

// ---------------------------------------------------------------------------
// Code generation
// ---------------------------------------------------------------------------
function args(list, s) {
  // drop trailing defaults (exit = true, max = 12, overturn = false ...)
  const a = list.slice();
  while (a.length && a[a.length - 1].opt && a[a.length - 1].isDefault) a.pop();
  return a.map(v => v.v).join(", ");
}
const A = (v, isDefault) => ({ v, opt: isDefault !== undefined, isDefault });
function tail(s, extra = []) {
  const exit = s.exit !== false, max = s.max == null ? 12 : +s.max;
  const list = [A(exit ? "true" : "false", exit && max === 12 && extra.every(e => e.isDefault)), A(num(max), max === 12 && extra.every(e => e.isDefault)), ...extra];
  return list;
}
const wayName = w => w > 0 ? "clockwise" : "counterclockwise";
function genCall(s, st, o = {}) {
  switch (s.t) {
    case "drive": return `driveTo(${args([A(o.dist != null ? o.dist : num(s.dist)), A(num(s.time)), ...tail(s)])});`;
    case "turn": return `turnToAngle(${args([A(num(s.a)), ...(+s.tdir ? [A(wayName(+s.tdir))] : []), A(num(s.time)), ...tail(s)])});`;
    case "swing": return `swing(${args([A(`normalizeTarget(${num(s.a)})`), A(num(s.sdir || 1)), A(num(s.time)), ...tail(s)])});`;
    case "curve": return `curveCircle(${args([A(num(s.a)), A(num(s.r)), A(num(s.time)), ...tail(s)])});`;
    case "ptp": return `field::moveToPoint(${args([A(num(s.x)), A(num(s.y)), A(num(s.dir || 1)), A(num(s.time)), ...tail(s, [A(s.over ? "true" : "false", !s.over)])])});`;
    case "cptp": {
      const total = Math.hypot(s.x - st.x, s.y - st.y), pts = curvePts(s, total);
      return `speed::curveTo(${num(s.x)}, ${num(s.y)}, ${num(s.dir || 1)}, ${num(s.time)}, {${pts.map(p => `{${num(p.d, 1)}, ${num(p.v, 1)}}`).join(", ")}});`;
    }
    case "ttp": return `field::turnToPoint(${num(s.x)}, ${num(s.y)}, ${num(s.dir || 1)}, ${num(s.time)});`;
    case "stp": return `swing(${args([A(`field::angleTo(${num(s.x)}, ${num(s.y)}, ${num(s.dir || 1)})`), A(num(s.sdir || 1)), A(num(s.time)), ...tail(s)])});`;
    case "pose": return `field::boomerang(${args([A(num(s.x)), A(num(s.y)), A(num(s.dir || 1)), A(num(s.a)), A(num(s.lead)), A(num(s.time)), ...tail(s, [A(s.over ? "true" : "false", !s.over)])])});`;
    case "dprof": { const e = s.exit !== false, v = +s.vmax || 0; return `driveProfiled(${args([A(num(s.dist)), A(num(s.time)), A(e ? "true" : "false", e && !v), A(num(v), !v)])});`; }
    case "tprof": { const e = s.exit !== false, v = +s.vmax || 0; return `turnProfiled(${args([A(num(s.a)), ...(+s.tdir ? [A(wayName(+s.tdir))] : []), A(num(s.time)), A(e ? "true" : "false", e && !v), A(num(v), !v)])});`; }
    case "path": {
      const pts = [{ x: st.x, y: st.y }, ...(s.pts || [])].map(p => `{${num(p.x, 1)}, ${num(p.y, 1)}}`).join(", ");
      const e = s.exit !== false, v = +s.vmax || 0, lk = +s.look || 0, rv = !!s.rev;
      const path = `field::pathFromPoints({${pts}})`;
      if (s.ramsete) return `followPathRamsete(${args([A(path), A(num(s.time)), A(rv ? "true" : "false", !rv && e && !v), A(e ? "true" : "false", e && !v), A(num(v), !v)])});`;
      return `followPath(${args([A(path), A(num(s.time)), A(rv ? "true" : "false", !rv && e && !v && !lk), A(e ? "true" : "false", e && !v && !lk), A(num(v), !v && !lk), A(num(lk), !lk)])});`;
    }
    case "reset": {
      const L = []; if (s.sF) L.push("resetPositionFront();"); if (s.sB) L.push("resetPositionBack();"); if (s.sL) L.push("resetPositionLeft();"); if (s.sR) L.push("resetPositionRight();");
      return L.length ? L.join("\n") : "// lidar reset: no sensor picked";
    }
    case "wait": return `wait(${num(s.ms, 0)}, msec);`;
    case "action": return (s.code || "").trim() || "// (empty action)";
  }
  return "";
}
function fieldDesc(r) {
  const f = r.field || {}; return `${f.mode === "skills" ? "skills" : "match"} field, rotated ${f.rot || 0}°${f.mirror ? ", route mirrored left-right" : ""}`;
}
function genCode(r) {
  const fn = (r.fn || "auton_1").replace(/[^A-Za-z0-9_]/g, "_") || "auton_1", L = [];
  const comment = t => String(t).replace(/[\r\n]+/g, " ").trim();
  L.push(`// ${comment(r.name)} -- from 4610J Route Studio (${fieldDesc(r)})`);
  L.push(`void ${fn}() {`);
  L.push(`  field::setPose(${num(r.start.x)}, ${num(r.start.y)}, ${num(wrap180(r.start.h))});`);
  let ind = "  ", depth = 0;
  r.steps.forEach((s, i) => {
    const T = TYPES[s.t]; if (!T) return;
    if (s.t === "loopEnd") { if (depth > 0) { depth--; ind = ind.slice(2); L.push(ind + "}"); } return; }
    L.push("");
    if (s.note) L.push(`${ind}// ${comment(s.note)}`);
    if (s.t === "loop") {
      const v = depth ? "rep" + (depth + 1) : "rep";
      L.push(`${ind}for (int ${v} = 0; ${v} < ${Math.max(1, Math.round(+s.count || 1))}; ${v}++) {`);
      depth++; ind += "  "; return;
    }
    const call = genCall(s, sim.starts[i] || r.start);
    const evs = T.ev && s.ev && s.ev.length ? s.ev.slice().sort((a, b) => (+a.at) - (+b.at)) : [];
    const pre = speedSetup(s, T), zs = zonesOf(s).filter(z => s.t !== "drive" || z.at < Math.abs(+s.dist || 0));
    pre.forEach(l => L.push(ind + l));
    const resetAfter = pre.length > 0 || zs.some(z => z.min != null);
    const early = s.exit === false && +s.early > 0 && (s.t === "ptp" || s.t === "pose") ? `field::waitUntilNear(${num(s.x)}, ${num(s.y)}, ${num(s.early)});` : null;
    if (s.t === "ptp" && +s.decel > 0) { genDecel(s, call, evs, ind, L); return; }
    if (zs.length) genZoned(s, T, sim.starts[i] || r.start, zs, evs, ind, L);
    else if (early && !evs.length) { L.push(`${ind}runAsync([] { ${call} });`); L.push(`${ind}${early}  // hand off early`); L.push(`${ind}speed::handoff();`); }
    else if (evs.length) {
      L.push(`${ind}runAsync([] { ${call} });`);
      evs.forEach(e => {
        L.push(`${ind}${T.ev === "in" ? "waitUntilTraveled" : "waitUntilTurned"}(${num(+e.at || 0)});${e.note ? "  // " + comment(e.note) : ""}`);
        String(e.code || "").split("\n").map(l => l.trim()).filter(Boolean).forEach(l => L.push(ind + l));
      });
      if (early) { L.push(`${ind}${early}  // hand off early`); L.push(`${ind}speed::handoff();`); }
      else L.push(`${ind}waitForMotion();`);
    } else call.split("\n").forEach(l => L.push(ind + l));
    if (resetAfter) L.push(`${ind}speed::reset();`);
  });
  while (depth-- > 0) { ind = ind.slice(2); L.push(ind + "}  // Repeat end missing: added here"); }
  L.push("}");
  return L.join("\n");
}
// speed::slew / accel lines that go before a motion (its speed profile)
const slewOf = ms => +ms > 0 ? 120 / +ms : 24;     // ms to go 0 -> 12 V  ->  volts per 10 ms loop
function speedSetup(s, T) {
  const L = [];
  if (T.slew && (+s.up > 0 || +s.dn > 0)) {
    const d = [+s.up > 0 ? `0->12 V in ${num(s.up, 0)} ms` : "no accel limit", +s.dn > 0 ? `12->0 V in ${num(s.dn, 0)} ms` : "no decel limit"];
    L.push(`speed::slew(${num(slewOf(s.up), 3)}, ${num(slewOf(s.dn), 3)});  // ${d.join(", ")}`);
  }
  if (s.exit === false && +s.carry > 0 && !(s.t === "ptp" && +s.decel > 0) && (s.t === "ptp" || s.t === "pose" || s.t === "curve"))
    L.push(`speed::carry(${num(s.carry)});  // keep ${num(s.carry)} V through the end, then go straight into the next move`);
  if (T.pacc && +s.pacc > 0) L.push(T.pacc === "deg" ? `speed::turnAccel(${num(s.pacc)});  // deg/s^2` : `speed::accel(${num(s.pacc)});  // in/s^2`);
  return L;
}
// Drive to point that slows down evenly onto the point (picking up a standing pin without knocking it)
function genDecel(s, call, evs, ind, L) {
  const cm = t => String(t).replace(/[\r\n]+/g, " ").trim(), mx = s.max == null ? 12 : +s.max;
  const fwd = genCall({ ...s, exit: false }, null);
  L.push(`${ind}speed::carry(${num(mx)});  // full speed until it's time to brake`);
  if (evs.length) L.push(`${ind}speed::mark();`);
  L.push(`${ind}runAsync([] { ${fwd} });`);
  evs.forEach(e => {
    L.push(`${ind}speed::waitTraveled(${num(+e.at || 0)});${e.note ? "  // " + cm(e.note) : ""}`);
    String(e.code || "").split("\n").map(l => l.trim()).filter(Boolean).forEach(l => L.push(ind + l));
  });
  L.push(`${ind}speed::decelInto(${num(s.x)}, ${num(s.y)}, ${num(s.dir || 1)}, ${num(s.decel)}, ${num(s.time)}${s.exit === false ? ", false" : ""});  // brake at ${num(s.decel)} in/s^2 onto the point`);
  L.push(`${ind}speed::reset();`);
}
// A motion whose max/min volts change part-way through: split it where they change
function genZoned(s, T, st, zs, evs, ind, L) {
  const cm = t => String(t).replace(/[\r\n]+/g, " ").trim();
  const n = zs.length, maxK = k => k === 0 ? (s.max == null ? 12 : +s.max) : zs[k - 1].max;
  const exitK = k => k === n ? s.exit !== false : false;
  const unitW = T.ev === "in" ? "speed::waitTraveled" : "speed::waitTurned", u = T.ev === "in" ? "in" : "deg";
  L.push(`${ind}speed::mark();  // speed changes at ${zs.map(z => `${num(z.at)} ${u} -> ${num(z.max)} V${z.min != null ? ` (min ${num(z.min)} V)` : ""}`).join(", ")}`);
  if (s.t === "drive") {
    // driveTo chains natively: exit = false keeps full power right up to the split
    const sg = Math.sign(+s.dist) || 1, D = Math.abs(+s.dist), ch = [];
    for (let k = 0; k <= n; k++) {
      if (k > 0 && zs[k - 1].min != null) ch.push(`speed::minVolts(${num(zs[k - 1].min)});`);
      const end = k < n ? zs[k].at : D;
      ch.push(genCall({ ...s, max: maxK(k), exit: exitK(k) }, st, { dist: k === 0 ? num(sg * end) : `speed::to(${num(sg * end)})` }));
    }
    if (!evs.length) { ch.forEach(l => L.push(ind + l)); return; }
    L.push(`${ind}runAsync([] {`); ch.forEach(l => L.push(`${ind}  ${l}`)); L.push(`${ind}});`);
    evs.forEach(e => {
      L.push(`${ind}${unitW}(${num(+e.at || 0)});${e.note ? "  // " + cm(e.note) : ""}`);
      String(e.code || "").split("\n").map(l => l.trim()).filter(Boolean).forEach(l => L.push(ind + l));
    });
    L.push(`${ind}waitForMotion();`);
    return;
  }
  // everything else: run a piece async, end it at the split, start the next piece
  const seg = k => genCall({ ...s, max: maxK(k), exit: exitK(k) }, st);
  const items = [...zs.map((z, k) => ({ at: z.at, k: k + 1, z })), ...evs.map(e => ({ at: +e.at || 0, e }))].sort((a, b) => a.at - b.at || (a.z ? -1 : 1));
  L.push(`${ind}runAsync([] { ${seg(0)} });`);
  let blocking = false;
  items.forEach((it, j) => {
    L.push(`${ind}${unitW}(${num(it.at)});${it.e && it.e.note ? "  // " + cm(it.e.note) : ""}`);
    if (it.e) { String(it.e.code || "").split("\n").map(l => l.trim()).filter(Boolean).forEach(l => L.push(ind + l)); return; }
    L.push(`${ind}speed::handoff();`);
    if (it.z.min != null) L.push(`${ind}speed::minVolts(${num(it.z.min)});`);
    if (j === items.length - 1) { L.push(ind + seg(it.k)); blocking = true; }
    else L.push(`${ind}runAsync([] { ${seg(it.k)} });`);
  });
  if (!blocking) L.push(`${ind}waitForMotion();`);
}
function genPreview(r) {
  const fn = (r.fn || "auton_1").replace(/[^A-Za-z0-9_]/g, "_"), name = "PATH_" + fn.toUpperCase();
  const pts = []; let last = null;
  sim.frames.forEach(f => { if (!last || Math.hypot(f.x - last.x, f.y - last.y) >= 6) { pts.push(f); last = f; } });
  const end = sim.frames[sim.frames.length - 1]; if (end && last !== end && Math.hypot(end.x - last.x, end.y - last.y) > 1) pts.push(end);
  const rows = []; for (let i = 0; i < pts.length; i += 5) rows.push("  " + pts.slice(i, i + 5).map(p => `{${num(p.x, 1)}, ${num(p.y, 1)}}`).join(", ") + ",");
  return `\n\n// Brain-screen preview: put above AUTON_TABLE, then use PATH_OF(${name}) in its row\nstatic const AutonPathPoint ${name}[] = {\n${rows.join("\n")}\n};`;
}
function highlight(src) {
  return esc(src).split("\n").map(line => {
    const ci = line.indexOf("//");
    let code = ci >= 0 ? line.slice(0, ci) : line, cm = ci >= 0 ? line.slice(ci) : "";
    code = code.replace(/\b(void|true|false|static|const|clockwise|counterclockwise)\b/g, '<span class="kw">$1</span>')
      .replace(/\b([A-Za-z_][A-Za-z0-9_]*)(?=\()/g, '<span class="fn">$1</span>')
      .replace(/(^|[^A-Za-z_\d#&;])(-?\d+\.?\d*)/g, '$1<span class="nu">$2</span>');
    return code + (cm ? `<span class="cm">${cm}</span>` : "");
  }).join("\n");
}

// ---------------------------------------------------------------------------
// three.js scene
// ---------------------------------------------------------------------------
const cv = $("cv"), view = $("view");
const renderer = new THREE.WebGLRenderer({ canvas: cv, antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
renderer.outputEncoding = THREE.sRGBEncoding;
const scene = new THREE.Scene(); scene.background = new THREE.Color(0x16181b);
scene.add(new THREE.HemisphereLight(0xffffff, 0x3a3d42, 0.9));
const sun = new THREE.DirectionalLight(0xffffff, 0.7); sun.position.set(40, -50, 160); scene.add(sun);
const camTop = new THREE.OrthographicCamera(-80, 80, 80, -80, 0.1, 2000);
camTop.position.set(72, 72, 600); camTop.up.set(0, 1, 0); camTop.lookAt(72, 72, 0);
const camP = new THREE.PerspectiveCamera(38, 1, 0.5, 3000); camP.up.set(0, 0, 1); camP.position.set(72, -105, 150);
const ctlTop = new THREE.OrbitControls(camTop, cv);
ctlTop.enableRotate = false; ctlTop.screenSpacePanning = true; ctlTop.target.set(72, 72, 0);
ctlTop.mouseButtons = { LEFT: -1, MIDDLE: THREE.MOUSE.PAN, RIGHT: THREE.MOUSE.PAN };
ctlTop.touches = { ONE: -1, TWO: THREE.TOUCH.DOLLY_PAN }; ctlTop.minZoom = 0.6; ctlTop.maxZoom = 8; ctlTop.update();
const ctl3 = new THREE.OrbitControls(camP, cv);
ctl3.target.set(72, 72, 0); ctl3.maxPolarAngle = Math.PI * 0.49; ctl3.minDistance = 20; ctl3.maxDistance = 600; ctl3.update(); ctl3.enabled = false;
let cam = camTop, dirty = true;
ctlTop.addEventListener("change", () => dirty = true); ctl3.addEventListener("change", () => dirty = true);

function resize() {
  const w = view.clientWidth, h = view.clientHeight; if (!w || !h) return;
  renderer.setSize(w, h, false);
  const asp = w / h, half = 82;
  if (asp >= 1) { camTop.left = -half * asp; camTop.right = half * asp; camTop.top = half; camTop.bottom = -half; }
  else { camTop.left = -half; camTop.right = half; camTop.top = half / asp; camTop.bottom = -half / asp; }
  camTop.updateProjectionMatrix(); camP.aspect = asp; camP.updateProjectionMatrix(); dirty = true;
}
new ResizeObserver(resize).observe(view);

const M = (c, o = {}) => new THREE.MeshStandardMaterial({ color: c, roughness: 0.75, metalness: 0.05, ...o });
const MB = (c, o = {}) => new THREE.MeshBasicMaterial({ color: c, ...o });
const MAT = { yellow: M(0xf0d64a, { roughness: 0.55 }), red: M(0xc62a26, { roughness: 0.55 }), blue: M(0x2f8ee0, { roughness: 0.55 }), black: M(0x1e2023, { roughness: 0.6 }), hole: MB(0x0b0c0d), white: M(0xf2f3f5, { roughness: 0.5 }), grey: M(0x55595f), wall: M(0xdfe2e5, { roughness: 0.45, metalness: 0.25, transparent: true, opacity: 0.88 }), rail: M(0x9aa0a7, { metalness: 0.4, roughness: 0.4 }), tape: MB(0xc9cbe0), tapeR: MB(0xd33a33), tapeB: MB(0x2f8ee0) };

const fieldStatic = new THREE.Group(), fieldObjs = new THREE.Group(), fieldPivot = new THREE.Group(), staticLabels = new THREE.Group();
scene.add(staticLabels);
const fieldCad = new THREE.Group(); let fieldCadLoaded = false;
scene.add(fieldStatic, fieldPivot); fieldPivot.position.set(72, 72, 0); fieldPivot.add(fieldObjs); fieldObjs.position.set(-72, -72, 0);
function floorTexture() {
  // foam tiles: two greys like the real field (jerryio's TileColor66_71), interlocking seams, light grain
  const N = 2048, px = N / 144, c = document.createElement("canvas"); c.width = c.height = N;
  const ctx = c.getContext("2d");
  let seed = 7; const rnd = () => (seed = seed * 16807 % 2147483647) / 2147483647;
  for (let i = 0; i < 6; i++) for (let j = 0; j < 6; j++) {
    ctx.fillStyle = (i + j) % 2 ? "#383838" : "#3e3e3e"; ctx.fillRect(i * 24 * px, j * 24 * px, 24 * px, 24 * px);
  }
  for (let k = 0; k < 26000; k++) { ctx.fillStyle = `rgba(${rnd() < 0.5 ? "0,0,0" : "255,255,255"},${0.025 + rnd() * 0.03})`; ctx.fillRect(rnd() * N, rnd() * N, 2, 2); }
  ctx.strokeStyle = "rgba(0,0,0,.45)"; ctx.lineWidth = 2;
  for (let i = 1; i < 6; i++) {
    const p = i * 24 * px; ctx.beginPath();
    for (let t = 0; t < N; t += 3 * px) { const o = (Math.floor(t / (3 * px)) % 2 ? 1 : -1) * 0.35 * px; ctx.moveTo(p + o, t); ctx.lineTo(p + o, t + 3 * px); ctx.moveTo(t, p + o); ctx.lineTo(t + 3 * px, p + o); }
    ctx.stroke();
  }
  const tex = new THREE.CanvasTexture(c); tex.encoding = THREE.sRGBEncoding; tex.anisotropy = 4; return tex;
}
function buildStatic() {
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(144, 144), new THREE.MeshBasicMaterial({ map: floorTexture() }));
  floor.position.set(72, 72, 0); fieldStatic.add(floor);
  const under = new THREE.Mesh(new THREE.PlaneGeometry(156, 156), MB(0x1f2124)); under.position.set(72, 72, -0.05); fieldStatic.add(under);
  // perimeter: aluminium rails with a darker cap and posts every 24"
  const walls = [[72, -1.25, 149, 2.5], [72, 145.25, 149, 2.5], [-1.25, 72, 2.5, 144], [145.25, 72, 2.5, 144]];
  walls.forEach(w => {
    const m = new THREE.Mesh(new THREE.BoxGeometry(w[2], w[3], 11.5), MAT.wall); m.position.set(w[0], w[1], 5.75); fieldStatic.add(m);
    const cap = new THREE.Mesh(new THREE.BoxGeometry(w[2], w[3], 0.6), MAT.rail); cap.position.set(w[0], w[1], 11.8); fieldStatic.add(cap);
  });
  for (let k = 0; k <= 6; k++) [[k * 24, -1.25], [k * 24, 145.25], [-1.25, k * 24], [145.25, k * 24]].forEach(p => {
    const post = new THREE.Mesh(new THREE.BoxGeometry(2.7, 2.7, 12.2), MAT.rail); post.position.set(p[0], p[1], 6.1); fieldStatic.add(post);
  });
  // alliance goals hanging outside the side walls (red left, blue right)
  [[-1, 132, "r"], [-1, 12, "r"], [145, 132, "b"], [145, 12, "b"]].forEach(([x, y, c]) => {
    const o = new THREE.Group(); o.position.set(x, y, 0); fieldStatic.add(o);
    const s = x < 72 ? -1 : 1, mat = c === "r" ? MAT.red : MAT.blue;
    const back = new THREE.Mesh(new THREE.BoxGeometry(0.6, 7, 9), mat); back.position.set(s * 5.5, 0, 4.5); o.add(back);
    [-3.3, 3.3].forEach(dy => { const side = new THREE.Mesh(new THREE.BoxGeometry(5, 0.5, 9), mat); side.position.set(s * 3, dy * (1 - 0.15), 4.5); o.add(side); });
  });
  [[0, 0], [144, 0], [0, 144], [144, 144]].forEach((p, k) => {
    const s = makeLabel(k === 0 ? "(0,0)" : k === 3 ? "(144,144)" : "", "#9aa3ad", 26); if (!s) return;
    s.position.set(p[0] + (p[0] ? -7 : 7), p[1] + (p[1] ? 5.5 : -5.5), 13); staticLabels.add(s);
  });
  const n = makeLabel("N 0°", "#cfd4d9", 30); n.position.set(72, 152, 13); staticLabels.add(n);
}
function strip(x0, y0, x1, y1, w, mat, z = 0.06) {
  const L = Math.hypot(x1 - x0, y1 - y0), m = new THREE.Mesh(new THREE.PlaneGeometry(L, w), mat);
  m.position.set((x0 + x1) / 2, (y0 + y1) / 2, z); m.rotation.z = Math.atan2(y1 - y0, x1 - x0); return m;
}
function goalMesh(color, withPin) {
  // octagonal goal base with four feet, a hole for the pin, and (match neutral goals) a seated yellow pin
  const o = new THREE.Group();
  const body = new THREE.Mesh(new THREE.CylinderGeometry(2.55, 2.85, 3.2, 8), color); body.rotation.x = Math.PI / 2; body.rotation.y = Math.PI / 8; body.position.z = 1.6; o.add(body);
  for (let k = 0; k < 4; k++) { const f = new THREE.Mesh(new THREE.BoxGeometry(0.8, 0.9, 0.5), color); const a = k * Math.PI / 2; f.position.set(Math.cos(a) * 2.75, Math.sin(a) * 2.75, 0.25); f.rotation.z = a; o.add(f); }
  const hole = new THREE.Mesh(new THREE.CylinderGeometry(0.85, 0.85, 3.25, 20), MAT.hole); hole.rotation.x = Math.PI / 2; hole.position.z = 1.62; o.add(hole);
  if (withPin) { const p = new THREE.Mesh(new THREE.CylinderGeometry(1.55, 1.55, 6.5, 6), MAT.yellow); p.rotation.x = Math.PI / 2; p.position.z = 3.6; o.add(p); }
  return o;
}
function cupMesh(a, b, pin, rim) {
  const o = new THREE.Group();
  const h1 = new THREE.Mesh(new THREE.CylinderGeometry(1.6, 1.55, 2.2, 24, 1, false, 0, Math.PI), a);
  const h2 = new THREE.Mesh(new THREE.CylinderGeometry(1.6, 1.55, 2.2, 24, 1, false, Math.PI, Math.PI), b);
  [h1, h2].forEach(m => { m.rotation.x = Math.PI / 2; m.position.z = 1.1; o.add(m); });
  if (rim) { const r = new THREE.Mesh(new THREE.TorusGeometry(1.62, 0.16, 8, 32), MAT.white); r.position.z = 2.2; o.add(r); }
  if (pin) { const p = new THREE.Mesh(new THREE.CylinderGeometry(0.95, 0.95, 4.6, 6), MAT.yellow); p.rotation.x = Math.PI / 2; p.position.z = 2.3; o.add(p); }
  return o;
}
function crossMesh() {
  // pin cross: half white / half dark hub, four yellow arms ending in red (S, W) or blue (N, E) cones
  const o = new THREE.Group();
  o.add(cupMesh(MAT.white, MAT.grey, false, false)); o.children[0].scale.set(1, 1, 1);
  [[0, 1, MAT.blue], [1, 0, MAT.blue], [0, -1, MAT.red], [-1, 0, MAT.red]].forEach(a => {
    const arm = new THREE.Group(); arm.rotation.z = Math.atan2(a[1], a[0]) - Math.PI / 2;
    const mid = new THREE.Mesh(new THREE.CylinderGeometry(0.75, 1.05, 3.4, 6), MAT.yellow); mid.position.set(0, 3.3, 1.2); arm.add(mid);
    const tip = new THREE.Mesh(new THREE.CylinderGeometry(0.55, 1.25, 3.1, 20), a[2]); tip.position.set(0, 6.5, 1.25); arm.add(tip);
    o.add(arm);
  });
  return o;
}
function buildField(mode) {
  while (fieldObjs.children.length) fieldObjs.remove(fieldObjs.children[0]);
  if (fieldCadLoaded) {
    // the real field from its CAD; pins that only start in the neutral goals in a match hide for skills
    fieldCad.children.forEach(m => { m.visible = !(m.userData.tag === "matchPin" && mode === "skills"); });
    fieldObjs.add(fieldCad); fieldStatic.visible = false; dirty = true; return;
  }
  fieldStatic.visible = true;
  const g = fieldObjs, TW = 0.85;
  // tape: diamond + diagonals to the diamond's edge midpoints (doubled on the pin-cross diagonal)
  const dia = [[72, 96], [96, 72], [72, 48], [48, 72], [72, 96]];
  for (let i = 0; i < 4; i++) g.add(strip(dia[i][0], dia[i][1], dia[i + 1][0], dia[i + 1][1], TW, MAT.tape));
  const off = 1.2 / Math.SQRT2;
  [[11.6, 132.4, 60, 84], [84, 60, 132.4, 11.6]].forEach(l => { g.add(strip(l[0] - off, l[1] - off, l[2] - off, l[3] - off, TW, MAT.tape)); g.add(strip(l[0] + off, l[1] + off, l[2] + off, l[3] + off, TW, MAT.tape)); });
  [[11.6, 11.6, 60, 60], [84, 84, 132.4, 132.4]].forEach(l => g.add(strip(l[0], l[1], l[2], l[3], TW, MAT.tape)));
  baseLayout(mode).forEach(e => {
    if (e.t === "zone") {
      const mat = e.c === "r" ? MAT.tapeR : MAT.tapeB, inner = e.x0 === 0 ? e.x1 : e.x0, yIn = e.y0 === 0 ? e.y1 : e.y0;
      g.add(strip(inner, e.y0, inner, e.y1, 0.7, mat, 0.08)); g.add(strip(e.x0, yIn, e.x1, yIn, 0.7, mat, 0.08)); return;
    }
    let o;
    if (e.t === "goal") o = goalMesh(e.c === "r" ? MAT.red : e.c === "b" ? MAT.blue : MAT.black, e.c === "n" && mode !== "skills");
    else if (e.t === "cross") o = crossMesh();
    else if (e.t === "cup") o = e.c === "rb" ? cupMesh(MAT.red, MAT.blue, false, true) : cupMesh(MAT.white, MAT.grey, !!e.pin, false);
    else if (e.t === "loader") {
      o = new THREE.Group(); o.rotation.z = e.r * D2R;
      const m = new THREE.Mesh(new THREE.BoxGeometry(26.5, 2, 3.5), MAT.yellow); m.position.z = 1.75; o.add(m);
      const lip = new THREE.Mesh(new THREE.BoxGeometry(26.5, 0.4, 3.6), MAT.rail); lip.position.set(0, 0, 1.8); o.add(lip);
    }
    if (o) { o.position.set(e.x, e.y, 0); g.add(o); }
  });
  dirty = true;
}
function applyFieldOrientation() {
  const f = cur.field || {};
  fieldPivot.rotation.z = -(f.rot || 0) * D2R;
  fieldPivot.scale.x = 1;   // Mirror flips the route, never the field
  dirty = true;
}

// labels (canvas sprites, cached)
const labelCache = new Map();
function makeLabel(text, color = "#ffffff", px = 34, bg = null) {
  if (!text) return null;
  const key = text + color + px + bg;
  let tex = labelCache.get(key);
  const c = document.createElement("canvas"), ctx = c.getContext("2d");
  ctx.font = `600 ${px}px Inter, sans-serif`;
  const w = Math.ceil(ctx.measureText(text).width) + 16, h = px + 14;
  if (!tex) {
    c.width = w; c.height = h; ctx.font = `600 ${px}px Inter, sans-serif`;
    if (bg) { ctx.fillStyle = bg; ctx.beginPath(); ctx.roundRect ? ctx.roundRect(0, 0, w, h, h / 2) : ctx.rect(0, 0, w, h); ctx.fill(); }
    ctx.fillStyle = color; ctx.textBaseline = "middle"; ctx.textAlign = "center"; ctx.fillText(text, w / 2, h / 2 + 1);
    tex = new THREE.CanvasTexture(c); tex.encoding = THREE.sRGBEncoding; tex.userData = { w, h }; labelCache.set(key, tex);
  }
  const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, depthTest: false, transparent: true }));
  const k = 0.11; s.scale.set(tex.userData.w * k, tex.userData.h * k, 1); s.renderOrder = 10; return s;
}

// ---- route overlay -------------------------------------------------------
const overlay = new THREE.Group(); scene.add(overlay);
let handles = [];
function ribbon(pts, w, color, z, opacity = 1) {
  if (pts.length < 2) return null;
  const pos = [], idx = [];
  for (let i = 0; i < pts.length; i++) {
    const a = pts[Math.max(0, i - 1)], b = pts[Math.min(pts.length - 1, i + 1)];
    let tx = b.x - a.x, ty = b.y - a.y; const l = Math.hypot(tx, ty) || 1; tx /= l; ty /= l;
    pos.push(pts[i].x - ty * w / 2, pts[i].y + tx * w / 2, z, pts[i].x + ty * w / 2, pts[i].y - tx * w / 2, z);
    if (i) { const k = i * 2; idx.push(k - 2, k - 1, k, k - 1, k + 1, k); }
  }
  const g = new THREE.BufferGeometry(); g.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3)); g.setIndex(idx);
  const m = new THREE.Mesh(g, MB(color, { transparent: true, opacity, depthWrite: false, side: THREE.DoubleSide })); m.renderOrder = 2; return m;
}
function disc(x, y, r, color, z = 0.4, ring = null) {
  const g = new THREE.Group(); g.position.set(x, y, z);
  const d = new THREE.Mesh(new THREE.CircleGeometry(r, 24), MB(color, { depthTest: false, transparent: true })); d.renderOrder = 5; g.add(d);
  if (ring) { const rg = new THREE.Mesh(new THREE.RingGeometry(r, r + 0.5, 24), MB(ring, { depthTest: false, transparent: true })); rg.renderOrder = 6; g.add(rg); }
  return g;
}
function footprint(x, y, h, color, opacity = 1) {
  const g = new THREE.Group(); g.position.set(x, y, 0.3); g.rotation.z = -h * D2R;
  const w = cfg.fw / 2, l = cfg.fl / 2;
  const pts = [[-w, -l], [w, -l], [w, l], [-w, l], [-w, -l]].map(p => new THREE.Vector3(p[0], p[1], 0));
  const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts), new THREE.LineBasicMaterial({ color, transparent: true, opacity, depthTest: false }));
  line.renderOrder = 4; g.add(line);
  const arrow = new THREE.Mesh(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(-2.2, l - 4, 0), new THREE.Vector3(2.2, l - 4, 0), new THREE.Vector3(0, l - 0.6, 0)]), MB(color, { transparent: true, opacity, depthTest: false, side: THREE.DoubleSide }));
  arrow.renderOrder = 4; g.add(arrow);
  return g;
}
function beamEnd(sx, sy, ang) {
  const dx = Math.sin(ang * D2R), dy = Math.cos(ang * D2R); let best = 400;
  [[0, dx, sx], [144, dx, sx], [0, dy, sy], [144, dy, sy]].forEach(([w, d, s]) => { if (Math.abs(d) > 1e-6) { const t = (w - s) / d; if (t > 0 && t < best) best = t; } });
  return { x: sx + dx * best, y: sy + dy * best, d: best };
}
function lidarLines(x, y, h, which) {
  const g = new THREE.Group(), map = { front: 0, right: 90, back: 180, left: -90 };
  Object.keys(map).forEach(k => {
    if (which && !which[k]) return;
    const o = cfg.lidar[k], c = Math.cos(h * D2R), s = Math.sin(h * D2R);
    const sx = x + o[0] * c + o[1] * s, sy = y - o[0] * s + o[1] * c, e = beamEnd(sx, sy, h + map[k]);
    const r = ribbon([{ x: sx, y: sy }, { x: e.x, y: e.y }], 0.45, 0xff4d4d, 0.5, 0.9); if (r) g.add(r);
    const lb = makeLabel(`${k} ${num(e.d, 1)}"`, "#ffd0d0", 24, "rgba(20,0,0,.6)"); lb.position.set((sx + e.x) / 2, (sy + e.y) / 2, 1); g.add(lb);
  });
  return g;
}
function rebuildOverlay() {
  while (overlay.children.length) overlay.remove(overlay.children[0]);
  handles = [];
  if (!sim) return;
  // driven path, split into runs (step, direction)
  let run = [], key = null;
  const flush = () => {
    if (run.length > 1) {
      const isSel = key.si === sel, col = isSel ? 0x38bdf8 : key.rev ? 0xff8a3d : 0x8be04e;
      const m = ribbon(run, isSel ? 1.5 : 1.1, col, isSel ? 0.22 : 0.18, isSel ? 1 : 0.92); if (m) overlay.add(m);
    }
  };
  sim.frames.forEach(f => {
    const k = { si: f.si, rev: f.rev };
    if (!key || k.si !== key.si || k.rev !== key.rev) { const last = run[run.length - 1]; flush(); run = last ? [last] : []; key = k; }
    run.push(f);
  });
  flush();
  // start pose
  const st = cur.start;
  overlay.add(footprint(st.x, st.y, st.h, 0x4fd27e));
  const sd = disc(st.x, st.y, 1.9, sel === -1 ? 0x38bdf8 : 0x4fd27e, 0.45, 0x0b0d0f); overlay.add(sd);
  handles.push({ kind: "start", x: st.x, y: st.y });
  const hx = st.x + 11 * Math.sin(st.h * D2R), hy = st.y + 11 * Math.cos(st.h * D2R);
  overlay.add(ribbon([{ x: st.x, y: st.y }, { x: hx, y: hy }], 0.5, 0x4fd27e, 0.4));
  overlay.add(disc(hx, hy, 1.3, 0x4fd27e, 0.45, 0x0b0d0f)); handles.push({ kind: "startH", x: hx, y: hy });
  const sl = makeLabel("start", "#0b0d0f", 26, "#4fd27e"); sl.position.set(st.x, st.y - 4.2, 1); overlay.add(sl);
  // step handles
  cur.steps.forEach((s, i) => {
    const T = TYPES[s.t]; if (!T) return; const isSel = i === sel;
    if (T.pt) {
      overlay.add(disc(s.x, s.y, isSel ? 1.9 : 1.5, isSel ? 0x38bdf8 : 0xe9ecef, 0.45, 0x0b0d0f));
      handles.push({ kind: "pt", si: i, x: s.x, y: s.y });
      const lb = makeLabel(String(i + 1), "#0b0d0f", 24, isSel ? "#38bdf8" : "#e9ecef"); lb.position.set(s.x + 3, s.y + 3, 1); overlay.add(lb);
      if (T.hd) {
        const ax = s.x + 9 * Math.sin(s.a * D2R), ay = s.y + 9 * Math.cos(s.a * D2R);
        overlay.add(ribbon([{ x: s.x, y: s.y }, { x: ax, y: ay }], 0.45, isSel ? 0x38bdf8 : 0xe9ecef, 0.4));
        overlay.add(disc(ax, ay, 1.2, isSel ? 0x38bdf8 : 0xe9ecef, 0.45, 0x0b0d0f)); handles.push({ kind: "hd", si: i, x: ax, y: ay });
      }
    }
    if (T.wps) {
      (s.pts || []).forEach((p, wi) => {
        overlay.add(disc(p.x, p.y, isSel ? 1.6 : 1.1, isSel ? 0x38bdf8 : 0xb7c0c9, 0.45, 0x0b0d0f));
        handles.push({ kind: "wp", si: i, wi, x: p.x, y: p.y });
      });
      const lp = (s.pts || [])[(s.pts || []).length - 1];
      if (lp) { const lb = makeLabel(String(i + 1), "#0b0d0f", 24, isSel ? "#38bdf8" : "#b7c0c9"); lb.position.set(lp.x + 3, lp.y + 3, 1); overlay.add(lb); }
    }
  });
  // actions + timed events
  sim.marks.forEach(m => {
    if (m.kind === "zone") {
      const d = new THREE.Mesh(new THREE.CircleGeometry(0.95, 16), MB(0x38bdf8, { depthTest: false })); d.position.set(m.x, m.y, 0.56); d.renderOrder = 7; overlay.add(d);
      if (m.si === sel) { const lb = makeLabel(`${num(m.z.max, 1)} V`, "#0b0d0f", 22, "#38bdf8"); lb.position.set(m.x - 3.2, m.y - 2.6, 1); overlay.add(lb); }
      return;
    }
    const d = new THREE.Mesh(new THREE.CircleGeometry(1.05, 4), MB(0xfbbf24, { depthTest: false })); d.position.set(m.x, m.y, 0.55); d.renderOrder = 7; overlay.add(d);
  });
  // ghost of the selected step's end pose + its lidar beams
  if (sel >= 0 && sim.ends[sel]) { const e = sim.ends[sel]; overlay.add(footprint(e.x, e.y, e.h, 0x38bdf8, 0.9)); }
  sim.resets.filter(r => r.si === sel).forEach(r => overlay.add(lidarLines(r.x, r.y, r.h, { front: r.s.sF, back: r.s.sB, left: r.s.sL, right: r.s.sR })));
  if (activeTab === "robot") { const p = poseAt(playT); overlay.add(lidarLines(p.x, p.y, p.h)); }
  dirty = true;
}

// ---- robot model -----------------------------------------------------------
const robotRoot = new THREE.Group(), centerG = new THREE.Group(), yawG = new THREE.Group(), upG = new THREE.Group();
scene.add(robotRoot); robotRoot.add(centerG); centerG.add(yawG); yawG.add(upG);
let meshData = null;        // {groups:[{c:[r,g,b], p:Float32Array, i:Uint32Array}]}
let modelBox = null;
const UP_ROT = { "+Z": [0, 0, 0], "-Z": [Math.PI, 0, 0], "+Y": [Math.PI / 2, 0, 0], "-Y": [-Math.PI / 2, 0, 0], "+X": [0, -Math.PI / 2, 0], "-X": [0, Math.PI / 2, 0] };
function placeholderRobot() {
  const g = new THREE.Group(), half = cfg.track / 2;
  const chassis = new THREE.Mesh(new THREE.BoxGeometry(cfg.track - 1.2, 14, 1.6), M(0x8b939c, { metalness: 0.4, roughness: 0.45 })); chassis.position.z = 2.2; g.add(chassis);
  [[-1, 5], [1, 5], [-1, -5], [1, -5]].forEach(w => {
    const wh = new THREE.Mesh(new THREE.CylinderGeometry(1.375, 1.375, 1.1, 24), M(0x2a2d31)); wh.rotation.z = Math.PI / 2; wh.position.set(w[0] * half, w[1], 1.375); g.add(wh);
  });
  const lift = new THREE.Mesh(new THREE.BoxGeometry(cfg.track - 2, 2, 12), M(0xc8322c)); lift.position.set(0, -1, 9); g.add(lift);
  const claw = new THREE.Mesh(new THREE.BoxGeometry(6, 4, 3), M(0xe9ecef)); claw.position.set(0, 6.8, 5); g.add(claw);
  return g;
}
function buildModel() {
  while (upG.children.length) upG.remove(upG.children[0]);
  upG.rotation.set(0, 0, 0); yawG.rotation.set(0, 0, 0); centerG.position.set(0, 0, 0);
  if (!meshData) { upG.add(placeholderRobot()); modelBox = null; dirty = true; return; }
  meshData.groups.forEach(gr => {
    const geo = new THREE.BufferGeometry(); geo.setAttribute("position", new THREE.BufferAttribute(gr.p, 3)); geo.setIndex(new THREE.BufferAttribute(gr.i, 1));
    upG.add(new THREE.Mesh(geo, cadMaterial(gr.c)));
  });
  orientModel();
}
function orientMatrix() {
  const r = UP_ROT[cfg.up] || UP_ROT["+Z"];
  const mu = new THREE.Matrix4().makeRotationFromEuler(new THREE.Euler(r[0], r[1], r[2]));
  return new THREE.Matrix4().makeRotationZ(-(cfg.yaw || 0) * D2R).multiply(mu);
}
function orientedStats() {
  // bounding box + ground-contact (wheel) box in the oriented frame
  const m = orientMatrix(), v = new THREE.Vector3();
  const mn = [1e9, 1e9, 1e9], mx = [-1e9, -1e9, -1e9];
  meshData.groups.forEach(g => { for (let k = 0; k < g.p.length; k += 3) { v.set(g.p[k], g.p[k + 1], g.p[k + 2]).applyMatrix4(m); mn[0] = Math.min(mn[0], v.x); mn[1] = Math.min(mn[1], v.y); mn[2] = Math.min(mn[2], v.z); mx[0] = Math.max(mx[0], v.x); mx[1] = Math.max(mx[1], v.y); mx[2] = Math.max(mx[2], v.z); } });
  const zc = mn[2] + 0.6, wmn = [1e9, 1e9], wmx = [-1e9, -1e9];
  meshData.groups.forEach(g => { for (let k = 0; k < g.p.length; k += 3) { v.set(g.p[k], g.p[k + 1], g.p[k + 2]).applyMatrix4(m); if (v.z <= zc) { wmn[0] = Math.min(wmn[0], v.x); wmn[1] = Math.min(wmn[1], v.y); wmx[0] = Math.max(wmx[0], v.x); wmx[1] = Math.max(wmx[1], v.y); } } });
  return { mn, mx, wheel: { cx: (wmn[0] + wmx[0]) / 2, cy: (wmn[1] + wmx[1]) / 2, w: wmx[0] - wmn[0], l: wmx[1] - wmn[1] } };
}
function orientModel() {
  if (!meshData) { buildModel(); return; }
  const r = UP_ROT[cfg.up] || UP_ROT["+Z"];
  upG.rotation.set(r[0], r[1], r[2]); yawG.rotation.set(0, 0, -(cfg.yaw || 0) * D2R);
  modelBox = orientedStats();
  centerG.position.set(-cfg.cx, -cfg.cy, -modelBox.mn[2]);
  dirty = true;
}
function autoCenter() {
  if (!meshData) { toast("Load a robot model first"); return; }
  const s = orientedStats();
  cfg.cx = +s.wheel.cx.toFixed(3); cfg.cy = +s.wheel.cy.toFixed(3);
  cfg.fw = +Math.max(Math.abs(s.mx[0] - cfg.cx), Math.abs(s.mn[0] - cfg.cx)).toFixed(1) * 2;
  cfg.fl = +Math.max(Math.abs(s.mx[1] - cfg.cy), Math.abs(s.mn[1] - cfg.cy)).toFixed(1) * 2;
  saveCfg(); orientModel(); recompute(); renderRobotPane();
  toast(`Centered on the wheels: ${num(s.wheel.w, 1)}" wide × ${num(s.wheel.l, 1)}" long contact patch`);
}

// ---- STEP / STL / GLB import ---------------------------------------------
const OCCT_JS = "https://cdn.jsdelivr.net/npm/occt-import-js@0.0.22/dist/occt-import-js.js";
let occtPromise = null;
function setProg(p, msg) { $("mProgWrap").hidden = p == null; if (p != null) $("mProg").style.width = Math.round(p * 100) + "%"; if (msg) $("mStatus").textContent = msg; }
async function fetchWithProgress(url, label) {
  const res = await fetch(url); if (!res.ok) throw new Error(`${label}: HTTP ${res.status}`);
  const total = +res.headers.get("Content-Length") || 0, reader = res.body && res.body.getReader ? res.body.getReader() : null;
  if (!reader) return new Uint8Array(await res.arrayBuffer());
  const parts = []; let got = 0;
  for (;;) { const { done, value } = await reader.read(); if (done) break; parts.push(value); got += value.length; setProg(total ? got / total * 0.5 : 0.25, `${label}: ${(got / 1048576).toFixed(1)}${total ? " / " + (total / 1048576).toFixed(1) : ""} MB`); }
  const out = new Uint8Array(got); let o = 0; parts.forEach(p => { out.set(p, o); o += p.length; }); return out;
}
function loadScript(src) { return new Promise((ok, bad) => { const s = document.createElement("script"); s.src = src; s.onload = ok; s.onerror = () => bad(new Error("could not load " + src)); document.head.appendChild(s); }); }
function getOcct() {
  if (!occtPromise) occtPromise = (async () => {
    if (!window.occtimportjs) await loadScript(OCCT_JS);
    const wasm = await fetchWithProgress("occt-import-js.wasm", "Loading the STEP converter");
    return window.occtimportjs({ wasmBinary: wasm.buffer, locateFile: p => p });
  })().catch(e => { occtPromise = null; throw e; });
  return occtPromise;
}
function groupByColor(list) {
  // list: [{c:[r,g,b], p:ArrayLike, i:ArrayLike|null}] -> merged per colour
  const by = new Map();
  list.forEach(m => {
    const key = m.c.map(v => Math.round(v * 40)).join(",");
    if (!by.has(key)) by.set(key, { c: m.c, ps: [], is: [], n: 0 });
    const g = by.get(key), base = g.n, nv = m.p.length / 3;
    g.ps.push(m.p); const idx = m.i || Array.from({ length: nv }, (_, k) => k);
    const shifted = new Uint32Array(idx.length); for (let k = 0; k < idx.length; k++) shifted[k] = idx[k] + base;
    g.is.push(shifted); g.n += nv;
  });
  return { groups: [...by.values()].map(g => {
    const p = new Float32Array(g.n * 3); let o = 0; g.ps.forEach(a => { p.set(a, o); o += a.length; });
    const tot = g.is.reduce((s, a) => s + a.length, 0), i = new Uint32Array(tot); o = 0; g.is.forEach(a => { i.set(a, o); o += a.length; });
    return { c: g.c, p, i };
  }) };
}
function scaleMesh(md, units) {
  let mx = 0; md.groups.forEach(g => { for (let k = 0; k < g.p.length; k++) mx = Math.max(mx, Math.abs(g.p[k])); });
  let f = 1;
  if (units === "mm") f = 1 / 25.4; else if (units === "m") f = 39.37; else if (units === "auto") f = mx > 80 ? 1 / 25.4 : mx < 3 ? 39.37 : 1;
  if (f !== 1) md.groups.forEach(g => { for (let k = 0; k < g.p.length; k++) g.p[k] *= f; });
  return md;
}
async function importFile(file) {
  const ext = file.name.split(".").pop().toLowerCase();
  setProg(0.02, `Reading ${file.name}…`);
  const buf = new Uint8Array(await file.arrayBuffer());
  let md;
  if (ext === "step" || ext === "stp") {
    const occt = await getOcct();
    setProg(0.6, `Converting ${file.name} to a mesh… a full robot can take a minute`);
    await new Promise(r => setTimeout(r, 60));
    const res = occt.ReadStepFile(buf, { linearUnit: "inch", linearDeflectionType: "absolute_value", linearDeflection: 0.03, angularDeflection: 0.5 });
    if (!res || !res.success) throw new Error("the STEP file could not be read");
    md = groupByColor(res.meshes.map(m => ({ c: m.color || [0.62, 0.65, 0.69], p: Float32Array.from(m.attributes.position.array), i: m.index ? m.index.array : null })));
  } else if (ext === "stl") {
    const geo = new THREE.STLLoader().parse(buf.buffer);
    md = scaleMesh(groupByColor([{ c: [0.62, 0.65, 0.69], p: geo.attributes.position.array, i: null }]), cfg.units);
  } else if (ext === "glb" || ext === "gltf") {
    const gltf = await new Promise((ok, bad) => new THREE.GLTFLoader().parse(buf.buffer, "", ok, bad));
    const list = []; gltf.scene.updateMatrixWorld(true);
    gltf.scene.traverse(o => {
      if (!o.isMesh) return; const g = o.geometry.clone().applyMatrix4(o.matrixWorld), c = (o.material && o.material.color) || new THREE.Color(0.6, 0.6, 0.6);
      list.push({ c: [c.r, c.g, c.b], p: g.attributes.position.array, i: g.index ? g.index.array : null });
    });
    md = scaleMesh(groupByColor(list), cfg.units);
  } else throw new Error("use a .step, .stp, .stl or .glb file");
  const tris = md.groups.reduce((s, g) => s + g.i.length / 3, 0);
  meshData = md; cfg.cx = 0; cfg.cy = 0; buildModel();
  setProg(0.95, "Saving in this browser…");
  try { await idbSet("mesh", encodeMesh(md)); await idbSet("meshId", "local:" + Date.now()); } catch (e) {}
  setProg(null, `${file.name}: ${Math.round(tris).toLocaleString()} triangles. Check the up axis, then press "Center on drivetrain wheels".`);
  autoCenter();
}

// ---- compact mesh storage (IndexedDB + team asset) ------------------------
function b64(u8) { let s = ""; for (let i = 0; i < u8.length; i += 0x8000) s += String.fromCharCode.apply(null, u8.subarray(i, i + 0x8000)); return btoa(s); }
function unb64(str) { const s = atob(str), u = new Uint8Array(s.length); for (let i = 0; i < s.length; i++) u[i] = s.charCodeAt(i); return u; }
function encodeMesh(md) {
  return JSON.stringify({ v: 1, groups: md.groups.map(g => {
    const mn = [1e9, 1e9, 1e9], mx = [-1e9, -1e9, -1e9];
    for (let k = 0; k < g.p.length; k++) { const a = k % 3; mn[a] = Math.min(mn[a], g.p[k]); mx[a] = Math.max(mx[a], g.p[k]); }
    const q = new Int16Array(g.p.length);
    for (let k = 0; k < g.p.length; k++) { const a = k % 3, r = mx[a] - mn[a] || 1; q[k] = Math.round((g.p[k] - mn[a]) / r * 65535) - 32768; }
    return { c: g.c, mn, mx, p: b64(new Uint8Array(q.buffer)), i: b64(new Uint8Array(g.i.buffer)) };
  }) });
}
function decodeMesh(str) {
  const o = JSON.parse(str);
  return { groups: o.groups.map(g => {
    const qb = unb64(g.p), q = new Int16Array(qb.buffer, 0, qb.length / 2), p = new Float32Array(q.length);
    for (let k = 0; k < q.length; k++) { const a = k % 3, r = g.mx[a] - g.mn[a] || 1; p[k] = (q[k] + 32768) / 65535 * r + g.mn[a]; }
    const ib = unb64(g.i); return { c: g.c, p, i: new Uint32Array(ib.buffer, 0, ib.length / 4) };
  }) };
}
function idb() { return new Promise((ok, bad) => { const r = indexedDB.open("route-studio", 1); r.onupgradeneeded = () => r.result.createObjectStore("kv"); r.onsuccess = () => ok(r.result); r.onerror = () => bad(r.error); }); }
async function idbGet(k) { const d = await idb(); return new Promise((ok, bad) => { const r = d.transaction("kv").objectStore("kv").get(k); r.onsuccess = () => ok(r.result); r.onerror = () => bad(r.error); }); }
async function idbSet(k, v) { const d = await idb(); return new Promise((ok, bad) => { const t = d.transaction("kv", "readwrite"); t.objectStore("kv").put(v, k); t.oncomplete = ok; t.onerror = () => bad(t.error); }); }

// ---------------------------------------------------------------------------
// Editing on the field
// ---------------------------------------------------------------------------
const ray = new THREE.Raycaster(), ground = new THREE.Plane(new THREE.Vector3(0, 0, 1), 0);
function groundAt(ev) {
  const r = cv.getBoundingClientRect(), ndc = new THREE.Vector2((ev.clientX - r.left) / r.width * 2 - 1, -(ev.clientY - r.top) / r.height * 2 + 1);
  ray.setFromCamera(ndc, cam); const p = new THREE.Vector3(); return ray.ray.intersectPlane(ground, p) ? p : null;
}
function hitHandle(ev) {
  const r = cv.getBoundingClientRect(), mx = ev.clientX - r.left, my = ev.clientY - r.top;
  let best = null, bd = 16; const v = new THREE.Vector3();
  for (let i = handles.length - 1; i >= 0; i--) {
    const h = handles[i]; v.set(h.x, h.y, 0.4).project(cam);
    const d = Math.hypot((v.x + 1) / 2 * r.width - mx, (1 - v.y) / 2 * r.height - my);
    if (d < bd) { bd = d; best = h; }
  }
  return best;
}
const snap = (v, ev) => ev.altKey ? Math.round(v * 100) / 100 : Math.round(v * 2) / 2;
let drag = null, downAt = null;
cv.addEventListener("pointerdown", ev => {
  if (ev.button !== 0) return;
  const h = hitHandle(ev);
  if (h) {
    pushUndo(); drag = h; cv.setPointerCapture(ev.pointerId);
    ctlTop.enabled = false; ctl3.enabled = false; ev.preventDefault();
    if (h.si != null && h.si !== sel) { selectStep(h.si, true); }
    if (h.kind === "start" || h.kind === "startH") selectStep(-1, true);
    return;
  }
  downAt = { x: ev.clientX, y: ev.clientY };
});
cv.addEventListener("pointermove", ev => {
  const p = groundAt(ev);
  if (p) hudCursor = `cursor  x ${num(p.x, 1).padStart(5)}  y ${num(p.y, 1).padStart(5)}`;
  if (drag && p) {
    const X = clamp(snap(p.x, ev), 0, F), Y = clamp(snap(p.y, ev), 0, F);
    if (drag.kind === "start") { cur.start.x = X; cur.start.y = Y; }
    else if (drag.kind === "startH") { cur.start.h = stepAngle(Math.atan2(p.x - cur.start.x, p.y - cur.start.y) * R2D, ev); }
    else if (drag.kind === "pt") { const s = cur.steps[drag.si]; s.x = X; s.y = Y; }
    else if (drag.kind === "hd") { const s = cur.steps[drag.si]; s.a = stepAngle(Math.atan2(p.x - s.x, p.y - s.y) * R2D, ev); }
    else if (drag.kind === "wp") { const w = cur.steps[drag.si].pts[drag.wi]; w.x = X; w.y = Y; }
    recompute(true); renderStartFields(); renderInspectorValues();
  }
  updateHud();
});
const stepAngle = (a, ev) => { a = wrap180(a); return ev.shiftKey ? Math.round(a / 15) * 15 : Math.round(a); };
function endDrag(ev) {
  if (drag) { drag = null; ctlTop.enabled = cam === camTop; ctl3.enabled = cam === camP; changed(); return; }
  if (downAt && Math.hypot(ev.clientX - downAt.x, ev.clientY - downAt.y) < 5) {
    const p = groundAt(ev);
    if (p && p.x >= 0 && p.x <= F && p.y >= 0 && p.y <= F) {
      const s = cur.steps[sel];
      if (ev.shiftKey && s && TYPES[s.t].wps) { pushUndo(); s.pts.push({ x: snap(p.x, ev), y: snap(p.y, ev) }); changed(); }
      else if ($("clickAdd").getAttribute("aria-pressed") === "true") { insertStep("ptp", { x: snap(p.x, ev), y: snap(p.y, ev) }); }
    }
  }
  downAt = null;
}
cv.addEventListener("pointerup", endDrag);
cv.addEventListener("pointercancel", () => { drag = null; downAt = null; ctlTop.enabled = cam === camTop; ctl3.enabled = cam === camP; });
cv.addEventListener("contextmenu", e => e.preventDefault());

// ---------------------------------------------------------------------------
// Routine editing
// ---------------------------------------------------------------------------
let redoStack = [];
function pushUndo() { undoStack.push(JSON.stringify(cur)); if (undoStack.length > 80) undoStack.shift(); redoStack = []; }
function redo() { if (!redoStack.length) { toast("Nothing to redo"); return; } undoStack.push(JSON.stringify(cur)); cur = JSON.parse(redoStack.pop()); sel = Math.min(sel, cur.steps.length - 1); buildField(cur.field.mode); applyFieldOrientation(); changed(); renderAll(); }
function undo() { if (!undoStack.length) { toast("Nothing to undo"); return; } redoStack.push(JSON.stringify(cur)); cur = JSON.parse(undoStack.pop()); sel = Math.min(sel, cur.steps.length - 1); buildField(cur.field.mode); applyFieldOrientation(); changed(); renderAll(); }
function recompute(live) {
  sim = simulate(cur);
  if (!playing && !live) playT = sel >= 0 && sim.ends[sel] ? sim.ends[sel].t : 0;
  if (live && drag) playT = drag.si != null && sim.ends[drag.si] ? sim.ends[drag.si].t : 0;
  if (live && !spDrag) setTimeout(drawStepChart, 0);
  if (live && !cvDrag) setTimeout(drawCurveChart, 0);
  rebuildOverlay(); updateTimeline(); updateRobotPose(); renderStepsMeta();
  if (activeTab === "code") renderCode();
}

// ---- whole-route speed graph (under the field) --------------------------------
let rcMode = "d", rcOn = true, rcHover = null;
try { rcOn = localStorage.getItem("rs.spd") !== "0"; rcMode = localStorage.getItem("rs.spdx") === "t" ? "t" : "d"; } catch (e) {}
function setRouteChart(on) {
  rcOn = on; $("spd").hidden = !on; $("spdBtn").setAttribute("aria-pressed", String(on));
  try { localStorage.setItem("rs.spd", on ? "1" : "0"); } catch (e) {}
  drawRouteChart();
}
function drawRouteChart() {
  const cv = $("spdCv"); if (!cv || !rcOn || !sim) return;
  const W = cv.clientWidth, H = cv.clientHeight, dpr = window.devicePixelRatio || 1; if (!W || !H) return;
  if (cv.width !== Math.round(W * dpr) || cv.height !== Math.round(H * dpr)) { cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); }
  const g = cv.getContext("2d"); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, W, H);
  const fr = sim.frames, byT = rcMode === "t", key = f => byT ? f.t : f.d;
  const xEnd = Math.max(key(fr[fr.length - 1]) || 0, byT ? 1 : 12);
  const vTop = Math.max(cfg.v, ...fr.map(f => f.v)) * 1.08;
  const L = 32, R = 16, Tp = 8, B = 20, pw = W - L - R, ph = H - Tp - B;
  const X = v => L + v / xEnd * pw, Y = v => Tp + ph - v / vTop * ph;
  cv._map = { L, pw, xEnd };
  g.font = "10.5px JetBrains Mono, monospace";
  // step bands: selected step highlighted, step numbers along the top
  cur.steps.forEach((s, i) => {
    const a = sim.starts[i], e = sim.ends[i]; if (!e || !(e.dur > 0.005)) return;
    const f0 = fr.find(f => f.si === i); if (!f0) return;
    const x0 = X(key(f0)), x1 = X(byT ? e.t : (fr.filter(f => f.si === i).pop() || f0).d);
    if (i === sel) { g.fillStyle = "rgba(56,189,248,.16)"; g.fillRect(x0, Tp, Math.max(x1 - x0, 2), ph); }
    g.strokeStyle = "rgba(255,255,255,.07)"; g.beginPath(); g.moveTo(Math.round(x0) + 0.5, Tp); g.lineTo(Math.round(x0) + 0.5, Tp + ph); g.stroke();
    if (x1 - x0 > 14 || i === sel) { g.fillStyle = i === sel ? "#38bdf8" : "#7a828c"; g.textAlign = "left"; g.textBaseline = "top"; g.fillText(String(i + 1), x0 + 3, Tp + 2); }
  });
  // axes
  g.strokeStyle = "rgba(255,255,255,.10)"; g.fillStyle = "#8a929b"; g.textAlign = "right"; g.textBaseline = "middle";
  const nice = r => { const m = 10 ** Math.floor(Math.log10(r)), n = r / m; return (n < 1.5 ? 1 : n < 3.5 ? 2 : n < 7.5 ? 5 : 10) * m; };
  const yS = nice(vTop / 3), xS = nice(xEnd / 8);
  for (let v = 0; v <= vTop; v += yS) { g.beginPath(); g.moveTo(L, Math.round(Y(v)) + 0.5); g.lineTo(L + pw, Math.round(Y(v)) + 0.5); g.stroke(); g.fillText(num(v, 0), L - 5, Y(v)); }
  g.textAlign = "center"; g.textBaseline = "top";
  for (let v = 0; v <= xEnd + 1e-6; v += xS) g.fillText(num(v, 0), X(v), Tp + ph + 4);
  g.textAlign = "right"; g.fillText(byT ? "s" : "in", W - 2, Tp + ph + 4);
  // max-volt caps for driving steps (dashed)
  g.setLineDash([4, 4]); g.strokeStyle = "rgba(230,232,234,.45)"; g.lineWidth = 1.2; g.beginPath();
  let pen = false;
  fr.forEach(f => { const s = cur.steps[f.si], T = s && TYPES[s.t]; if (f.c == null || !T || T.ev !== "in") { pen = false; return; } const x = X(key(f)), y = Y(f.c); if (!pen) { g.moveTo(x, y); pen = true; } else g.lineTo(x, y); });
  g.stroke(); g.setLineDash([]);
  // speed, coloured by direction
  g.lineWidth = 2; g.lineJoin = "round";
  const colOf = f => f.si === sel ? "#38bdf8" : f.rev ? "#ff8a3d" : "#8be04e";
  for (let k = 1; k < fr.length;) {
    const c = colOf(fr[k]); g.strokeStyle = c; g.beginPath(); g.moveTo(X(key(fr[k - 1])), Y(fr[k - 1].v));
    while (k < fr.length && colOf(fr[k]) === c) { g.lineTo(X(key(fr[k])), Y(fr[k].v)); k++; }
    g.stroke();
  }
  // action and speed-change ticks
  sim.marks.forEach(m => {
    if (m.kind === "act") return; const f = sim.frames[Math.min(m.fi, sim.frames.length - 1)]; if (!f) return;
    g.fillStyle = m.kind === "zone" ? "#38bdf8" : "#fbbf24"; g.fillRect(X(key(f)) - 1, Tp + ph - 7, 2, 7);
  });
  // playhead
  const p = poseAt(playT), px = X(byT ? playT : p.d || 0);
  g.strokeStyle = "#ffffff"; g.lineWidth = 1; g.beginPath(); g.moveTo(Math.round(px) + 0.5, Tp); g.lineTo(Math.round(px) + 0.5, Tp + ph); g.stroke();
  g.fillStyle = "#ffffff"; g.beginPath(); g.arc(px, Y(p.v || 0), 3.5, 0, Math.PI * 2); g.fill();
  const rd = $("spdRead");
  if (rd) {
    const f = rcHover != null ? frameAtX(rcHover) : null, q = f || p, s = cur.steps[q.si];
    rd.textContent = `${f ? "" : "now  "}${num(q.d || 0, 1)} in · ${num(q.t != null && f ? q.t : playT, 2)} s · ${num(q.v || 0, 0)} in/s${q.w > 1 ? ` · ${num(q.w, 0)} °/s` : ""}${s ? ` · step ${q.si + 1} ${TYPES[s.t] ? TYPES[s.t].l.toLowerCase() : ""}` : ""}`;
  }
}
function frameAtX(mx) {
  const cv = $("spdCv"), m = cv && cv._map; if (!m || !sim) return null;
  const v = clamp((mx - m.L) / m.pw, 0, 1) * m.xEnd, byT = rcMode === "t";
  let lo = 0, hi = sim.frames.length - 1;
  while (hi - lo > 1) { const md = (lo + hi) >> 1; if ((byT ? sim.frames[md].t : sim.frames[md].d) <= v) lo = md; else hi = md; }
  // in distance mode a turn in place keeps d still: take the first frame that reaches it
  return sim.frames[lo];
}
function changed() { recompute(); renderStepList(); renderInspector(); scheduleSave(); }
function defaultsFor(t) {
  const o = { id: uid(), t, note: "" }, T = TYPES[t]; T.f.forEach(f => o[f.k] = f.d); if (T.ev) o.ev = [];
  if (T.zone) o.zones = []; if (T.curve) o.curve = [{ d: 0, v: 0 }, { d: 8, v: 50 }, { d: 20, v: 50 }]; if (T.slew) { o.up = 0; o.dn = 0; } if (T.pacc) o.pacc = 0;
  return o;
}
function insertStep(t, at) {
  pushUndo();
  const s = defaultsFor(t), base = sel >= 0 && sim.ends[sel] ? sim.ends[sel] : { ...cur.start };
  const ahead = (d, side = 0) => ({ x: clamp(base.x + d * Math.sin((base.h + side) * D2R), 3, 141), y: clamp(base.y + d * Math.cos((base.h + side) * D2R), 3, 141) });
  if (TYPES[t].pt) { const p = at || ahead(24); s.x = +num(p.x, 1); s.y = +num(p.y, 1); if (s.t === "pose") s.a = Math.round(wrap180(base.h)); }
  if (TYPES[t].wps) { const p1 = ahead(18, -20), p2 = ahead(34, 15); s.pts = [{ x: +num(p1.x, 1), y: +num(p1.y, 1) }, { x: +num(p2.x, 1), y: +num(p2.y, 1) }]; }
  if (t === "turn" || t === "tprof" || t === "swing" || t === "curve") s.a = Math.round(wrap180(base.h + 90));
  cur.steps.splice(sel + 1, 0, s); sel = sel + 1; selAnchor = sel;
  if (t === "loop") cur.steps.splice(sel + 1, 0, defaultsFor("loopEnd"));   // a Repeat start comes with its end
  changed(); scrollSel();
}
function selectStep(i, quiet) {
  if (!quiet || selAnchor < 0) selAnchor = i;
  sel = i; playing = false; setPlayBtn();
  playT = i >= 0 && sim.ends[i] ? sim.ends[i].t : 0;
  rebuildOverlay(); updateTimeline(); updateRobotPose(); renderStepList(); renderInspector();
  if (!quiet) scrollSel();
}
function scrollSel() { const el = document.querySelector(`.step[aria-current=true]`); if (el && el.scrollIntoView) el.scrollIntoView({ block: "nearest" }); }

// ---------------------------------------------------------------------------
// Panel rendering
// ---------------------------------------------------------------------------
let activeTab = "route";
function stepSummary(s) {
  const d = v => (+v > 0 ? "fwd" : "back");
  switch (s.t) {
    case "drive": case "dprof": return `${num(s.dist, 1)} in`;
    case "turn": case "tprof": return `→ ${num(s.a, 0)}°${+s.tdir ? (+s.tdir > 0 ? " cw" : " ccw") : ""}`;
    case "swing": return `→ ${num(s.a, 0)}° ${d(s.sdir)}`;
    case "curve": return `→ ${num(s.a, 0)}° r ${num(s.r, 1)}`;
    case "ptp": return `(${num(s.x, 1)}, ${num(s.y, 1)}) ${d(s.dir)}`;
    case "cptp": return `(${num(s.x, 1)}, ${num(s.y, 1)}) ${d(s.dir)} → ${num(+s.endV || 0, 0)} in/s`;
    case "ttp": case "stp": return `face (${num(s.x, 1)}, ${num(s.y, 1)})`;
    case "pose": return `(${num(s.x, 1)}, ${num(s.y, 1)}) ${num(s.a, 0)}° ${d(s.dir)}`;
    case "path": return `${(s.pts || []).length} pts${s.rev ? " back" : ""}${s.ramsete ? " ramsete" : ""}`;
    case "reset": return ["F", "B", "L", "R"].filter(k => s["s" + k]).join(" ") || "none";
    case "action": return (s.code || "").split("\n")[0] || "—";
    case "wait": return `${s.ms} ms`;
    case "loop": return `${Math.max(1, Math.round(+s.count || 1))}× until Repeat end`;
    case "loopEnd": return "back to Repeat start";
  }
  return "";
}
let selAnchor = -1, clip = null, dragFrom = -1;
function selRange() { if (sel < 0) return null; const a = selAnchor >= 0 && selAnchor < cur.steps.length ? selAnchor : sel; return [Math.min(a, sel), Math.max(a, sel)]; }
function copySteps(cut) {
  const r = selRange(); if (!r) return;
  clip = JSON.parse(JSON.stringify(cur.steps.slice(r[0], r[1] + 1)));
  try { navigator.clipboard.writeText(JSON.stringify(clip)).catch(() => {}); } catch (e) {}
  if (cut) { pushUndo(); cur.steps.splice(r[0], r[1] - r[0] + 1); sel = Math.min(r[0], cur.steps.length - 1); selAnchor = sel; changed(); }
  toast(`${cut ? "Cut" : "Copied"} ${clip.length} step${clip.length > 1 ? "s" : ""}`);
}
function pasteSteps() {
  if (!clip || !clip.length) { toast("Nothing copied yet"); return; }
  pushUndo();
  const items = clip.map(s => ({ ...JSON.parse(JSON.stringify(s)), id: uid() }));
  const at = selRange() ? selRange()[1] + 1 : cur.steps.length;
  cur.steps.splice(at, 0, ...items); selAnchor = at; sel = at + items.length - 1; changed();
  toast(`Pasted ${items.length} step${items.length > 1 ? "s" : ""}`);
}
function renderStepList() {
  const ol = $("steps"), rg = selRange();
  let depth = 0;
  ol.innerHTML = cur.steps.map((s, i) => {
    const T = TYPES[s.t] || { l: s.t }, dot = T.g === "Mechanisms + notes" ? "#fbbf24" : T.g === "Localization" ? "#ff4d4d" : T.g === "Loops" ? "#c084fc" : "#8be04e";
    if (s.t === "loopEnd") depth = Math.max(0, depth - 1);
    const pad = depth * 14; if (s.t === "loop") depth++;
    const inRange = rg && i >= rg[0] && i <= rg[1];
    return `<li draggable="true" data-i="${i}" style="margin-left:${pad}px"><button class="step${inRange && i !== sel ? " inrange" : ""}" data-i="${i}" aria-current="${i === sel}"><span class="n">${i + 1}</span><span><span class="t"><span class="dot" style="background:${dot}"></span>${esc(T.l)}</span><br><span class="s">${esc(s.note ? s.note : stepSummary(s))}</span></span><span class="m" id="meta${i}"></span></button></li>`;
  }).join("") || `<li class="hint">No steps yet. Click the field or pick from "Add step".</li>`;
  ol.querySelectorAll(".step").forEach(b => b.addEventListener("click", e => {
    const i = +b.dataset.i;
    if (e.shiftKey && sel >= 0) { if (selAnchor < 0) selAnchor = sel; sel = i; renderStepList(); renderInspector(); return; }
    selAnchor = i; selectStep(i);
  }));
  ol.querySelectorAll("li[draggable]").forEach(li => {
    li.addEventListener("dragstart", e => { dragFrom = +li.dataset.i; li.classList.add("dragging"); try { e.dataTransfer.setData("text/plain", String(dragFrom)); e.dataTransfer.effectAllowed = "move"; } catch (x) {} });
    li.addEventListener("dragend", () => { li.classList.remove("dragging"); ol.querySelectorAll(".dropbefore,.dropafter").forEach(n => n.classList.remove("dropbefore", "dropafter")); });
    li.addEventListener("dragover", e => {
      e.preventDefault(); const r = li.getBoundingClientRect(), after = e.clientY > r.top + r.height / 2;
      ol.querySelectorAll(".dropbefore,.dropafter").forEach(n => n.classList.remove("dropbefore", "dropafter"));
      li.classList.add(after ? "dropafter" : "dropbefore");
    });
    li.addEventListener("drop", e => {
      e.preventDefault(); const to0 = +li.dataset.i, r = li.getBoundingClientRect(), after = e.clientY > r.top + r.height / 2;
      if (dragFrom < 0) return;
      let to = to0 + (after ? 1 : 0);
      pushUndo(); const [m] = cur.steps.splice(dragFrom, 1); if (to > dragFrom) to--; cur.steps.splice(to, 0, m);
      sel = to; selAnchor = to; dragFrom = -1; changed();
    });
  });
  renderStepsMeta();
}
function renderStepsMeta() {
  cur.steps.forEach((s, i) => {
    const el = $("meta" + i), e = sim && sim.ends[i]; if (!el || !e) return;
    const evn = (s.ev || []).length, zn = zonesOf(s).length, sp = (+s.up > 0 || +s.dn > 0 || +s.pacc > 0);
    el.innerHTML = `${e.dur > 0.005 ? e.dur.toFixed(2) + " s" : ""}${evn ? `<br>${evn} action${evn > 1 ? "s" : ""}` : ""}${zn || sp ? `<br>${zn ? `${zn} speed chg` : "ramp"}` : ""}${e.timedOut ? "<br><b>times out</b>" : ""}`;
  });
}
function renderStartFields() {
  if (document.activeElement !== $("sx")) $("sx").value = num(cur.start.x, 2);
  if (document.activeElement !== $("sy")) $("sy").value = num(cur.start.y, 2);
  if (document.activeElement !== $("sh")) $("sh").value = num(wrap180(cur.start.h), 1);
}
function fieldInput(s, f) {
  const id = `f_${f.k}`;
  if (f.kind === "bool") return `<label class="c"><input type="checkbox" id="${id}" ${s[f.k] ? "checked" : ""}> ${esc(f.l)}</label>`;
  if (f.kind === "sel") return `<label class="f">${esc(f.l)}<select id="${id}">${f.opts.map(o => `<option value="${o[0]}" ${+s[f.k] === o[0] ? "selected" : ""}>${esc(o[1])}</option>`).join("")}</select></label>`;
  if (f.kind === "code") return `<label class="f" style="grid-column:1/-1">${esc(f.l)}<textarea id="${id}" rows="3" spellcheck="false">${esc(s[f.k] || "")}</textarea></label><label class="f" style="grid-column:1/-1">Insert a function<select id="preset"><option value="">Pick one…</option>${PRESETS.map(p => `<option>${esc(p)}</option>`).join("")}</select></label>`;
  return `<label class="f">${esc(f.l)}<input type="number" id="${id}" step="${f.step || 1}" value="${esc(s[f.k] ?? "")}"></label>`;
}
function renderInspector() {
  const box = $("insp");
  if (sel < 0 || !cur.steps[sel]) {
    box.innerHTML = `<div class="insp"><h4><span>Start pose</span></h4><p class="hint" style="margin:0">Drag the green dot to move the robot, and its handle to aim it. Click the field to add a drive-to-point; pick other motions from "Add step". Shift-click adds a waypoint to a selected path. Hold Shift while aiming to snap 15°, Alt to skip the half-inch snap.</p></div>`;
    return;
  }
  const s = cur.steps[sel], T = TYPES[s.t];
  const evUnit = T.ev === "in" ? "in" : "°";
  let html = `<div class="insp"><h4><span>${sel + 1}. ${esc(T.l)}</span><button class="btn" id="iUp" title="Move up">↑</button><button class="btn" id="iDn" title="Move down">↓</button><button class="btn" id="iDup">Copy</button><button class="btn dng" id="iDel">Delete</button></h4>`;
  html += `<label class="f" style="margin-bottom:8px">Note (becomes a comment)<input type="text" id="f_note" value="${esc(s.note || "")}" placeholder="what this step is for"></label>`;
  html += `<div class="grid2">${T.f.map(f => fieldInput(s, f)).join("")}</div>`;
  if (T.wps) {
    html += `<div class="sec"><h3>Waypoints (the path starts where the robot is)</h3>${(s.pts || []).map((p, i) => `<div class="grid3" style="margin-bottom:4px;grid-template-columns:minmax(0,1fr) minmax(0,1fr) auto"><input type="number" step="0.5" data-wx="${i}" value="${num(p.x, 2)}" aria-label="Waypoint ${i + 1} X"><input type="number" step="0.5" data-wy="${i}" value="${num(p.y, 2)}" aria-label="Waypoint ${i + 1} Y"><button class="btn dng" data-wdel="${i}" aria-label="Remove waypoint">×</button></div>`).join("")}<button class="btn" id="wAdd">Add waypoint</button><p class="hint">Or Shift-click the field.</p></div>`;
  }
  if (T.ev) {
    html += `<div class="sec"><h3>Actions during this move</h3>${(s.ev || []).map((e, i) => `<div class="ev"><label class="f">After ${evUnit}<input type="number" step="1" data-ea="${i}" value="${esc(e.at)}"></label><div><textarea rows="2" data-ec="${i}" spellcheck="false" placeholder="cascade_pid(300);">${esc(e.code || "")}</textarea><input type="text" data-en="${i}" value="${esc(e.note || "")}" placeholder="note" style="margin-top:4px"></div><button class="btn dng" data-edel="${i}" aria-label="Remove action" style="margin-top:17px">×</button></div>`).join("")}<button class="btn" id="eAdd">Add action at a distance</button><p class="hint">Runs the move with runAsync(), waits until it has ${T.ev === "in" ? "travelled" : "turned"} that far, runs your code, then waits for the move to finish.</p></div>`;
  }
  if (T.zone || T.slew || T.pacc) html += speedSection(s, T);
  if (T.curve) html += curveSection(s);
  const e = sim.ends[sel];
  if (e) html += `<p class="hint">Ends at (${num(e.x, 1)}, ${num(e.y, 1)}) heading ${num(wrap180(e.h), 0)}° after ${e.dur.toFixed(2)} s.</p>${e.timedOut ? `<p class="warnline">Runs out of time before it finishes: raise the time limit or the speed.</p>` : ""}`;
  html += `</div>`;
  box.innerHTML = html;
  const on = (id, ev, fn) => { const el = $(id); if (el) el.addEventListener(ev, fn); };
  T.f.forEach(f => on(`f_${f.k}`, "change", ev => { pushUndo(); const el = ev.target; s[f.k] = f.kind === "bool" ? el.checked : f.kind === "sel" ? +el.value : f.kind === "code" ? el.value : (el.value === "" ? f.d : +el.value); changed(); }));
  on("f_note", "change", ev => { pushUndo(); s.note = ev.target.value; changed(); });
  on("preset", "change", ev => { if (!ev.target.value) return; pushUndo(); s.code = ((s.code || "").trim() ? s.code.trim() + "\n" : "") + ev.target.value; changed(); });
  on("iDel", "click", () => { pushUndo(); cur.steps.splice(sel, 1); sel = Math.min(sel, cur.steps.length - 1); changed(); });
  on("iDup", "click", () => { pushUndo(); const c = JSON.parse(JSON.stringify(s)); c.id = uid(); cur.steps.splice(sel + 1, 0, c); sel++; selAnchor = sel; changed(); });
  on("iUp", "click", () => { if (sel < 1) return; pushUndo(); cur.steps.splice(sel - 1, 0, cur.steps.splice(sel, 1)[0]); sel--; selAnchor = sel; changed(); });
  on("iDn", "click", () => { if (sel >= cur.steps.length - 1) return; pushUndo(); cur.steps.splice(sel + 1, 0, cur.steps.splice(sel, 1)[0]); sel++; selAnchor = sel; changed(); });
  on("wAdd", "click", () => { pushUndo(); const l = s.pts[s.pts.length - 1] || sim.starts[sel]; s.pts.push({ x: clamp(l.x + 12, 3, 141), y: clamp(l.y, 3, 141) }); changed(); });
  on("eAdd", "click", () => { pushUndo(); s.ev = s.ev || []; s.ev.push({ at: T.ev === "in" ? 6 : 45, code: "", note: "" }); changed(); });
  box.querySelectorAll("[data-wx],[data-wy]").forEach(el => el.addEventListener("change", () => { pushUndo(); const i = +(el.dataset.wx ?? el.dataset.wy); s.pts[i][el.dataset.wx != null ? "x" : "y"] = +el.value; changed(); }));
  box.querySelectorAll("[data-wdel]").forEach(el => el.addEventListener("click", () => { pushUndo(); s.pts.splice(+el.dataset.wdel, 1); changed(); }));
  box.querySelectorAll("[data-ea]").forEach(el => el.addEventListener("change", () => { pushUndo(); s.ev[+el.dataset.ea].at = +el.value; changed(); }));
  box.querySelectorAll("[data-ec]").forEach(el => el.addEventListener("change", () => { pushUndo(); s.ev[+el.dataset.ec].code = el.value; changed(); }));
  box.querySelectorAll("[data-en]").forEach(el => el.addEventListener("change", () => { pushUndo(); s.ev[+el.dataset.en].note = el.value; changed(); }));
  box.querySelectorAll("[data-edel]").forEach(el => el.addEventListener("click", () => { pushUndo(); s.ev.splice(+el.dataset.edel, 1); changed(); }));
  if (T.zone || T.slew || T.pacc) wireSpeedSection(s, T, box);
  if (T.curve) wireCurveSection(s, box);
}

// ---- speed curve editor ("Drive to point (speed curve)") ----------------------
function stepTotal(i) { const s = cur.steps[i], st = sim.starts[i] || cur.start; return Math.max(1, Math.hypot(s.x - st.x, s.y - st.y)); }
function curveSection(s) {
  const pts = s.curve || [];
  let h = `<div class="sec"><h3>Speed curve · ${num(stepTotal(sel), 1)} in to the point</h3><div class="chartbox"><canvas id="cvCurve" height="190" aria-label="Speed against distance for this step; drag the points"></canvas><div class="chartread" id="cvRead"></div></div>`;
  h += `<p class="legendline"><span><i class="dash"></i>your curve</span><span><i style="background:var(--accent)"></i>simulated</span><span><i style="background:var(--sel);border-radius:50%;width:8px;height:8px"></i>drag · click to add · double-click to remove</span></p>`;
  h += `<div class="row" style="margin-top:6px;gap:6px">${[["Smooth stop", "stop"], ["Slow to cruise", "cruise"], ["Fast + gentle end", "gentle"]].map(p => `<button class="btn" data-cpre="${p[1]}">${p[0]}</button>`).join("")}</div>`;
  h += `<div style="margin-top:8px">${pts.map((p, i) => `<div class="zrow" style="grid-template-columns:minmax(0,1fr) minmax(0,1fr) 28px"><label class="f">At in<input type="number" step="0.5" data-cd="${i}" value="${esc(p.d)}"></label><label class="f">Speed in/s<input type="number" step="1" min="0" data-cv="${i}" value="${esc(p.v)}"></label><button class="btn dng" data-cdel="${i}" aria-label="Remove point" style="margin-top:17px">×</button></div>`).join("")}<button class="btn" id="cAdd">Add point</button></div>`;
  h += `<p class="hint">The robot tracks this speed against inches driven (straight lines between points) while it steers at the point; the last point is the point itself, at "Speed at the point". End above 0 to slow down and keep rolling into the next move. Your drivetrain tops out near ${num(cfg.v, 0)} in/s (Robot tab).</p></div>`;
  return h;
}
let cvDrag = null;
function drawCurveChart() {
  const cv = $("cvCurve"); if (!cv || sel < 0) return;
  const s = cur.steps[sel]; if (!s || s.t !== "cptp") return;
  const total = stepTotal(sel), pts = curvePts(s, total), ser = stepSeries(sel);
  const W = cv.clientWidth || 340, H = 190, dpr = window.devicePixelRatio || 1;
  cv.width = W * dpr; cv.height = H * dpr; const g = cv.getContext("2d"); g.setTransform(dpr, 0, 0, dpr, 0, 0);
  const css = getComputedStyle(document.documentElement), col = k => css.getPropertyValue(k).trim() || "#888";
  const ink3 = col("--ink3"), line = col("--line"), acc = col("--accent");
  const vTop = Math.max(cfg.v, ...pts.map(p => p.v), ...ser.map(q => q.v)) * 1.08;
  const L = 34, R = 26, Tp = 18, B = 20, pw = W - L - R, ph = H - Tp - B;
  const X = d => L + d / total * pw, Y = v => Tp + ph - v / vTop * ph;
  cv._map = { L, Tp, pw, ph, total, vTop, X, Y };
  g.clearRect(0, 0, W, H); g.font = "10.5px JetBrains Mono, monospace"; g.fillStyle = ink3; g.strokeStyle = line; g.lineWidth = 1;
  const nice = r => { const m = 10 ** Math.floor(Math.log10(r)), n = r / m; return (n < 1.5 ? 1 : n < 3.5 ? 2 : n < 7.5 ? 5 : 10) * m; };
  const yS = nice(vTop / 4), xS = nice(total / 5);
  g.textAlign = "right"; g.textBaseline = "middle";
  for (let v = 0; v <= vTop; v += yS) { g.beginPath(); g.moveTo(L, Math.round(Y(v)) + .5); g.lineTo(L + pw, Math.round(Y(v)) + .5); g.stroke(); g.fillText(num(v, 0), L - 5, Y(v)); }
  g.textAlign = "center"; g.textBaseline = "top";
  for (let d = 0; d <= total + 1e-6; d += xS) g.fillText(num(d, 0), X(d), Tp + ph + 5);
  g.textAlign = "left"; g.fillText("in/s", 4, 2); g.fillText("in", L + pw + 6, Tp + ph + 5);
  (s.ev || []).forEach(ev => { g.fillStyle = "#fbbf24"; g.fillRect(X(+ev.at || 0) - 1, Tp, 2, ph); });
  if (ser.length > 1) {
    g.beginPath(); g.moveTo(X(ser[0].p), Y(0)); ser.forEach(q => g.lineTo(X(q.p), Y(q.v))); g.lineTo(X(ser[ser.length - 1].p), Y(0)); g.closePath();
    g.globalAlpha = .18; g.fillStyle = acc; g.fill(); g.globalAlpha = 1;
    g.beginPath(); ser.forEach((q, k) => k ? g.lineTo(X(q.p), Y(q.v)) : g.moveTo(X(q.p), Y(q.v))); g.strokeStyle = acc; g.lineWidth = 2; g.stroke();
  }
  g.setLineDash([5, 4]); g.strokeStyle = ink3; g.lineWidth = 1.6; g.beginPath(); pts.forEach((p, k) => k ? g.lineTo(X(p.d), Y(p.v)) : g.moveTo(X(p.d), Y(p.v))); g.stroke(); g.setLineDash([]);
  g.fillStyle = "#38bdf8"; g.strokeStyle = "#0b0d0f"; g.lineWidth = 1.5;
  (s.curve || []).forEach((p, k) => { if (+p.d >= total - 0.05) return; g.beginPath(); g.arc(X(clamp(+p.d, 0, total)), Y(+p.v || 0), cvDrag && cvDrag.i === k ? 6.5 : 5, 0, Math.PI * 2); g.fill(); g.stroke(); });
  g.beginPath(); g.rect(X(total) - 5, Y(+s.endV || 0) - 5, 10, 10); g.fill(); g.stroke();
}
function wireCurveSection(s, box) {
  s.curve = s.curve || [];
  const sortC = () => s.curve.sort((a, b) => a.d - b.d);
  box.querySelectorAll("[data-cd]").forEach(el => el.addEventListener("change", () => { pushUndo(); s.curve[+el.dataset.cd].d = Math.max(0, +el.value || 0); sortC(); changed(); }));
  box.querySelectorAll("[data-cv]").forEach(el => el.addEventListener("change", () => { pushUndo(); s.curve[+el.dataset.cv].v = Math.max(0, +el.value || 0); changed(); }));
  box.querySelectorAll("[data-cdel]").forEach(el => el.addEventListener("click", () => { pushUndo(); s.curve.splice(+el.dataset.cdel, 1); changed(); }));
  const ca = $("cAdd"); if (ca) ca.addEventListener("click", () => { pushUndo(); const t = stepTotal(sel), l = s.curve[s.curve.length - 1]; const d = l ? (l.d + t) / 2 : t / 2; s.curve.push({ d: +num(d, 1), v: l ? l.v : 30 }); sortC(); changed(); });
  box.querySelectorAll("[data-cpre]").forEach(el => el.addEventListener("click", () => {
    pushUndo(); const t = stepTotal(sel), top = Math.round(cfg.v * 0.85);
    const P = { stop: [[0, 0], [Math.min(8, t * .25), top], [t * .55, top]], cruise: [[0, 0], [Math.min(8, t * .25), top], [t * .55, top], [t * .85, 18]], gentle: [[0, 0], [Math.min(6, t * .2), cfg.v], [t * .7, cfg.v], [t * .9, 12]] }[el.dataset.cpre];
    s.curve = P.map(q => ({ d: +num(q[0], 1), v: +num(q[1], 0) })); s.endV = el.dataset.cpre === "stop" ? 0 : el.dataset.cpre === "cruise" ? 18 : 6; changed();
  }));
  const cv = $("cvCurve"); if (!cv) return;
  drawCurveChart();
  const local = ev => { const r = cv.getBoundingClientRect(); return [ev.clientX - r.left, ev.clientY - r.top]; };
  const toVals = (mx, my) => { const m = cv._map; return [clamp((mx - m.L) / m.pw * m.total, 0, m.total), clamp((m.Tp + m.ph - my) / m.ph * m.vTop, 0, m.vTop)]; };
  const hit = (mx, my) => { const m = cv._map; let best = null, bd = 11;
    s.curve.forEach((p, k) => { if (+p.d >= m.total - 0.05) return; const d = Math.hypot(m.X(+p.d) - mx, m.Y(+p.v) - my); if (d < bd) { bd = d; best = k; } });
    const de = Math.hypot(m.X(m.total) - mx, m.Y(+s.endV || 0) - my); if (de < bd) best = "end"; return best; };
  cv.addEventListener("pointerdown", ev => { const [mx, my] = local(ev), k = hit(mx, my);
    if (k != null) { cvDrag = { i: k, moved: false }; cv.setPointerCapture(ev.pointerId); ev.preventDefault(); } else cvDrag = { add: true, x: mx, y: my }; });
  cv.addEventListener("pointermove", ev => { const [mx, my] = local(ev), [d, v] = toVals(mx, my);
    $("cvRead").textContent = `${num(d, 1)} in · ${num(v, 0)} in/s`;
    cv.style.cursor = cvDrag && cvDrag.i != null ? "grabbing" : hit(mx, my) != null ? "grab" : "crosshair";
    if (!cvDrag || cvDrag.i == null) return;
    if (!cvDrag.moved) pushUndo(); cvDrag.moved = true;
    if (cvDrag.i === "end") s.endV = Math.round(v); else { const p = s.curve[cvDrag.i]; p.d = +num(Math.min(d, cv._map.total - 0.5), 1); p.v = Math.round(v); }
    recompute(true); drawCurveChart(); });
  cv.addEventListener("pointerup", ev => { if (!cvDrag) return; const dd = cvDrag; cvDrag = null;
    if (dd.add) { const [mx, my] = local(ev); if (Math.hypot(mx - dd.x, my - dd.y) < 5) { const [d, v] = toVals(mx, my); pushUndo(); s.curve.push({ d: +num(d, 1), v: Math.round(v) }); sortC(); changed(); } return; }
    if (dd.moved) { sortC(); changed(); } else drawCurveChart(); });
  cv.addEventListener("dblclick", ev => { const [mx, my] = local(ev), k = hit(mx, my); if (k != null && k !== "end") { pushUndo(); s.curve.splice(k, 1); changed(); } });
  cv.addEventListener("pointerleave", () => { $("cvRead").textContent = ""; });
}

// ---- per-step speed section: chart + speed changes + accel ramps ----------------
function speedSection(s, T) {
  const u = T.ev === "in" ? "in" : "°", su = T.ev === "in" ? "in/s" : "°/s";
  let h = `<div class="sec"><h3>Speed profile</h3><div class="chartbox"><canvas id="spStep" height="170" aria-label="Speed against ${T.ev === "in" ? "distance" : "angle"} for this step"></canvas><div class="chartread" id="spStepRead"></div></div>`;
  h += `<p class="legendline"><span><i style="background:var(--accent)"></i>simulated ${su}</span>${T.zone ? `<span><i class="dash"></i>max volts</span><span><i style="background:var(--sel);border-radius:50%;width:8px;height:8px"></i>drag to change</span>` : ""}${T.ev ? `<span><i style="background:#fbbf24;width:3px"></i>action</span>` : ""}</p>`;
  if (T.zone) {
    const zs = s.zones || [];
    h += `<div style="margin-top:8px">${zs.map((z, i) => `<div class="zrow"><label class="f">After ${u}<input type="number" step="1" data-za="${i}" value="${esc(z.at)}"></label><label class="f">Max V<input type="number" step="0.5" min="0" max="12" data-zm="${i}" value="${esc(z.max ?? "")}"></label><label class="f">Min V<input type="number" step="0.5" min="0" max="12" data-zn="${i}" value="${esc(z.min ?? "")}" placeholder="same"></label><button class="btn dng" data-zdel="${i}" aria-label="Remove speed change" style="margin-top:17px">×</button></div>`).join("")}`;
    h += `<button class="btn" id="zAdd">Add speed change</button></div>`;
    const e = sim.ends[sel], late = e && e.zLate ? zonesOf(s).slice(-e.zLate) : [];
    if (late.length) h += `<p class="warnline">The move ends after ${num(e.prog, 1)} ${u}, before the change at ${late.map(z => num(z.at, 1) + " " + u).join(", ")}.</p>`;
    h += `<p class="hint">After the robot has ${T.ev === "in" ? "driven" : "turned"} that far, max volts switch (and min volts, RW's <code>min_output</code>, if you set one; RW only uses it while a motion chains). Click the chart to add one, drag the dots to move them, double-click a dot to remove it.</p>`;
  }
  if (T.slew) {
    h += `<div class="grid2" style="margin-top:8px"><label class="f">Ramp up: ms to full power<input type="number" step="50" min="0" id="spUp" value="${esc(+s.up || 0)}" placeholder="0"></label><label class="f">Ramp down: ms from full power<input type="number" step="50" min="0" id="spDn" value="${esc(+s.dn || 0)}" placeholder="0"></label></div>`;
    h += `<p class="hint">0 keeps the robot's own slew (robot-config.cpp). Longer ramps are gentler starts and stops (less wheel slip, steadier stacks); they become <code>speed::slew()</code> for this move only.</p>`;
  }
  if (T.pacc) {
    h += `<div class="grid2" style="margin-top:8px"><label class="f">Acceleration ${T.pacc === "deg" ? "°/s²" : "in/s²"}<input type="number" step="${T.pacc === "deg" ? 50 : 10}" min="0" id="spAcc" value="${esc(+s.pacc || 0)}"></label></div>`;
    h += `<p class="hint">0 keeps <code>${T.pacc === "deg" ? "profile_turn_accel" : "profile_max_accel"}</code> from robot-config.cpp. Lower is a softer ramp up and down.</p>`;
  }
  return h + `</div>`;
}
function stepSeries(i) {
  // this step's frames as [progress, speed, cap] in its own units
  const T = TYPES[cur.steps[i].t], ang = T.ev === "deg";
  return sim.frames.filter(f => f.si === i).map(f => ({ p: f.p, v: ang ? f.w : f.v, c: f.c, t: f.t }));
}
let spDrag = null;
function drawStepChart() {
  const cv = $("spStep"); if (!cv || sel < 0) return;
  const s = cur.steps[sel], T = TYPES[s.t], ang = T.ev === "deg";
  const W = cv.clientWidth || 340, H = 170, dpr = window.devicePixelRatio || 1;
  cv.width = W * dpr; cv.height = H * dpr; const g = cv.getContext("2d"); g.setTransform(dpr, 0, 0, dpr, 0, 0);
  const css = getComputedStyle(document.documentElement), col = k => css.getPropertyValue(k).trim() || "#888";
  const ink3 = col("--ink3"), line = col("--line"), acc = col("--accent"), selc = "#38bdf8";
  const ser = stepSeries(sel), e = sim.ends[sel], zs = zonesOf(s);
  const pEnd = Math.max(e ? e.prog : 0, ...zs.map(z => z.at), s.t === "drive" ? Math.abs(+s.dist || 0) : 0, ang ? 30 : 6);
  const vTop = Math.max(T.zone ? capFor(s, 12) : 0, ...ser.map(q => q.v), 10) * 1.08;
  const L = 34, R = 26, Tp = 18, B = 20, pw = W - L - R, ph = H - Tp - B;
  const X = p => L + p / pEnd * pw, Y = v => Tp + ph - v / vTop * ph;
  cv._map = { L, R, Tp, B, pw, ph, pEnd, vTop, X, Y };
  g.clearRect(0, 0, W, H); g.font = "10.5px JetBrains Mono, monospace"; g.fillStyle = ink3; g.strokeStyle = line; g.lineWidth = 1;
  // grid + axes
  const step = v => { const r = v / 4, m = 10 ** Math.floor(Math.log10(r)), n = r / m; return (n < 1.5 ? 1 : n < 3.5 ? 2 : n < 7.5 ? 5 : 10) * m; };
  const yS = step(vTop), xS = step(pEnd);
  g.textAlign = "right"; g.textBaseline = "middle";
  for (let v = 0; v <= vTop; v += yS) { g.beginPath(); g.moveTo(L, Y(v) + 0.5); g.lineTo(L + pw, Y(v) + 0.5); g.stroke(); g.fillText(num(v, 0), L - 5, Y(v)); }
  g.textAlign = "center"; g.textBaseline = "top";
  for (let p = 0; p <= pEnd + 1e-6; p += xS) g.fillText(num(p, 0), X(p), Tp + ph + 5);
  g.textAlign = "left"; g.textBaseline = "top"; g.fillText(ang ? "°/s" : "in/s", 4, 2);
  g.textBaseline = "top"; g.fillText(ang ? "°" : "in", L + pw + 6, Tp + ph + 5);
  // actions
  (s.ev || []).forEach(ev => { const x = X(+ev.at || 0); g.fillStyle = "#fbbf24"; g.fillRect(x - 1, Tp, 2, ph); });
  // simulated speed: filled area
  if (ser.length > 1) {
    g.beginPath(); g.moveTo(X(ser[0].p), Y(0)); ser.forEach(q => g.lineTo(X(q.p), Y(q.v))); g.lineTo(X(ser[ser.length - 1].p), Y(0)); g.closePath();
    g.globalAlpha = 0.18; g.fillStyle = acc; g.fill(); g.globalAlpha = 1;
    g.beginPath(); ser.forEach((q, k) => k ? g.lineTo(X(q.p), Y(q.v)) : g.moveTo(X(q.p), Y(q.v))); g.strokeStyle = acc; g.lineWidth = 2; g.stroke();
  }
  // max-volt cap (stepped) + handles
  if (T.zone) {
    const pts = [[0, s.max == null ? 12 : +s.max], ...zs.map(z => [z.at, z.max])];
    g.setLineDash([5, 4]); g.strokeStyle = ink3; g.lineWidth = 1.5; g.beginPath();
    pts.forEach((q, k) => { const y = Y(capFor(s, q[1])), xe = X(k < pts.length - 1 ? pts[k + 1][0] : pEnd); if (!k) g.moveTo(X(0), y); else g.lineTo(X(q[0]), y); g.lineTo(xe, y); });
    g.stroke(); g.setLineDash([]);
    g.textAlign = "left"; g.textBaseline = "bottom"; g.fillStyle = ink3;
    pts.forEach((q, k) => g.fillText(num(q[1], 1) + " V", X(q[0]) + (k ? 9 : 4), Y(capFor(s, q[1])) - 3));
    (s.zones || []).forEach((z, k) => {
      if (!(+z.at > 0)) return; const zz = zs.find(q => q.at === +z.at); if (!zz) return;
      g.beginPath(); g.arc(X(+z.at), Y(capFor(s, zz.max)), spDrag && spDrag.i === k ? 6.5 : 5, 0, Math.PI * 2); g.fillStyle = selc; g.fill(); g.strokeStyle = "#0b0d0f"; g.lineWidth = 1.5; g.stroke();
    });
  }
}
function wireSpeedSection(s, T, box) {
  const on = (id, fn) => { const el = $(id); if (el) el.addEventListener("change", fn); };
  on("spUp", ev => { pushUndo(); s.up = Math.max(0, +ev.target.value || 0); changed(); });
  on("spDn", ev => { pushUndo(); s.dn = Math.max(0, +ev.target.value || 0); changed(); });
  on("spAcc", ev => { pushUndo(); s.pacc = Math.max(0, +ev.target.value || 0); changed(); });
  const zv = v => v === "" ? null : clamp(+v, 0, 12);
  box.querySelectorAll("[data-za]").forEach(el => el.addEventListener("change", () => { pushUndo(); s.zones[+el.dataset.za].at = Math.max(0, +el.value || 0); changed(); }));
  box.querySelectorAll("[data-zm]").forEach(el => el.addEventListener("change", () => { pushUndo(); s.zones[+el.dataset.zm].max = zv(el.value) ?? 12; changed(); }));
  box.querySelectorAll("[data-zn]").forEach(el => el.addEventListener("change", () => { pushUndo(); s.zones[+el.dataset.zn].min = zv(el.value); changed(); }));
  box.querySelectorAll("[data-zdel]").forEach(el => el.addEventListener("click", () => { pushUndo(); s.zones.splice(+el.dataset.zdel, 1); changed(); }));
  const addAt = (at, max) => { pushUndo(); s.zones = s.zones || []; s.zones.push({ at: +num(at, 1), max: +num(max, 1), min: null }); s.zones.sort((a, b) => a.at - b.at); changed(); };
  const za = $("zAdd"); if (za) za.addEventListener("click", () => {
    const e = sim.ends[sel], zs = zonesOf(s), end = Math.max(e ? e.prog : 0, s.t === "drive" ? Math.abs(+s.dist || 0) : 0);
    const last = zs.length ? zs[zs.length - 1].at : 0, at = last ? last + (end - last) / 2 : end * 0.6;
    addAt(at > 0 ? at : (T.ev === "in" ? 12 : 45), Math.max(2, (zs.length ? zs[zs.length - 1].max : (s.max == null ? 12 : +s.max)) / 2));
  });
  const cv = $("spStep"); if (!cv) return;
  drawStepChart();
  if (!T.zone) return;
  const local = ev => { const r = cv.getBoundingClientRect(); return [ev.clientX - r.left, ev.clientY - r.top]; };
  const hit = (mx, my) => { const m = cv._map, zs = zonesOf(s); let best = -1, bd = 11;
    (s.zones || []).forEach((z, k) => { const zz = zs.find(q => q.at === +z.at); if (!zz) return; const d = Math.hypot(m.X(+z.at) - mx, m.Y(capFor(s, zz.max)) - my); if (d < bd) { bd = d; best = k; } }); return best; };
  const toVals = (mx, my) => { const m = cv._map; const at = clamp((mx - m.L) / m.pw * m.pEnd, 0.5, m.pEnd); const v = clamp((m.Tp + m.ph - my) / m.ph * m.vTop, 0, m.vTop); return [at, clamp(Math.round(v / capFor(s, 12) * 12 * 2) / 2, 0, 12)]; };
  const read = (mx, my) => { const r = $("spStepRead"); if (!r) return; const [at, V] = toVals(mx, my); r.textContent = `${num(at, 1)} ${T.ev === "in" ? "in" : "°"} · ${num(V, 1)} V`; };
  cv.addEventListener("pointerdown", ev => {
    const [mx, my] = local(ev), k = hit(mx, my);
    if (k >= 0) { spDrag = { i: k, moved: false }; cv.setPointerCapture(ev.pointerId); ev.preventDefault(); drawStepChart(); }
    else spDrag = { add: true, x: mx, y: my };
  });
  cv.addEventListener("pointermove", ev => {
    const [mx, my] = local(ev); read(mx, my);
    cv.style.cursor = spDrag && spDrag.i != null ? "grabbing" : hit(mx, my) >= 0 ? "grab" : "crosshair";
    if (!spDrag || spDrag.i == null) return;
    if (!spDrag.moved) pushUndo();
    const [at, V] = toVals(mx, my), z = s.zones[spDrag.i]; z.at = +num(at, 1); z.max = V; spDrag.moved = true;
    recompute(true); drawStepChart();
  });
  const up = ev => {
    if (!spDrag) return; const d = spDrag; spDrag = null;
    if (d.add) { const [mx, my] = local(ev); if (Math.hypot(mx - d.x, my - d.y) < 5) { const [at, V] = toVals(mx, my); addAt(at, V); } return; }
    if (d.moved) { s.zones.sort((a, b) => a.at - b.at); changed(); } else drawStepChart();
  };
  cv.addEventListener("pointerup", up); cv.addEventListener("pointercancel", () => { spDrag = null; });
  cv.addEventListener("pointerleave", () => { const r = $("spStepRead"); if (r) r.textContent = ""; });
  cv.addEventListener("dblclick", ev => { const [mx, my] = local(ev), k = hit(mx, my); if (k >= 0) { pushUndo(); s.zones.splice(k, 1); changed(); } });
}
function renderInspectorValues() {
  const s = cur.steps[sel]; if (!s) return;
  ["x", "y", "a"].forEach(k => { const el = $(`f_${k}`); if (el && document.activeElement !== el && s[k] != null) el.value = num(s[k], 2); });
  if (s.pts) s.pts.forEach((p, i) => { const a = document.querySelector(`[data-wx="${i}"]`), b = document.querySelector(`[data-wy="${i}"]`); if (a) a.value = num(p.x, 2); if (b) b.value = num(p.y, 2); });
}
function renderRoutineHeader() {
  const sel_ = $("rSel");
  const list = routines.slice(); if (!curId && !list.some(r => r.id === null)) list.unshift({ id: "", name: cur.name + " (not saved yet)" });
  sel_.innerHTML = list.map(r => `<option value="${esc(r.id || "")}" ${(r.id || "") === (curId || "") ? "selected" : ""}>${esc(r.name)}</option>`).join("");
  if (document.activeElement !== $("rName")) $("rName").value = cur.name;
  if (document.activeElement !== $("rFn")) $("rFn").value = cur.fn || "";
  const f = cur.field || {};
  $("fMatch").setAttribute("aria-pressed", String(f.mode !== "skills")); $("fSkills").setAttribute("aria-pressed", String(f.mode === "skills"));
  $("rotLbl").textContent = `${f.rot || 0}°`; $("mirror").setAttribute("aria-pressed", String(!!f.mirror));
}
function renderCode() {
  const src = genCode(cur) + ($("cPrev").checked ? genPreview(cur) : "");
  $("cSpeed").hidden = !/speed::/.test(src);
  $("code").innerHTML = highlight(src);
}
function renderAll() { renderRoutineHeader(); renderStartFields(); renderStepList(); renderInspector(); if (activeTab === "code") renderCode(); }

// add-step menu
(function () {
  const groups = {}; Object.keys(TYPES).forEach(k => (groups[TYPES[k].g] = groups[TYPES[k].g] || []).push(k));
  $("addStep").innerHTML = `<option value="">+ Add step</option>` + Object.keys(groups).map(g => `<optgroup label="${esc(g)}">${groups[g].map(k => `<option value="${k}">${esc(TYPES[k].l)}</option>`).join("")}</optgroup>`).join("");
  $("addStep").addEventListener("change", e => { const v = e.target.value; e.target.value = ""; if (v) insertStep(v); });
})();

// ---------------------------------------------------------------------------
// Timeline / playback
// ---------------------------------------------------------------------------
let playT = 0, playing = false, lastNow = 0, hudCursor = "";
function setPlayBtn() { $("play").textContent = playing ? "❚❚ Pause" : "▶ Run"; }
$("play").addEventListener("click", togglePlay);
function togglePlay() { if (!sim) return; if (!playing && playT >= sim.total - 1e-3) playT = 0; playing = !playing; lastNow = performance.now(); setPlayBtn(); }
$("scrub").addEventListener("input", e => { playing = false; setPlayBtn(); playT = e.target.value / 1000 * (sim ? sim.total : 0); updateTimeline(); updateRobotPose(); });
function updateTimeline() {
  const tot = sim ? sim.total : 0;
  $("scrub").value = tot ? Math.round(playT / tot * 1000) : 0;
  $("tlbl").textContent = `${playT.toFixed(1)} / ${tot.toFixed(1)} s`;
  const lim = (cur.field || {}).mode === "skills" ? 60 : 15, b = $("budget");
  b.textContent = `${tot.toFixed(1)} of ${lim} s`; b.classList.toggle("over", tot > lim);
}
function updateRobotPose() {
  if (!sim) return; const p = poseAt(playT); drawRouteChart();
  robotRoot.position.set(p.x, p.y, 0); robotRoot.rotation.z = -p.h * D2R; dirty = true; updateHud();
}
function updateHud() {
  if (!sim) return; const p = poseAt(playT);
  $("hud").textContent = `robot   x ${num(p.x, 1).padStart(5)}  y ${num(p.y, 1).padStart(5)}  h ${num(wrap180(p.h), 0).padStart(4)}°\nspeed   ${num(p.v || 0, 0).padStart(3)} in/s  ${num(p.w || 0, 0).padStart(4)} °/s` + (hudCursor ? "\n" + hudCursor : "");
}
function frame(now) {
  if (playing && sim) {
    playT += (now - lastNow) / 1000 * +$("speed").value; lastNow = now;
    if (playT >= sim.total) { playT = sim.total; playing = false; setPlayBtn(); }
    updateTimeline(); updateRobotPose();
  }
  if (cam === camP) ctl3.update();
  if (dirty) { renderer.render(scene, cam); dirty = false; }
  requestAnimationFrame(frame);
}

// ---------------------------------------------------------------------------
// Toolbar, tabs, panes
// ---------------------------------------------------------------------------
function setField(patch) { pushUndo(); cur.field = { mode: "match", rot: 0, mirror: false, ...(cur.field || {}), ...patch }; buildField(cur.field.mode); applyFieldOrientation(); renderRoutineHeader(); changed(); }
$("fMatch").addEventListener("click", () => setField({ mode: "match" }));
$("fSkills").addEventListener("click", () => setField({ mode: "skills" }));
$("rotL").addEventListener("click", () => setField({ rot: (((cur.field.rot || 0) - 90) % 360 + 360) % 360 }));
$("rotR").addEventListener("click", () => setField({ rot: ((cur.field.rot || 0) + 90) % 360 }));
// Mirror the ROUTE left-right (x -> 144 - x, heading -> -heading); the field stays put.
function mirrorRoute() {
  pushUndo();
  const mx = x => +(F - x).toFixed(3), mh = h => +wrap180(-h).toFixed(3);
  cur.start.x = mx(cur.start.x); cur.start.h = mh(cur.start.h);
  cur.steps.forEach(s => {
    if (s.x != null) s.x = mx(s.x);
    if (s.a != null) s.a = mh(s.a);
    if (s.pts) s.pts.forEach(p => p.x = mx(p.x));
    if (s.t === "curve" && s.r != null) s.r = -s.r;           // curves turn the other way
    if (s.tdir) s.tdir = -s.tdir;                              // clockwise <-> counter-clockwise
    if (s.t === "reset") { const l = s.sL; s.sL = s.sR; s.sR = l; }   // left lidar <-> right lidar
  });
  cur.field = { ...cur.field, mirror: !cur.field.mirror };
  renderRoutineHeader(); changed(); renderAll();
}
$("mirror").addEventListener("click", mirrorRoute);
$("undoBtn").addEventListener("click", undo); $("redoBtn").addEventListener("click", redo);
$("spdBtn").addEventListener("click", () => setRouteChart(!rcOn));
["rcD", "rcT"].forEach(id => $(id).addEventListener("click", () => { rcMode = id === "rcT" ? "t" : "d"; try { localStorage.setItem("rs.spdx", rcMode); } catch (e) {} $("rcD").setAttribute("aria-pressed", String(rcMode === "d")); $("rcT").setAttribute("aria-pressed", String(rcMode === "t")); drawRouteChart(); }));
$("rcD").setAttribute("aria-pressed", String(rcMode === "d")); $("rcT").setAttribute("aria-pressed", String(rcMode === "t"));
$("spd").hidden = !rcOn; $("spdBtn").setAttribute("aria-pressed", String(rcOn));
new ResizeObserver(() => drawRouteChart()).observe($("spdCv"));
(function () {
  const cv = $("spdCv"); let down = false;
  const seek = ev => { const r = cv.getBoundingClientRect(), f = frameAtX(ev.clientX - r.left); if (!f) return; playing = false; setPlayBtn(); playT = f.t; updateTimeline(); updateRobotPose(); };
  cv.addEventListener("pointerdown", ev => { down = true; cv.setPointerCapture(ev.pointerId); seek(ev); });
  cv.addEventListener("pointermove", ev => { const r = cv.getBoundingClientRect(); rcHover = ev.clientX - r.left; if (down) seek(ev); else drawRouteChart(); });
  cv.addEventListener("pointerup", ev => { down = false; const f = frameAtX(ev.clientX - cv.getBoundingClientRect().left); if (f && f.si >= 0 && f.si !== sel) { selAnchor = f.si; const t = playT; selectStep(f.si, true); playT = t; updateTimeline(); updateRobotPose(); } });
  cv.addEventListener("pointerleave", () => { rcHover = null; drawRouteChart(); });
})();
$("clickAdd").addEventListener("click", e => e.currentTarget.setAttribute("aria-pressed", String(e.currentTarget.getAttribute("aria-pressed") !== "true")));
function setCam(top) {
  cam = top ? camTop : camP; ctlTop.enabled = top; ctl3.enabled = !top;
  $("vTop").setAttribute("aria-pressed", String(top)); $("v3d").setAttribute("aria-pressed", String(!top)); dirty = true;
}
$("vTop").addEventListener("click", () => setCam(true)); $("v3d").addEventListener("click", () => setCam(false));
function showTab(t) {
  activeTab = t;
  [["route", "tRoute", "pRoute"], ["robot", "tRobot", "pRobot"], ["code", "tCode", "pCode"]].forEach(([k, b, p]) => { $(b).setAttribute("aria-selected", String(k === t)); $(p).hidden = k !== t; });
  if (t === "code") renderCode(); if (t === "robot") renderRobotPane(); rebuildOverlay();
}
$("tRoute").addEventListener("click", () => showTab("route")); $("tRobot").addEventListener("click", () => showTab("robot")); $("tCode").addEventListener("click", () => showTab("code"));
["sx", "sy", "sh"].forEach((id, k) => $(id).addEventListener("change", e => { pushUndo(); cur.start[["x", "y", "h"][k]] = +e.target.value || 0; changed(); }));
$("rName").addEventListener("change", e => { cur.name = e.target.value.trim() || "Untitled"; changed(); renderRoutineHeader(); });
$("rFn").addEventListener("change", e => { cur.fn = e.target.value.trim().replace(/[^A-Za-z0-9_]/g, "_"); changed(); });
$("cPrev").addEventListener("change", renderCode);
$("cCopy").addEventListener("click", async () => {
  const src = genCode(cur) + ($("cPrev").checked ? genPreview(cur) : "");
  try { await navigator.clipboard.writeText(src); toast("Routine copied"); }
  catch (e) { const r = document.createRange(); r.selectNodeContents($("code")); const s = getSelection(); s.removeAllRanges(); s.addRange(r); toast("Selected: press Ctrl/Cmd+C"); }
});
$("jOut").addEventListener("click", () => { $("json").value = JSON.stringify(cur, null, 1); });
$("jIn").addEventListener("click", () => {
  try { const o = JSON.parse($("json").value); if (!o.start || !Array.isArray(o.steps)) throw 0; pushUndo(); cur = { ...cur, ...o, steps: o.steps.filter(s => TYPES[s.t]) }; sel = -1; buildField((cur.field || {}).mode); applyFieldOrientation(); changed(); renderAll(); toast("Routine loaded"); }
  catch (e) { toast("That isn't a Route Studio routine"); }
});
document.addEventListener("keydown", e => {
  const typing = /INPUT|TEXTAREA|SELECT/.test((document.activeElement || {}).tagName || "");
  const k = e.key.toLowerCase(), mod = e.ctrlKey || e.metaKey;
  if (mod && !typing && ((k === "z" && e.shiftKey) || k === "y")) { e.preventDefault(); redo(); }
  else if (mod && k === "z" && !typing) { e.preventDefault(); undo(); }
  else if (e.key === " " && !typing) { e.preventDefault(); togglePlay(); }
  else if (mod && !typing && k === "c") { e.preventDefault(); copySteps(false); }
  else if (mod && !typing && k === "x") { e.preventDefault(); copySteps(true); }
  else if (mod && !typing && k === "v") { e.preventDefault(); pasteSteps(); }
  else if ((e.key === "Delete" || e.key === "Backspace") && !typing && sel >= 0) { e.preventDefault(); const r = selRange(); pushUndo(); cur.steps.splice(r[0], r[1] - r[0] + 1); sel = Math.min(r[0], cur.steps.length - 1); selAnchor = sel; changed(); }
});

// robot pane
function renderRobotPane() {
  const setv = (id, v) => { if (document.activeElement !== $(id)) $(id).value = v; };
  $("oUp").value = cfg.up; $("oUnits").value = cfg.units || "auto";
  setv("oX", num(cfg.cx, 3)); setv("oY", num(cfg.cy, 3)); setv("dTrack", cfg.track); setv("dV", cfg.v); setv("dA", cfg.a); setv("dW", cfg.w); setv("dFw", cfg.fw); setv("dFl", cfg.fl);
  $("lidars").innerHTML = ["front", "left", "right", "back"].map(k => `<label class="f">${k} X / Y<span class="row" style="flex-wrap:nowrap"><input type="number" step="0.05" data-lx="${k}" value="${num(cfg.lidar[k][0], 3)}"><input type="number" step="0.05" data-ly="${k}" value="${num(cfg.lidar[k][1], 3)}"></span></label>`).join("");
  $("lidars").querySelectorAll("input").forEach(el => el.addEventListener("change", () => { const k = el.dataset.lx || el.dataset.ly; cfg.lidar[k][el.dataset.lx ? 0 : 1] = +el.value; saveCfg(); recompute(); }));
}
[["oX", "cx"], ["oY", "cy"], ["dTrack", "track"], ["dV", "v"], ["dA", "a"], ["dW", "w"], ["dFw", "fw"], ["dFl", "fl"]].forEach(([id, k]) => $(id).addEventListener("change", e => {
  const v = +e.target.value; if (!isFinite(v)) return; cfg[k] = (k === "v" || k === "a" || k === "w" || k === "track") ? Math.max(v, 0.1) : v; saveCfg();
  if (k === "cx" || k === "cy") orientModel(); if (k === "track" && !meshData) buildModel(); recompute();
}));
$("oUp").addEventListener("change", e => { cfg.up = e.target.value; saveCfg(); orientModel(); });
$("oUnits").addEventListener("change", e => { cfg.units = e.target.value; saveCfg(); });
$("oYawL").addEventListener("click", () => { cfg.yaw = ((cfg.yaw || 0) - 90 + 360) % 360; saveCfg(); orientModel(); });
$("oYawR").addEventListener("click", () => { cfg.yaw = ((cfg.yaw || 0) + 90) % 360; saveCfg(); orientModel(); });
$("oAuto").addEventListener("click", autoCenter);
$("mFile").addEventListener("change", async e => {
  const f = e.target.files && e.target.files[0]; if (!f) return;
  try { await importFile(f); }
  catch (err) { setProg(null, `Couldn't load ${f.name}: ${err.message || err}. If STEP keeps failing, export the robot from your CAD as STL or GLB and load that instead.`); }
  e.target.value = "";
});
$("mClear").addEventListener("click", async () => {
  try { await idbSet("mesh", null); await idbSet("meshId", null); } catch (e) {}
  try { localStorage.removeItem("rs.cfg"); } catch (e) {}
  hadLocalCfg = false; cfg = JSON.parse(JSON.stringify(DEFAULT_CFG)); meshData = null;
  if (!(await loadBundledRobot())) { buildModel(); recompute(); $("mStatus").textContent = "Showing the built-in placeholder robot."; }
  renderRobotPane();
});
$("mShare").addEventListener("click", async () => {
  if (!meshData) { toast("Load a robot model first"); return; }
  if (!assets || !db) { toast("Sharing needs the published planner (it's saved in this browser already)"); return; }
  try {
    setProg(0.3, "Uploading the robot for the team…");
    const blob = new Blob([encodeMesh(meshData)], { type: "application/json" });
    if (blob.size > 20 * 1048576) throw new Error(`the mesh is ${(blob.size / 1048576).toFixed(1)} MB, over the 20 MB limit`);
    const up = await assets.upload(blob);
    await db.doc("settings/robot").set({ cfg: JSON.stringify(cfg), assetId: up.id, rev: Date.now(), sid: SESSION });
    await idbSet("meshId", up.id);
    setProg(null, "Shared: everyone opening the planner now sees this robot.");
  } catch (err) { setProg(null, `Couldn't share the robot: ${err.message || err.code || err}`); }
});
let cfgTimer = 0;
function saveCfg() {
  try { localStorage.setItem("rs.cfg", JSON.stringify(cfg)); } catch (e) {}
  clearTimeout(cfgTimer);
  cfgTimer = setTimeout(() => {
    if (!db || !canWrite) return;
    const v = { cfg: JSON.stringify(cfg), rev: Date.now(), sid: SESSION }, d = db.doc("settings/robot");
    d.update(v).catch(() => d.set(v)).catch(() => {});
  }, 1200);
}

// ---------------------------------------------------------------------------
// Routines: shared through db when the planner is published, else this browser
// ---------------------------------------------------------------------------
function localAll() { try { return JSON.parse(localStorage.getItem("rs.routines") || "{}"); } catch (e) { return {}; } }
function localPut(id, r) { try { const a = localAll(); a[id] = r; localStorage.setItem("rs.routines", JSON.stringify(a)); } catch (e) {} }
function localDel(id) { try { const a = localAll(); delete a[id]; localStorage.setItem("rs.routines", JSON.stringify(a)); } catch (e) {} }
const remoteData = new Map();
function setSaveState(t) { $("saveState").textContent = t; }
function scheduleSave() {
  clearTimeout(pendingSave); setSaveState(db ? "Saving…" : "Saving in this browser…");
  pendingSave = setTimeout(saveNow, 900);
}
async function saveNow() {
  pendingSave = 0;
  if (!curId) { curId = uid(); routines.push({ id: curId, name: cur.name }); }
  const data = JSON.stringify(cur);
  if (db && canWrite) {
    try { await db.collection("routines").doc(curId).set({ name: cur.name, data, rev: Date.now(), sid: SESSION }); setSaveState("Saved for the team"); }
    catch (e) { canWrite = false; localPut(curId, cur); setSaveState("You can view but not save team routines: changes stay in this browser."); }
  } else { localPut(curId, cur); setSaveState(db ? "Saved in this browser only" : "Saved in this browser"); }
  const r = routines.find(r => r.id === curId); if (r) r.name = cur.name; renderRoutineHeader();
}
function openRoutine(id) {
  if (pendingSave) { clearTimeout(pendingSave); saveNow(); }
  let r = null;
  if (remoteData.has(id)) { try { r = JSON.parse(remoteData.get(id)); } catch (e) {} }
  if (!r) r = localAll()[id];
  if (!r) return;
  cur = normalize(r); curId = id; sel = -1; undoStack = []; playT = 0;
  buildField(cur.field.mode); applyFieldOrientation(); recompute(); renderAll();
}
function normalize(r) {
  r.field = { mode: "match", rot: 0, mirror: false, ...(r.field || {}) };
  r.start = r.start || { x: 12, y: 12, h: 0 }; r.steps = (r.steps || []).filter(s => TYPES[s.t]).map(s => ({ ...defaultsFor(s.t), ...s }));
  return r;
}
$("rSel").addEventListener("change", e => { if (e.target.value) openRoutine(e.target.value); });
$("rNew").addEventListener("click", () => {
  if (pendingSave) { clearTimeout(pendingSave); saveNow(); }
  cur = normalize({ name: `Routine ${routines.length + 1}`, fn: `auton_${routines.length + 1}`, start: { x: 12, y: 60, h: 90 }, steps: [] });
  curId = null; sel = -1; undoStack = []; buildField("match"); applyFieldOrientation(); recompute(); renderAll(); saveNow();
});
$("rDup").addEventListener("click", () => {
  if (pendingSave) { clearTimeout(pendingSave); saveNow(); }
  cur = normalize(JSON.parse(JSON.stringify(cur))); cur.name += " copy"; curId = null; undoStack = []; recompute(); renderAll(); saveNow();
});
let delArmed = 0;
$("rDel").addEventListener("click", async () => {
  if (!curId) { toast("Nothing saved to delete"); return; }
  if (Date.now() - delArmed > 3000) { delArmed = Date.now(); toast(`Press Delete again to remove "${cur.name}"`); return; }
  delArmed = 0; const id = curId;
  if (db && canWrite) { try { await db.collection("routines").doc(id).delete(); } catch (e) { toast("Couldn't delete the team copy"); return; } }
  localDel(id); routines = routines.filter(r => r.id !== id); remoteData.delete(id);
  if (routines.length) openRoutine(routines[0].id);
  else { cur = normalize(exampleRoutine()); curId = null; sel = -1; recompute(); renderAll(); }
  toast("Routine deleted");
});

async function initStore() {
  const use = n => (window.claude && window.claude.use) ? window.claude.use(n).catch(() => null) : Promise.resolve(null);
  const [d, a] = await Promise.all([use("db"), use("assets")]);
  db = d; assets = a;
  if (!db) {
    const all = localAll(); routines = Object.keys(all).map(id => ({ id, name: all[id].name || "Untitled" }));
    if (routines.length) openRoutine(routines[0].id);
    setSaveState("Saved in this browser (team sharing works in the published planner)");
    return;
  }
  let first = true;
  const timer = setTimeout(() => { if (first) setSaveState("Team routines didn't load: working in this browser."); }, 10000);
  db.collection("routines").onSnapshot(snap => {
    clearTimeout(timer);
    routines = snap.docs.filter(d => d.exists).map(d => { const v = d.data() || {}; remoteData.set(d.id, v.data); return { id: d.id, name: String(v.name || "Untitled"), sid: v.sid }; }).sort((a, b) => a.name.localeCompare(b.name));
    if (first) {
      first = false;
      if (routines.length && !curId && !cur._touched) openRoutine(routines[0].id);
      else renderRoutineHeader();
      return;
    }
    snap.docChanges().forEach(ch => {
      if (ch.doc.id === curId && ch.type === "modified" && !pendingSave && !drag) {
        const v = ch.doc.data() || {}; if (v.sid === SESSION) return;
        try { cur = normalize(JSON.parse(v.data)); sel = Math.min(sel, cur.steps.length - 1); buildField(cur.field.mode); applyFieldOrientation(); recompute(); renderAll(); toast("Updated by a teammate"); } catch (e) {}
      }
    });
    renderRoutineHeader();
  }, () => { clearTimeout(timer); setSaveState("Team routines unavailable: saving in this browser."); db = null; });
  db.doc("settings/robot").onSnapshot(async snap => {
    if (!snap.exists) return; const v = snap.data() || {};
    if (v.cfg && v.sid !== SESSION) { try { cfg = { ...cfg, ...JSON.parse(v.cfg) }; localStorage.setItem("rs.cfg", JSON.stringify(cfg)); } catch (e) {} }
    if (v.assetId) {
      let have = null; try { have = await idbGet("meshId"); } catch (e) {}
      if (have !== v.assetId) {
        try {
          $("mStatus").textContent = "Downloading the team's robot…";
          const bytes = await fetchWithProgress("/_blob/" + v.assetId, "Downloading the team's robot");
          const str = new TextDecoder().decode(bytes); meshData = decodeMesh(str);
          try { await idbSet("mesh", str); await idbSet("meshId", v.assetId); } catch (e) {}
          setProg(null, "Showing the team's shared robot.");
        } catch (e) { setProg(null, "Couldn't download the team's robot."); }
      }
    }
    buildModel(); orientModel(); recompute(); if (activeTab === "robot") renderRobotPane();
  }, () => {});
}

// ---------------------------------------------------------------------------
// Boot
// ---------------------------------------------------------------------------
buildStatic();
cur = normalize(exampleRoutine());
buildField(cur.field.mode); applyFieldOrientation();
buildModel();
resize(); recompute(); renderAll();
requestAnimationFrame(frame);
// ---- packed CAD models (converted offline from the team's STEP files) -------
const cadMats = new Map();
function cadMaterial(c, o = 1) {
  // flat shading: crisp CAD edges without storing normals; o < 1 for clear polycarbonate parts
  const key = c.map(v => Math.round(v * 255)).join(",") + "|" + o;
  if (!cadMats.has(key)) cadMats.set(key, new THREE.MeshStandardMaterial({
    color: new THREE.Color(c[0], c[1], c[2]).convertSRGBToLinear(), roughness: 0.55, metalness: 0.12, flatShading: true,
    side: THREE.DoubleSide, transparent: o < 1, opacity: o, depthWrite: o >= 1 }));
  return cadMats.get(key);
}
async function loadPacked(base, label, onProg) {
  const res = await fetch(base + ".json"); if (!res.ok) throw new Error(base + ".json: HTTP " + res.status);
  const man = await res.json();
  if (!window.MeshoptDecoder) throw new Error("mesh decoder did not load");
  await MeshoptDecoder.ready;
  const bins = [];
  for (let k = 0; k < man.files.length; k++) {
    const r = await fetch(man.files[k]); if (!r.ok) throw new Error(man.files[k] + ": HTTP " + r.status);
    const total = +r.headers.get("Content-Length") || 0, rd = r.body && r.body.getReader ? r.body.getReader() : null;
    if (!rd) { const u = new Uint8Array(await r.arrayBuffer()); bins.push(man.files[k].endsWith(".txt") ? unb64(new TextDecoder().decode(u).trim()) : u); continue; }
    const parts = []; let got = 0;
    for (;;) { const { done, value } = await rd.read(); if (done) break; parts.push(value); got += value.length; if (onProg) onProg(`${label}: file ${k + 1}/${man.files.length}, ${(got / 1048576).toFixed(1)}${total ? " / " + (total / 1048576).toFixed(1) : ""} MB`); }
    const u = new Uint8Array(got); let o = 0; parts.forEach(p => { u.set(p, o); o += p.length; });
    bins.push(man.files[k].endsWith(".txt") ? unb64(new TextDecoder().decode(u).trim()) : u);
  }
  const slice = at => bins[at.file].subarray(at.off, at.off + at.len);
  return { man, groups: man.groups.map(g => {
    const vb = new Uint8Array(g.vcount * 8); MeshoptDecoder.decodeVertexBuffer(vb, g.vcount, 8, slice(g.v));
    const ib = new Uint8Array(g.icount * g.isize); MeshoptDecoder.decodeIndexBuffer(ib, g.icount, g.isize, slice(g.i));
    return { g, q: new Int16Array(vb.buffer), idx: g.isize === 2 ? new Uint16Array(ib.buffer) : new Uint32Array(ib.buffer) };
  }) };
}
function packedToMeshData(pk) {
  // robot: back to plain float arrays so orientation / centering / sharing work unchanged
  return { groups: pk.groups.map(({ g, q, idx }) => {
    const p = new Float32Array(g.vcount * 3);
    for (let k = 0; k < g.vcount; k++) for (let a = 0; a < 3; a++) p[k * 3 + a] = q[k * 4 + a] / 32767 * g.half[a] + g.ctr[a];
    return { c: g.c.map(v => v / 255), p, i: idx instanceof Uint32Array ? idx : Uint32Array.from(idx) };
  }) };
}
async function loadBundledRobot() {
  // the 4610J robot, converted from 4610JOverrideV3.step and published beside the page
  try {
    $("mStatus").textContent = "Loading the 4610J robot…";
    const pk = await loadPacked("robot", "Loading the 4610J robot", t => $("mStatus").textContent = t);
    meshData = packedToMeshData(pk);
    if (pk.man.cfg) {
      // how the built-in model is oriented always comes from the model; tuning values stay the team's
      const g = pk.man.cfg; cfg = { ...cfg, up: g.up, yaw: g.yaw, cx: g.cx, cy: g.cy, fw: g.fw, fl: g.fl };
      if (!hadLocalCfg) cfg.track = g.track;
    }
    buildModel(); recompute(); $("mStatus").textContent = "Showing the 4610J robot from 4610JOverrideV3.step.";
    if (activeTab === "robot") renderRobotPane();
    return true;
  } catch (e) { console.warn(e); return false; }
}
async function loadFieldCad() {
  try {
    const pk = await loadPacked("field", "Loading the field CAD", t => { $("hud").textContent = t; });
    pk.groups.forEach(({ g, q, idx }) => {
      const geo = new THREE.BufferGeometry();
      geo.setAttribute("position", new THREE.InterleavedBufferAttribute(new THREE.InterleavedBuffer(q, 4), 3, 0, true));
      geo.setIndex(new THREE.BufferAttribute(idx, 1));
      geo.boundingSphere = new THREE.Sphere(new THREE.Vector3(0, 0, 0), Math.hypot(1, 1, 1));
      const m = new THREE.Mesh(geo, cadMaterial(g.c.map(v => v / 255), g.o == null ? 1 : g.o));
      m.position.set(g.ctr[0], g.ctr[1], g.ctr[2]); m.scale.set(g.half[0], g.half[1], g.half[2]);
      m.userData.tag = g.tag; fieldCad.add(m);
    });
    fieldCadLoaded = true; buildField(cur.field.mode); updateHud();
  } catch (e) { console.warn(e); updateHud(); }
}
(async () => {
  let local = null;
  try { local = await idbGet("mesh"); } catch (e) {}
  if (local) { meshData = decodeMesh(local); buildModel(); recompute(); $("mStatus").textContent = "Showing the robot loaded in this browser."; }
  else await loadBundledRobot();
  initStore();
  loadFieldCad();
})();
}
