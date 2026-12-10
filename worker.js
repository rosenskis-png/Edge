// Edge prototype worker (decision 0013): runs the physics (the core as
// WebAssembly, one thread) and the cost recorder, and posts frames to the
// page. Nothing is dropped: every step is taken, so when the physics is
// slower than real time, game time slows.
'use strict';

// Row layout (wasm/src/play.rs, ROW).
const ROW = 20;
const R = { step: 0, t: 1, h: 2, iters: 3, line: 4, solves: 5, colL: 6, colR: 7, speed: 8, edgeL: 9, edgeR: 10, loadL: 11, loadR: 12, g: 13, air: 14, tip: 15, fa: 16, flex: 17, rot: 18, fallen: 19 };
const COLS = ['step', 't_s', 'h_ms', 'wall_ms', 'rtf_phone', 'rtf_target', 'newton_its', 'line_evals', 'solves', 'cols_L', 'cols_R', 'speed_ms', 'edge_L_deg', 'edge_R_deg', 'load_L_N', 'load_R_N', 'g', 'airborne', 'cmd_tip', 'cmd_fore_aft', 'cmd_flex', 'cmd_rotary'];

// The display frame the recorder judges cost over: 1/60 s of game time.
const FRAME_GAME = 1 / 60;
// Episode context (s of game time) kept before and after.
const PRE = 2.0, POST = 1.0;
// Ring buffer length (s of game time).
const RING = 10.0;

let ex = null, mem = null;
let running = false, down = false, failed = false;
let cfg = null;
let scale = null; // phone seconds per target-desktop second, from calibration
let calibInfo = null;

function f64(ptr, n) { return new Float64Array(ex.memory.buffer, ptr, n); }
function f32(ptr, n) { return new Float32Array(ex.memory.buffer, ptr, n); }

// ---------- recorder ----------
let rec = null;
function newRecorder() {
  return {
    ring: [],            // {row: Float64Array, wall}
    frameWall: 0, frameGame: 0, frameRows: [],
    game: 0, wall: 0,
    overGame: 0, overGamePhone: 0,
    frames: 0, framesOver: 0, worst: 0, worstAt: 0,
    hist: new Float64Array(64), // game time by log2 bin of target RTF (1/8 … 2^7)
    byBand: {},          // key -> [game, over]
    episode: null,       // open episode
    episodes: [],        // finished summaries
    longest: 0,
    inputs: [],          // [step, tip, fa, flex, rot] on change
    lastCmd: '',
    lastAir: -1e9,
  };
}

function band(row) {
  const v = row[R.speed];
  const e = Math.max(Math.abs(row[R.edgeL]), Math.abs(row[R.edgeR]));
  const sp = v < 5 ? '0-5' : v < 10 ? '5-10' : v < 15 ? '10-15' : v < 20 ? '15-20' : '20+';
  const ed = e < 15 ? '0-15' : e < 30 ? '15-30' : e < 45 ? '30-45' : e < 60 ? '45-60' : '60+';
  let man = 'edged';
  if (row[R.air] > 0) man = 'airborne';
  else if (row[R.t] - rec.lastAir < 0.3) man = 'landing';
  else if (e < 10) man = 'flat';
  return { sp, ed, man };
}

function addBand(key, game, over) {
  const b = rec.byBand[key] || (rec.byBand[key] = [0, 0]);
  b[0] += game; b[1] += over;
}

function rtfTarget(rtfPhone) { return scale ? rtfPhone / scale : NaN; }

function record(row, wall) {
  const r = rec;
  const h = row[R.h];
  if (row[R.air] > 0) r.lastAir = row[R.t];
  const key = row[R.tip].toFixed(3) + ',' + row[R.fa].toFixed(3) + ',' + row[R.flex].toFixed(3) + ',' + row[R.rot].toFixed(3);
  if (key !== r.lastCmd) { r.lastCmd = key; r.inputs.push([row[R.step], row[R.tip], row[R.fa], row[R.flex], row[R.rot]]); }
  const item = { row: row, wall: wall };
  r.ring.push(item);
  while (r.ring.length > 2 && r.ring[r.ring.length - 1].row[R.t] - r.ring[0].row[R.t] > RING) r.ring.shift();
  r.game += h; r.wall += wall / 1000;
  r.frameGame += h; r.frameWall += wall / 1000; r.frameRows.push(item);
  if (r.episode) r.episode.rows.push(item);
  if (r.frameGame + 1e-12 >= FRAME_GAME) closeFrame();
}

function closeFrame() {
  const r = rec;
  const phone = r.frameWall / r.frameGame;
  const tgt = rtfTarget(phone);
  const over = tgt > 1;
  r.frames++;
  const bin = Math.max(0, Math.min(63, Math.floor((Math.log2(Math.max(tgt, 1e-9)) + 3) * 6)));
  if (isFinite(tgt)) r.hist[bin] += r.frameGame;
  const last = r.frameRows[r.frameRows.length - 1].row;
  const b = band(last);
  const og = over ? r.frameGame : 0;
  addBand('speed ' + b.sp, r.frameGame, og);
  addBand('edge ' + b.ed, r.frameGame, og);
  addBand(b.man, r.frameGame, og);
  for (const it of r.frameRows) it.rtf = tgt, it.rtfPhone = phone;
  if (over) {
    r.framesOver++; r.overGame += r.frameGame;
    if (tgt > r.worst) { r.worst = tgt; r.worstAt = last[R.t]; }
    if (!r.episode) {
      // Open: keep PRE seconds before this frame.
      const t0 = r.frameRows[0].row[R.t] - PRE;
      const rows = r.ring.filter(it => it.row[R.t] >= t0 && r.frameRows.indexOf(it) < 0);
      r.episode = { rows: rows.concat(r.frameRows), start: r.frameRows[0].row[R.t] - r.frameRows[0].row[R.h], lastOver: last[R.t], overGame: 0, worst: 0, frames: 0 };
    }
    r.episode.lastOver = last[R.t];
    r.episode.overGame += r.frameGame;
    r.episode.frames++;
    r.episode.worst = Math.max(r.episode.worst, tgt);
  } else if (r.episode && last[R.t] - r.episode.lastOver >= POST) {
    closeEpisode();
  }
  r.frameGame = 0; r.frameWall = 0; r.frameRows = [];
}

function closeEpisode() {
  const r = rec, e = r.episode;
  r.episode = null;
  const span = e.lastOver - e.start;
  r.longest = Math.max(r.longest, span);
  const rows = e.rows;
  const lines = [COLS.join(',')];
  for (const it of rows) {
    const w = it.row;
    lines.push([w[R.step], w[R.t].toFixed(5), (w[R.h] * 1e3).toFixed(3), it.wall.toFixed(2), (it.rtfPhone || 0).toFixed(2), (it.rtf || 0).toFixed(3), w[R.iters], w[R.line], w[R.solves], w[R.colL], w[R.colR], w[R.speed].toFixed(3), w[R.edgeL].toFixed(2), w[R.edgeR].toFixed(2), w[R.loadL].toFixed(1), w[R.loadR].toFixed(1), w[R.g].toFixed(3), w[R.air], w[R.tip].toFixed(3), w[R.fa].toFixed(3), w[R.flex].toFixed(3), w[R.rot].toFixed(3)].join(','));
  }
  const b = band(rows[rows.length - 1].row);
  const speeds = rows.map(it => it.row[R.speed]);
  const summary = {
    index: r.episodes.length + 1,
    seed: cfg.seed, snow: cfg.snowName, ski: cfg.skiName, launch_speed: cfg.speed,
    steps: [rows[0].row[R.step], rows[rows.length - 1].row[R.step]],
    game_t: [rows[0].row[R.t], rows[rows.length - 1].row[R.t]],
    over_t: [e.start, e.lastOver],
    over_game_s: e.overGame, over_frames: e.frames, worst_rtf_target: e.worst,
    speed_range: [Math.min(...speeds), Math.max(...speeds)],
    manoeuvre_at_end: b.man,
    phone_scale: scale,
  };
  const ep = { summary, csv: lines.join('\n') };
  r.episodes.push(summary);
  postMessage({ type: 'episode', episode: ep });
}

function percentile(p) {
  const h = rec.hist; let tot = 0;
  for (const x of h) tot += x;
  if (tot <= 0) return NaN;
  let acc = 0;
  for (let i = 0; i < 64; i++) { acc += h[i]; if (acc >= p * tot) return Math.pow(2, (i + 0.5) / 6 - 3); }
  return NaN;
}

function stats() {
  const r = rec;
  const bands = {};
  for (const k in r.byBand) bands[k] = { game_s: r.byBand[k][0], over_s: r.byBand[k][1] };
  return {
    game_s: r.game, wall_s: r.wall, over_s: r.overGame, over_pct: r.game > 0 ? 100 * r.overGame / r.game : 0,
    frames: r.frames, frames_over: r.framesOver, episodes: r.episodes.length + (r.episode ? 1 : 0), open: !!r.episode,
    longest_s: Math.max(r.longest, r.episode ? r.episode.lastOver - r.episode.start : 0), worst_rtf_target: r.worst, worst_at_s: r.worstAt,
    p50: percentile(0.5), p90: percentile(0.9), p99: percentile(0.99),
    phone_rtf_mean: r.game > 0 ? r.wall / r.game : NaN, scale, bands,
    seed: cfg.seed, snow: cfg.snowName, ski: cfg.skiName, launch_speed: cfg.speed,
  };
}

// ---------- calibration ----------
// The Milestone 1 rig run (`edge_identity`), timed here and on the
// reference machine: phone seconds per target-desktop second.
function calibrate(ref) {
  const n = ref.steps;
  ex.edge_identity(20); // warm up
  const t0 = performance.now();
  ex.edge_identity(n);
  const ms = performance.now() - t0;
  const desk = ref.vm_ms / ref.vm_to_target;
  scale = ms / desk;
  calibInfo = { phone_ms: ms, steps: n, vm_ms: ref.vm_ms, vm_to_target: ref.vm_to_target, scale };
  return calibInfo;
}

// ---------- loop ----------
const chan = new MessageChannel();
chan.port1.onmessage = tick;
function schedule() { chan.port2.postMessage(0); }

let lastPost = 0, rtfWindow = [];
// Lag spikes (flight build): a step taking over 6× its game time and over
// 25 ms keeps 0.5 s of steps before and after, and says what was going on.
let spk = { ring: [], open: null, last: -1e9 };
const SPK_COLS = ['t_s', 'h_ms', 'wall_ms', 'newton_its', 'line_evals', 'solves', 'cols_L', 'cols_R', 'speed_ms', 'edge_L_deg', 'edge_R_deg', 'load_L_N', 'load_R_N', 'g', 'airborne', 'effort'];
function spikeRow(row, wall) { return [row[R.t].toFixed(4), (row[R.h] * 1e3).toFixed(2), wall.toFixed(2), row[R.iters], row[R.line], row[R.solves], row[R.colL], row[R.colR], row[R.speed].toFixed(2), row[R.edgeL].toFixed(1), row[R.edgeR].toFixed(1), row[R.loadL].toFixed(0), row[R.loadR].toFixed(0), row[R.g].toFixed(2), row[R.air], effort].join(','); }
function spikeStep(row, wall) {
  const t = row[R.t], h = row[R.h];
  spk.ring.push([t, row, wall]);
  while (spk.ring.length && spk.ring[0][0] < t - 0.5) spk.ring.shift();
  if (spk.open) {
    spk.open.rows.push([t, row, wall]);
    if (wall > spk.open.worst) spk.open.worst = wall, spk.open.worstRow = row;
    if (t > spk.open.t + 0.5) {
      const o = spk.open, rows = o.rows, w = o.worstRow;
      const before = rows.filter(r => r[0] < o.t);
      const wasAir = before.slice(-60).some(r => r[1][R.air] > 0);
      const cause = w[R.solves] > 1 ? 'split / retried solve' : (wasAir && w[R.air] === 0 ? 'landing' : (w[R.iters] >= 15 ? 'many Newton iterations' : (w[R.colL] + w[R.colR] > 1500 ? 'many contact columns' : 'slow step')));
      postMessage({ type: 'spike', spike: { t: o.t.toFixed(2), worst_ms: o.worst.toFixed(1), worst_rt: (o.worst / (w[R.h] * 1000)).toFixed(1), cause, iters: w[R.iters], solves: w[R.solves], cols: w[R.colL] + w[R.colR], speed: w[R.speed].toFixed(1), csv: SPK_COLS.join(',') + '\n' + rows.map(r => spikeRow(r[1], r[2])).join('\n') } });
      spk.last = t; spk.open = null;
    }
  } else if (wall > 25 && wall > 6 * h * 1000 && t - spk.last > 1.0) {
    spk.open = { t, worst: wall, worstRow: row, rows: spk.ring.slice() };
  }
}
// Real-time pacing: game time never runs ahead of the wall clock; when the
// physics falls behind, the anchor moves (slow motion, no catching up).
let anchor = null; // { wall: ms, game: s }
let gameT = 0;
// Effort governor: the physics' own load (step wall time over game time,
// over the last 0.25 s of game) picks the solver effort level (0 most, 2
// fewest iterations). It starts at the cheapest and spends headroom on
// accuracy only (more effort below 0.35× load, less above 0.8×), so the
// game stays within 1–2× real time.
let effort = 2, govWall = 0, govGame = 0, lastLoad = NaN;
const EFFORT_MAX = 2;
function govern(h, wallS) {
  govWall += wallS; govGame += h;
  if (govGame < 0.25) return;
  lastLoad = govWall / govGame;
  const was = effort;
  if (lastLoad > 0.8 && effort < EFFORT_MAX) effort++;
  else if (lastLoad < 0.35 && effort > 0) effort--;
  if (effort !== was) ex.edge_play_effort(effort);
  govWall = 0; govGame = 0;
}
function tick() {
  if (!running || !ex) return;
  const start = performance.now();
  if (!anchor) anchor = { wall: start, game: gameT };
  const until = start + 12;
  let stepped = 0, ahead = false;
  while (performance.now() < until) {
    const now = performance.now();
    const target = anchor.game + (now - anchor.wall) / 1000;
    if (gameT >= target) { ahead = true; break; }
    // Flight build: never faster than real time, not even to catch up:
    // behind by more than a step or two, the clock lets go of the lag.
    if (target - gameT > 0.02) anchor = { wall: now, game: gameT };
    const t0 = performance.now();
    const ok = ex.edge_play_step();
    const wall = performance.now() - t0;
    if (!ok) { failed = true; running = false; break; }
    const row = Float64Array.from(f64(ex.edge_play_row(), ROW));
    gameT = row[R.t];
    record(row, wall);
    spikeStep(row, wall);
    rtfWindow.push([row[R.h], wall / 1000]);
    govern(row[R.h], wall / 1000);
    stepped++;
    if (row[R.fallen] > 0) { down = Math.round(row[R.fallen]); running = false; break; }
  }
  while (rtfWindow.length > 1 && rtfWindow.reduce((a, b) => a + b[0], 0) > 0.05) rtfWindow.shift();
  if (stepped) postFrame(stepped);
  if (running) { if (ahead) setTimeout(tick, 4); else schedule(); }
}

function postFrame(stepped) {
  const p = ex.edge_play_frame();
  const n = ex.edge_play_len();
  const frame = Float64Array.from(f64(p, n));
  let g = 0, w = 0;
  for (const [h, wl] of rtfWindow) { g += h; w += wl; }
  const live = g > 0 ? w / g : NaN;
  postMessage({ type: 'frame', frame, stepped, live_phone: live, live_target: rtfTarget(live), effort, load: lastLoad, stats: stats(), down, failed }, [frame.buffer]);
}

onmessage = async (ev) => {
  const m = ev.data;
  if (m.type === 'init') {
    const bytes = m.bytes || await (await fetch(m.url)).arrayBuffer();
    ex = (await WebAssembly.instantiate(bytes, {})).instance.exports;
    postMessage({ type: 'ready' });
  } else if (m.type === 'calibrate') {
    const info = calibrate(m.ref);
    postMessage({ type: 'calibrated', info });
  } else if (m.type === 'new') {
    running = false;
    if (rec && rec.episode) closeEpisode();
    if (rec && cfg && rec.game > 0) postMessage({ type: 'session', stats: stats(), inputs: rec.inputs, calib: calibInfo });
    cfg = m.cfg;
    if (cfg.start) ex.edge_play_set_start(cfg.start[0], cfg.start[1], cfg.start[2]);
    ex.edge_play_new(cfg.seed, cfg.snow, cfg.ski, cfg.speed, cfg.level | 0);
    spk = { ring: [], open: null, last: -1e9 };
    const every = 1;
    const sp = ex.edge_play_surface(every);
    const sn = ex.edge_play_len();
    const surface = Float32Array.from(f32(sp, sn));
    const dims = [0, 1, 2].map(k => ex.edge_play_dims(every, k));
    const lp = ex.edge_play_lines();
    const ln = ex.edge_play_len();
    const lines = Float64Array.from(f64(lp, ln));
    // What each node is: 0 snow, 1 rock, 2 cornice or crevasse face.
    const mp = ex.edge_play_mask(every);
    const mask = Uint8Array.from(f32(mp, ex.edge_play_len()));
    rec = newRecorder();
    down = false; failed = false;
    rtfWindow = [];
    anchor = null; gameT = 0; effort = 2; govWall = 0; govGame = 0; lastLoad = NaN;
    ex.edge_play_effort(effort);
    postMessage({ type: 'world', surface, dims, lines, mask }, [surface.buffer, lines.buffer, mask.buffer]);
    running = true; schedule();
  } else if (m.type === 'cmd') {
    if (ex) ex.edge_play_cmd(m.c[0], m.c[1], m.c[2], m.c[3]);
  } else if (m.type === 'skate') {
    if (ex) ex.edge_play_skate(m.side);
  } else if (m.type === 'pause') {
    running = false; anchor = null;
  } else if (m.type === 'resume') {
    if (!running && !down && !failed && ex && cfg) { running = true; anchor = null; schedule(); }
  } else if (m.type === 'report') {
    // The page wants the session's record so far (save button).
    if (rec && cfg) postMessage({ type: 'session', stats: stats(), inputs: rec.inputs, calib: calibInfo, report: true });
  }
};
