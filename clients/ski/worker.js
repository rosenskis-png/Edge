// Edge Ski worker (0018): runs the physics (the core as WebAssembly, one
// thread) and posts frames. Every step is taken: when the physics is slower
// than real time, game time slows (the HUD shows the factor).
'use strict';
const HEADER = 24, SEED = 1;
let ex = null, running = false, inp = [0, 0, 0, 0];
let lastGood = null, downFor = 0, rate = 1;
const chan = new MessageChannel();
chan.port1.onmessage = tick;
const f64 = (p, n) => new Float64Array(ex.memory.buffer, p, n);
const f32 = (p, n) => new Float32Array(ex.memory.buffer, p, n);

function frame() {
  const p = ex.edge_ski_frame();
  return Float64Array.from(f64(p, ex.edge_ski_len()));
}

function respawn() {
  const g = lastGood || null;
  if (g) ex.edge_ski_respawn(SEED, g[0], g[1], g[2]);
  else ex.edge_ski_new(SEED, 0, 0, 10, 40, 0.3, 2);
  downFor = 0;
  postMessage({ type: 'respawn' });
}

let t0 = 0, g0 = 0, goodT = 0;
function tick() {
  if (!running) return;
  const start = performance.now();
  ex.edge_ski_input(inp[0], inp[1], inp[2], inp[3]);
  let ok = 1;
  // Step for about one display frame of wall time.
  while (performance.now() - start < 14) {
    ok = ex.edge_ski_step();
    if (!ok) break;
  }
  const f = frame();
  const t = f[0];
  // Game-time rate, smoothed.
  const now = performance.now();
  if (now - t0 > 500) { if (t0) rate = 0.6 * rate + 0.4 * (t - g0) / ((now - t0) / 1000); t0 = now; g0 = t; }
  const fallen = f[3], failed = f[4] > 0 || !ok;
  // Remember a good place to restart from (on the snow, upright, moving).
  const bx = f[HEADER], by = f[HEADER + 1];
  if (!fallen && t - goodT > 1.5 && f[2] > 1) {
    goodT = t;
    const heading = 0; // the start's angle off the fall line
    lastGood = [bx, by, 25];
  }
  const severe = fallen === 1 || fallen === 3 || fallen === 5;
  downFor = severe ? downFor + 1 : 0;
  postMessage({ type: 'frame', f, rate, failed }, [f.buffer]);
  if (failed || downFor > 60) { setTimeout(respawn, failed ? 300 : 0); }
  chan.port2.postMessage(0);
}

onmessage = async (ev) => {
  const m = ev.data;
  if (m.type === 'init') {
    const r = await fetch('edge_wasm.wasm');
    const { instance } = await WebAssembly.instantiate(await r.arrayBuffer(), {});
    ex = instance.exports;
    const sp = ex.edge_ski_surface(SEED, 2);
    const dims = Array.from(f64(ex.edge_ski_dims(), 3));
    const surface = Float32Array.from(f32(sp, dims[0] * dims[1]));
    const sc = ex.edge_ski_scene(SEED);
    const scene = Float64Array.from(f64(sc, ex.edge_ski_len()));
    ex.edge_ski_new(SEED, 0, 0, 10, 40, 0.3, 2);
    postMessage({ type: 'world', surface, dims, scene }, [surface.buffer, scene.buffer]);
    running = true;
    chan.port2.postMessage(0);
  } else if (m.type === 'input') {
    inp = m.c;
  } else if (m.type === 'reset') {
    lastGood = m.top ? null : lastGood;
    respawn();
  } else if (m.type === 'pause') {
    running = !m.on;
    if (running) { t0 = 0; chan.port2.postMessage(0); }
  }
};
