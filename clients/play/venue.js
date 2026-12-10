// Flight build, fifth pass: the event venues, winter-games style (an
// original "Edge 2027" look, no real games' marks): GS gates, B-nets,
// start house, finish arch, stands and crowd, scoreboard, banners, speed
// signs, flags, a judges' tower; and the race clock. Positions come from
// the physics side (play/src/events.rs); this only draws and times.
import * as THREE from './three.module.min.js';

const RED = 0xd42a2f, BLUE = 0x1f5bd0, GOLD = 0xe8b22a, NAVY = 0x13254a;
let s = 2027; const rnd = () => (s = (s * 1103515245 + 12345) & 0x7fffffff) / 0x7fffffff;

// A canvas texture with text lines on a colour.
export function textTex(lines, w, h, bg, fg = '#fff', opts = {}) {
  const c = document.createElement('canvas'); c.width = w; c.height = h;
  const g = c.getContext('2d');
  g.fillStyle = bg; g.fillRect(0, 0, w, h);
  if (opts.stripe) { g.fillStyle = opts.stripe; g.fillRect(0, h * 0.82, w, h * 0.08); g.fillRect(0, h * 0.1, w, h * 0.08); }
  g.fillStyle = fg; g.textAlign = 'center'; g.textBaseline = 'middle';
  const n = lines.length;
  lines.forEach((t, k) => {
    const size = (opts.size || 0.5) * h / n * (k === 0 && opts.bigFirst ? 1.15 : 1);
    g.font = `700 ${size}px "Inter Tight", system-ui, sans-serif`;
    g.fillText(t, w / 2, h * (k + 0.5) / n);
  });
  if (opts.flake) { // the emblem: a six-armed snowflake
    g.strokeStyle = opts.flake; g.lineWidth = h * 0.035; g.lineCap = 'round';
    for (const cx of [h * 0.55, w - h * 0.55]) for (let a = 0; a < 6; a++) {
      const r = h * 0.3, an = a * Math.PI / 3, ex = cx + Math.cos(an) * r, ey = h / 2 + Math.sin(an) * r;
      g.beginPath(); g.moveTo(cx, h / 2); g.lineTo(ex, ey); g.stroke();
      const mx = cx + Math.cos(an) * r * 0.6, my = h / 2 + Math.sin(an) * r * 0.6;
      for (const sg of [-1, 1]) { g.beginPath(); g.moveTo(mx, my); g.lineTo(mx + Math.cos(an + sg * 0.8) * r * 0.3, my + Math.sin(an + sg * 0.8) * r * 0.3); g.stroke(); }
    }
  }
  const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 4;
  return t;
}

const lam = (color, o = {}) => new THREE.MeshLambertMaterial(Object.assign({ color }, o));

// A flat board of w × h (m), standing on its bottom edge, facing +x.
function board(w, h, mat) {
  const g = new THREE.PlaneGeometry(w, h); g.rotateX(Math.PI / 2); g.rotateZ(-Math.PI / 2); g.translate(0, 0, h / 2);
  const m = new THREE.Mesh(g, mat); return m;
}
function place(o, x, y, z, heading) { o.position.set(x, y, z); o.rotation.set(0, 0, heading); return o; }

export function buildVenue(group, gates, decor, hAt) {
  const H = (x, y) => hAt(x, y);
  const out = { scoreboards: [] };
  // ---- gates: four poles, two panels each, red and blue alternating ----
  if (gates.length) {
    const pole = new THREE.CylinderGeometry(0.017, 0.017, 1.85, 6); pole.rotateX(Math.PI / 2); pole.translate(0, 0, 0.92);
    const poles = new THREE.InstancedMesh(pole, lam(0xffffff), gates.length * 4);
    const pg = new THREE.PlaneGeometry(0.75, 0.52); pg.rotateX(Math.PI / 2); pg.rotateZ(Math.PI / 2);
    const mats = [RED, BLUE].map(c => new THREE.MeshLambertMaterial({ map: textTex(['EDGE'], 192, 128, '#' + c.toString(16).padStart(6, '0'), '#fff', { stripe: '#fff', size: 0.42 }), side: THREE.DoubleSide }));
    const panels = [0, 1].map(k => new THREE.InstancedMesh(pg, mats[k], gates.length * 2));
    const m4 = new THREE.Matrix4(), q = new THREE.Quaternion(), v = new THREE.Vector3(), sc = new THREE.Vector3(1, 1, 1);
    const cnt = [0, 0]; let pi = 0;
    for (const [x, yi, yo, c] of gates) {
      const sg = Math.sign(yo - yi) || 1;
      const ys = [yi, yi + sg * 0.75, yo - sg * 0.75, yo];
      for (const y of ys) { m4.compose(v.set(x, y, H(x, y) - 0.05), q, sc); poles.setMatrixAt(pi++, m4); }
      for (const [a, b] of [[ys[0], ys[1]], [ys[2], ys[3]]]) { const y = (a + b) / 2; m4.compose(v.set(x, y, H(x, y) + 1.3), q, sc); panels[c].setMatrixAt(cnt[c]++, m4); }
    }
    panels.forEach((p, k) => { p.count = cnt[k]; p.castShadow = true; group.add(p); });
    poles.castShadow = true; group.add(poles);
  }
  // ---- nets (kind 3): mesh panels 2.2 m tall on posts, with banners ----
  const nets = decor.filter(d => d[0] === 3);
  if (nets.length) {
    const c = document.createElement('canvas'); c.width = c.height = 64; const g = c.getContext('2d');
    g.clearRect(0, 0, 64, 64); g.strokeStyle = 'rgba(255,255,255,1)'; g.lineWidth = 5;
    for (let k = 0; k <= 64; k += 16) { g.beginPath(); g.moveTo(k, 0); g.lineTo(k, 64); g.stroke(); g.beginPath(); g.moveTo(0, k); g.lineTo(64, k); g.stroke(); }
    const tex = new THREE.CanvasTexture(c); tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
    const pos = [], col = [], uv = [], idx = [];
    const posts = [];
    const banners = [];
    nets.forEach(([, x0, y0, x1, y1, ci], si) => {
      const cc = new THREE.Color(ci ? BLUE : RED);
      const n = 5, base = pos.length / 3;
      for (let k = 0; k <= n; k++) {
        const u = k / n, x = x0 + (x1 - x0) * u, y = y0 + (y1 - y0) * u, z = H(x, y);
        pos.push(x, y, z + 0.05, x, y, z + 2.25);
        const L = Math.hypot(x1 - x0, y1 - y0) * u;
        uv.push(L / 0.5, 0, L / 0.5, 2.2 / 0.5);
        col.push(cc.r, cc.g, cc.b, cc.r, cc.g, cc.b);
        if (k < n) idx.push(base + k * 2, base + k * 2 + 2, base + k * 2 + 3, base + k * 2, base + k * 2 + 3, base + k * 2 + 1);
        posts.push([x, y, z]);
      }
      if (si % 3 === 0) banners.push([x0, y0, x1, y1]);
    });
    const ng = new THREE.BufferGeometry();
    ng.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); ng.setAttribute('color', new THREE.Float32BufferAttribute(col, 3)); ng.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2)); ng.setIndex(idx); ng.computeVertexNormals();
    group.add(new THREE.Mesh(ng, new THREE.MeshLambertMaterial({ vertexColors: true, map: tex, alphaTest: 0.4, transparent: false, side: THREE.DoubleSide })));
    const pgm = new THREE.CylinderGeometry(0.03, 0.03, 2.4, 5); pgm.rotateX(Math.PI / 2); pgm.translate(0, 0, 1.2);
    const pm = new THREE.InstancedMesh(pgm, lam(0x222831), posts.length);
    const m4 = new THREE.Matrix4(), q = new THREE.Quaternion(), v = new THREE.Vector3(), sc = new THREE.Vector3(1, 1, 1);
    posts.forEach(([x, y, z], k) => { m4.compose(v.set(x, y, z), q, sc); pm.setMatrixAt(k, m4); });
    group.add(pm);
    const bt = [textTex(['EDGE 2027  ·  GIANT SLALOM'], 1024, 96, '#13254a', '#fff', { size: 0.62 }), textTex(['EDGE WINTER GAMES'], 1024, 96, '#d42a2f', '#fff', { size: 0.62 })];
    banners.forEach(([x0, y0, x1, y1], k) => {
      const L = Math.hypot(x1 - x0, y1 - y0), a = Math.atan2(y1 - y0, x1 - x0);
      const b = board(L * 0.9, 0.9, new THREE.MeshLambertMaterial({ map: bt[k % 2], side: THREE.DoubleSide }));
      b.rotation.z = a + Math.PI / 2;
      const xm = (x0 + x1) / 2, ym = (y0 + y1) / 2;
      b.position.set(xm, ym, H(xm, ym) + 0.15);
      group.add(b);
    });
  }
  for (const d of decor) {
    const [k, x, y, a, b, c] = d;
    if (k === 1) group.add(startHouse(x, y, H(x, y), a));
    else if (k === 2) group.add(finishArch(x, y, a, H));
    else if (k === 4) group.add(stand(x, y, a, b, H));
    else if (k === 5) group.add(speedSign(x, y, H(x, y), a, b));
    else if (k === 6) {
      const bb = board(b, 1.1, new THREE.MeshLambertMaterial({ map: textTex(['EDGE 2027'], 512, 64, c ? '#1f5bd0' : '#d42a2f', '#fff', { size: 0.7 }), side: THREE.DoubleSide }));
      bb.material.map.wrapS = THREE.RepeatWrapping; bb.material.map.repeat.set(Math.max(1, Math.round(b / 6)), 1);
      place(bb, x, y, H(x, y) + 0.1, a); group.add(bb);
    } else if (k === 7) { const sb = scoreboard(x, y, H(x, y), a); out.scoreboards.push(sb); group.add(sb.obj); }
    else if (k === 9) group.add(timingPosts(x, y, a, b, H));
    else if (k === 10) group.add(tower(x, y, H(x, y), a));
    else if (k === 11) group.add(flag(x, y, H(x, y)));
  }
  return out;
}

function startHouse(x, y, z, h) {
  const g = new THREE.Group();
  const white = lam(0xf4f6f8), navy = lam(NAVY);
  for (const sg of [-1, 1]) { const w = new THREE.Mesh(new THREE.BoxGeometry(5, 0.3, 3.0), navy); w.position.set(0, sg * 2.3, 1.5); w.castShadow = true; g.add(w); }
  const roof = new THREE.Mesh(new THREE.BoxGeometry(5.6, 5.2, 0.35), white); roof.position.set(0, 0, 3.15); roof.castShadow = true; g.add(roof);
  const sign = board(4.6, 1.0, new THREE.MeshLambertMaterial({ map: textTex(['START'], 512, 112, '#d42a2f', '#fff', { size: 0.8, flake: '#fff' }), side: THREE.DoubleSide }));
  sign.position.set(2.6, 0, 3.3); g.add(sign);
  const back = board(4.6, 1.0, sign.material); back.position.set(-2.6, 0, 3.3); back.rotation.z = Math.PI; g.add(back);
  return place(g, x, y, z, h);
}

function finishArch(x, y, w, H) {
  const g = new THREE.Group(), navy = lam(NAVY);
  const z = H(x, y);
  for (const sg of [-1, 1]) { const p = new THREE.Mesh(new THREE.BoxGeometry(1.4, 1.4, 7.5), navy); p.position.set(0, sg * w / 2, H(x, y + sg * w / 2) - z + 3.75); p.castShadow = true; g.add(p); }
  const beam = new THREE.Mesh(new THREE.BoxGeometry(1.2, w + 1.4, 2.2), navy); beam.position.set(0, 0, 7.6); beam.castShadow = true; g.add(beam);
  const t = textTex(['FINISH', 'EDGE 2027 · GIANT SLALOM'], 1024, 160, '#13254a', '#fff', { size: 0.62, bigFirst: true, flake: '#e8b22a' });
  for (const sg of [-1, 1]) { const b = board(w, 2.0, new THREE.MeshBasicMaterial({ map: t, side: THREE.DoubleSide })); b.position.set(sg * 0.62, 0, 6.5); g.add(b); }
  // The line: a red band across the snow.
  const n = 24, pos = [], idx = [];
  for (let k = 0; k <= n; k++) { const yy = y - w / 2 + w * k / n, zz = H(x, yy) + 0.04; pos.push(-0.25, yy - y, zz - z, 0.25, yy - y, zz - z); if (k < n) idx.push(k * 2, k * 2 + 1, k * 2 + 3, k * 2, k * 2 + 3, k * 2 + 2); }
  const lg = new THREE.BufferGeometry(); lg.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); lg.setIndex(idx); lg.computeVertexNormals();
  g.add(new THREE.Mesh(lg, new THREE.MeshLambertMaterial({ color: RED, polygonOffset: true, polygonOffsetFactor: -2 })));
  return place(g, x, y, z, 0);
}

function stand(x, y, h, len, H) {
  const g = new THREE.Group(), rows = 5;
  const z = H(x, y);
  const seat = lam(0xdfe5ec), frame = lam(0x39414d);
  // Rows step up away from the course (the stand faces heading h: local +x).
  for (let r = 0; r < rows; r++) {
    const b = new THREE.Mesh(new THREE.BoxGeometry(1.3, len, 0.6 + r * 0.7), r % 2 ? seat : frame);
    b.position.set(-r * 1.3, 0, (0.6 + r * 0.7) / 2); b.castShadow = true; g.add(b);
  }
  const back = board(len, 3, new THREE.MeshLambertMaterial({ map: textTex(['EDGE WINTER GAMES 2027'], 1024, 128, '#13254a', '#fff', { size: 0.55, flake: '#e8b22a' }), side: THREE.DoubleSide }));
  back.rotation.z = Math.PI; back.position.set(-rows * 1.3 + 0.4, 0, 3.6 + rows * 0.7); g.add(back);
  // The crowd: bodies and heads, in jackets of every colour.
  const per = Math.floor(len / 0.65), n = rows * per;
  const body = new THREE.CapsuleGeometry(0.22, 0.5, 2, 6); body.rotateX(Math.PI / 2); body.translate(0, 0, 0.47);
  const head = new THREE.SphereGeometry(0.13, 8, 6); head.translate(0, 0, 1.05);
  const bi = new THREE.InstancedMesh(body, lam(0xffffff), n), hi = new THREE.InstancedMesh(head, lam(0xffffff), n);
  const jackets = [0xd42a2f, 0x1f5bd0, 0xe8b22a, 0x2e9e5b, 0xf1f1f1, 0x222222, 0xff7a1a, 0x7a3fd1, 0x15a3c7];
  const hats = [0xd42a2f, 0xffffff, 0x1f5bd0, 0xe8b22a, 0x222222, 0xc8a27a];
  const m4 = new THREE.Matrix4(), q = new THREE.Quaternion(), v = new THREE.Vector3(), sc = new THREE.Vector3(1, 1, 1), c3 = new THREE.Color();
  let k = 0;
  for (let r = 0; r < rows; r++) for (let i = 0; i < per; i++) {
    if (rnd() < 0.12) continue;
    const yy = -len / 2 + (i + 0.5) * len / per + (rnd() - 0.5) * 0.2;
    sc.setScalar(0.9 + rnd() * 0.2);
    m4.compose(v.set(-r * 1.3 + (rnd() - 0.5) * 0.3, yy, 0.6 + r * 0.7), q, sc); bi.setMatrixAt(k, m4); hi.setMatrixAt(k, m4);
    bi.setColorAt(k, c3.setHex(jackets[Math.floor(rnd() * jackets.length)])); hi.setColorAt(k, c3.setHex(hats[Math.floor(rnd() * hats.length)]));
    k++;
  }
  bi.count = hi.count = k; g.add(bi, hi);
  return place(g, x, y, z, h);
}

function speedSign(x, y, z, kmh, deck) {
  const g = new THREE.Group();
  const p = new THREE.Mesh(new THREE.CylinderGeometry(0.05, 0.05, 2.4, 6), lam(0x333a44)); p.rotation.x = Math.PI / 2; p.position.z = 1.2; g.add(p);
  const b = board(1.9, 1.1, new THREE.MeshBasicMaterial({ map: textTex([`${deck} m`, `${kmh} km/h`], 256, 150, '#13254a', '#fff', { size: 0.7, bigFirst: true }), side: THREE.DoubleSide }));
  b.rotation.z = Math.PI; b.position.set(0, 0, 2.0); g.add(b);
  return place(g, x, y, z, 0);
}

function scoreboard(x, y, z, h) {
  const g = new THREE.Group();
  for (const sg of [-1, 1]) { const p = new THREE.Mesh(new THREE.BoxGeometry(0.4, 0.4, 5), lam(0x2a303a)); p.position.set(0, sg * 5, 2.5); g.add(p); }
  const c = document.createElement('canvas'); c.width = 1024; c.height = 512;
  const tex = new THREE.CanvasTexture(c); tex.colorSpace = THREE.SRGBColorSpace;
  const b = board(12, 6, new THREE.MeshBasicMaterial({ map: tex, side: THREE.DoubleSide })); b.position.z = 4.5; g.add(b);
  const draw = lines => {
    const x2 = c.getContext('2d'); x2.fillStyle = '#0b1530'; x2.fillRect(0, 0, 1024, 512);
    x2.fillStyle = '#e8b22a'; x2.fillRect(0, 0, 1024, 70);
    x2.fillStyle = '#0b1530'; x2.font = '700 46px "Inter Tight", system-ui, sans-serif'; x2.textAlign = 'center'; x2.fillText('EDGE WINTER GAMES 2027', 512, 50);
    x2.font = '700 64px "Inter Tight", system-ui, sans-serif';
    lines.forEach((t, k) => { x2.fillStyle = k === 0 ? '#ffffff' : '#9fc0ff'; x2.fillText(t, 512, 160 + k * 100); });
    tex.needsUpdate = true;
  };
  draw(['Welcome', '']);
  return { obj: place(g, x, y, z, h), draw };
}

function timingPosts(x, y0, y1, kind, H) {
  const g = new THREE.Group();
  const col = kind === 1 ? RED : kind === 0 ? 0x2e9e5b : GOLD;
  for (const y of [y0, y1]) {
    const p = new THREE.Mesh(new THREE.BoxGeometry(0.18, 0.18, 1.3), lam(col)); p.position.set(x, y, H(x, y) + 0.65); p.castShadow = true; g.add(p);
  }
  return g;
}

function tower(x, y, z, h) {
  const g = new THREE.Group();
  const t = new THREE.Mesh(new THREE.BoxGeometry(4.5, 4.5, 9), lam(0xe6eaef)); t.position.z = 4.5; t.castShadow = true; g.add(t);
  const win = new THREE.Mesh(new THREE.BoxGeometry(4.6, 4.6, 1.6), lam(0x16263f)); win.position.z = 7.4; g.add(win);
  const sign = board(4.4, 0.9, new THREE.MeshBasicMaterial({ map: textTex(['JUDGES'], 256, 52, '#13254a', '#fff', { size: 0.8 }), side: THREE.DoubleSide }));
  sign.position.set(2.3, 0, 5.4); g.add(sign);
  return place(g, x, y, z, h);
}

const FLAGS = [[0xd42a2f, 0xffffff, 0x1f5bd0], [0x2e9e5b, 0xffffff, 0xe8b22a], [0x13254a, 0xe8b22a, 0x13254a], [0xffffff, 0xd42a2f, 0xffffff], [0x1f5bd0, 0xe8b22a, 0x1f5bd0], [0x222222, 0xd42a2f, 0xe8b22a]];
function flag(x, y, z) {
  const g = new THREE.Group();
  const p = new THREE.Mesh(new THREE.CylinderGeometry(0.04, 0.04, 6.5, 6), lam(0xdddddd)); p.rotation.x = Math.PI / 2; p.position.z = 3.25; g.add(p);
  const cols = FLAGS[Math.floor(rnd() * FLAGS.length)];
  cols.forEach((c, k) => { const s = new THREE.Mesh(new THREE.PlaneGeometry(0.6, 1.0), new THREE.MeshLambertMaterial({ color: c, side: THREE.DoubleSide })); s.rotation.x = Math.PI / 2; s.position.set(0, 0.32 + 0.6 * k, 5.9); g.add(s); });
  return place(g, x, y, z, rnd() * 6.28);
}

// ---- the race clock ----
export class Race {
  constructor(gates, decor, key) {
    this.gates = gates;
    const tl = decor.filter(d => d[0] === 9);
    // Timing lines: [9, x, y from, y to, kind (0 start, 1 finish, 2 split), 0].
    this.startX = (tl.find(d => d[4] === 0) || [0, 0])[1];
    this.finishX = (tl.find(d => d[4] === 1) || [0, Infinity])[1];
    this.splitX = tl.filter(d => d[4] === 2).map(d => d[1]);
    this.key = key;
    try { this.best = JSON.parse(localStorage.getItem(key) || 'null'); } catch (e) { this.best = null; }
    this.reset();
  }
  reset() { this.t0 = null; this.next = 0; this.missed = []; this.splits = []; this.result = null; this.prev = null; this.passed = 0; }
  // Trunk at (x, y) at game time t: returns the events this step.
  update(t, x, y) {
    const ev = [];
    const p = this.prev; this.prev = [t, x, y];
    if (!p || this.result) return ev;
    const cross = X => p[1] < X && x >= X ? (X - p[1]) / (x - p[1]) : -1;
    let u = cross(this.startX);
    if (this.t0 === null && u >= 0) { this.t0 = p[0] + (t - p[0]) * u; ev.push({ e: 'start' }); }
    if (this.t0 === null) return ev;
    while (this.next < this.gates.length && x >= this.gates[this.next][0]) {
      const [gx, yi, yo] = this.gates[this.next];
      const v = cross(gx);
      const yy = v >= 0 ? p[2] + (y - p[2]) * v : y;
      const lo = Math.min(yi, yo) - 0.3, hi = Math.max(yi, yo) + 0.3;
      if (yy < lo || yy > hi) { this.missed.push(this.next + 1); ev.push({ e: 'miss', gate: this.next + 1 }); } else { this.passed++; ev.push({ e: 'gate', gate: this.next + 1 }); }
      this.next++;
    }
    this.splitX.forEach((X, k) => {
      const v = cross(X);
      if (v >= 0 && this.splits[k] === undefined) {
        const st = p[0] + (t - p[0]) * v - this.t0; this.splits[k] = st;
        const b = this.best && this.best.splits ? this.best.splits[k] : undefined;
        ev.push({ e: 'split', k, t: st, diff: b !== undefined ? st - b : null });
      }
    });
    u = cross(this.finishX);
    if (u >= 0) {
      const ft = p[0] + (t - p[0]) * u - this.t0;
      // Gates not reached count as missed.
      while (this.next < this.gates.length) { this.missed.push(this.next + 1); this.next++; }
      const dsq = this.missed.length > 0;
      const prevBest = this.best;
      const isBest = !dsq && (!prevBest || ft < prevBest.t);
      if (isBest) { this.best = { t: ft, splits: this.splits.slice() }; try { localStorage.setItem(this.key, JSON.stringify(this.best)); } catch (e) {} }
      this.result = { t: ft, dsq, missed: this.missed.slice(), best: isBest, prev: prevBest ? prevBest.t : null };
      ev.push({ e: 'finish', ...this.result });
    }
    return ev;
  }
  clock(t) { return this.t0 === null ? 0 : this.result ? this.result.t : t - this.t0; }
}

export function fmtTime(t) {
  const m = Math.floor(t / 60), s = t - m * 60;
  return (m ? m + ':' + (s < 10 ? '0' : '') : '') + s.toFixed(2);
}
