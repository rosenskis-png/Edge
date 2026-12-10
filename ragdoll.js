// Flight build, fifth pass: the fall. When the physics knocks the skier
// down, the run's last state seeds a cheap ragdoll here (Verlet particles
// and distance constraints on the drawn terrain), so the skier tumbles,
// slides and comes to rest instead of the run freezing. Skis release on a
// hard hit. Drawn only: the physics run has ended.
import * as THREE from './three.module.min.js';

const G = 9.81, SUB = 1 / 240;
// Torso points in the trunk's frame (x forward, y left, z up), with
// inverse mass and radius: pelvis, chest, head, shoulders, hips.
const TORSO = [[0, 0, -0.16, 1 / 15, 0.16], [0, 0, 0.3, 1 / 15, 0.18], [0.02, 0, 0.66, 1 / 5, 0.13], [0.05, 0.2, 0.42, 1 / 6, 0.08], [0.05, -0.2, 0.42, 1 / 6, 0.08], [0, 0.1, -0.2, 1 / 8, 0.09], [0, -0.1, -0.2, 1 / 8, 0.09]];
const PELVIS = 0, CHEST = 1, SHL = 3, SHR = 4, HIPL = 5, HIPR = 6;

export class Ragdoll {
  constructor() { this.active = false; this.done = false; }

  // f: the last frame; H: its header length; PS: per-station length;
  // knees: the drawn knees [L, R]; world: { hAt, codeAt }.
  start(f, H, PS, knees, world) {
    this.world = world;
    const B = H, T = new THREE.Vector3(f[B], f[B + 1], f[B + 2]);
    const ax = [new THREE.Vector3(f[B + 3], f[B + 4], f[B + 5]), new THREE.Vector3(f[B + 6], f[B + 7], f[B + 8]), new THREE.Vector3(f[B + 9], f[B + 10], f[B + 11])];
    const v = new THREE.Vector3(f[29], f[30], f[31]), w = new THREE.Vector3(f[32 + 1], f[32 + 2], f[32 + 3]);
    const P = [], inv = [], rad = [];
    const add = (p, im, r) => { P.push(p); inv.push(im); rad.push(r); return P.length - 1; };
    for (const [x, y, z, im, r] of TORSO) add(T.clone().addScaledVector(ax[0], x).addScaledVector(ax[1], y).addScaledVector(ax[2], z), im, r);
    const L = B + 36;
    const ank = [0, 1].map(k => new THREE.Vector3(f[L + k * 6 + 3], f[L + k * 6 + 4], f[L + k * 6 + 5]));
    const kn = [0, 1].map(k => knees[k] ? knees[k].clone() : ank[k].clone().lerp(P[HIPL + k], 0.5));
    this.knee = kn.map((p, k) => add(p, 1 / 6, 0.07));
    this.foot = ank.map(p => add(p, 1 / 4, 0.08));
    // Skis: tip and tail from the first and last stations.
    const nst = f[18];
    let base = L + 12;
    this.ski = [];
    for (let k = 0; k < 2; k++) {
      const s0 = base, s1 = base + (nst - 1) * PS;
      const a = new THREE.Vector3(f[s0], f[s0 + 1], f[s0 + 2]), b = new THREE.Vector3(f[s1], f[s1 + 1], f[s1 + 2]);
      const tip = a.x * ax[0].x + a.y * ax[0].y + a.z * ax[0].z > b.x * ax[0].x + b.y * ax[0].y + b.z * ax[0].z ? a : b;
      const tail = tip === a ? b : a;
      this.ski.push([add(tip, 1, 0.03), add(tail, 1, 0.03)]);
      base += nst * PS + 4;
    }
    // Velocities: the trunk's, plus its spin.
    const pp = P.map(p => { const r = p.clone().sub(T); const vi = v.clone().add(w.clone().cross(r)); return p.clone().addScaledVector(vi, -SUB); });
    this.P = P; this.PP = pp; this.inv = inv; this.rad = rad;
    // Constraints: the torso rigid (every pair), legs, skis to the feet.
    const C = [];
    const link = (a, b, k = 1) => C.push([a, b, P[a].distanceTo(P[b]), k]);
    for (let a = 0; a < TORSO.length; a++) for (let b = a + 1; b < TORSO.length; b++) link(a, b);
    for (let k = 0; k < 2; k++) { link(HIPL + k, this.knee[k]); link(this.knee[k], this.foot[k]); link(PELVIS, this.foot[k], 0.15); }
    this.C = C;
    this.bind = [];
    for (let k = 0; k < 2; k++) {
      const [t, l] = this.ski[k];
      link(t, l);
      this.bind.push([C.length, C.length + 1]);
      link(this.foot[k], t); link(this.foot[k], l);
    }
    this.released = [false, false];
    this.acc = 0; this.t = 0; this.still = 0;
    this.active = true; this.done = false;
    this.vel = v.clone();
  }

  stop() { this.active = false; this.done = false; }

  step(dt) {
    if (!this.active) return;
    this.acc += Math.min(dt, 0.1);
    while (this.acc >= SUB) { this.acc -= SUB; this.sub(); }
    // At rest for 0.8 s, or 8 s in: done.
    const sp = this.P[PELVIS].distanceTo(this.PP[PELVIS]) / SUB;
    this.still = sp < 0.3 ? this.still + dt : 0;
    if (this.still > 0.8 || this.t > 8) this.done = true;
  }

  sub() {
    const { P, PP, inv, rad, world } = this;
    this.t += SUB;
    for (let i = 0; i < P.length; i++) {
      const p = P[i], q = PP[i];
      const vx = (p.x - q.x) * 0.9995, vy = (p.y - q.y) * 0.9995, vz = (p.z - q.z) * 0.9995;
      q.copy(p);
      p.x += vx; p.y += vy; p.z += vz - G * SUB * SUB;
    }
    for (let it = 0; it < 6; it++) {
      for (const [a, b, l, k] of this.C) {
        if (l < 0) continue;
        const pa = P[a], pb = P[b];
        const dx = pb.x - pa.x, dy = pb.y - pa.y, dz = pb.z - pa.z;
        const d = Math.hypot(dx, dy, dz) || 1e-9;
        // The pelvis–foot link only stops the leg folding through itself.
        if (k < 1 && d > l * 0.6 && d < l * 1.05) continue;
        const wa = inv[a], wb = inv[b], c = (d - l) / d / (wa + wb) * (k < 1 ? 1 : k);
        pa.x += dx * c * wa; pa.y += dy * c * wa; pa.z += dz * c * wa;
        pb.x -= dx * c * wb; pb.y -= dy * c * wb; pb.z -= dz * c * wb;
      }
      for (let i = 0; i < P.length; i++) this.collide(i, it === 0);
    }
    this.vel.set(P[PELVIS].x - PP[PELVIS].x, P[PELVIS].y - PP[PELVIS].y, P[PELVIS].z - PP[PELVIS].z).multiplyScalar(1 / SUB);
  }

  collide(i, friction) {
    const p = this.P[i], q = this.PP[i], r = this.rad[i], { hAt, codeAt } = this.world;
    const h = hAt(p.x, p.y);
    const gx = (hAt(p.x + 0.5, p.y) - hAt(p.x - 0.5, p.y)), gy = (hAt(p.x, p.y + 0.5) - hAt(p.x, p.y - 0.5));
    const nl = Math.hypot(gx, gy, 1), nx = -gx / nl, ny = -gy / nl, nz = 1 / nl;
    const s = (p.z - h) * nz - r;
    if (s >= 0) return;
    p.x -= nx * s; p.y -= ny * s; p.z -= nz * s;
    if (!friction) return;
    const rock = codeAt(p.x, p.y) === 1;
    const mu = rock ? 0.6 : 0.32, e = rock ? 0.25 : 0.05;
    let vx = p.x - q.x, vy = p.y - q.y, vz = p.z - q.z;
    const vn = vx * nx + vy * ny + vz * nz;
    if (vn >= 0) return;
    // A hard hit on a ski releases it from the boot.
    for (let k = 0; k < 2; k++) if (!this.released[k] && this.ski[k].includes(i) && -vn / SUB > 4) { this.released[k] = true; for (const c of this.bind[k]) this.C[c][2] = -1; }
    const tx = vx - vn * nx, ty = vy - vn * ny, tz = vz - vn * nz, tl = Math.hypot(tx, ty, tz);
    const f = tl > 1e-9 ? Math.max(0, 1 - mu * -vn / tl) : 0;
    vx = tx * f - e * vn * nx; vy = ty * f - e * vn * ny; vz = tz * f - e * vn * nz;
    q.set(p.x - vx, p.y - vy, p.z - vz);
  }

  get centre() { return this.P[PELVIS]; }

  // Draws the body with the skier's own meshes, and the skis as boards.
  apply(m) {
    const P = this.P;
    const z = P[CHEST].clone().sub(P[PELVIS]).normalize();
    const y = P[SHL].clone().sub(P[SHR]); y.addScaledVector(z, -y.dot(z)).normalize();
    const x = new THREE.Vector3().crossVectors(y, z);
    const R = new THREE.Matrix4().makeBasis(x, y, z);
    m.trunk.quaternion.setFromRotationMatrix(R);
    m.trunk.position.copy(P[PELVIS]).addScaledVector(z, 0.16);
    for (let k = 0; k < 2; k++) {
      m.segment(m.thighs[k], P[HIPL + k], P[this.knee[k]]);
      m.segment(m.shins[k], P[this.knee[k]], P[this.foot[k]]);
      const [t, l] = this.ski[k];
      const ax = P[t].clone().sub(P[l]).normalize();
      const up = new THREE.Vector3(0, 0, 1); up.addScaledVector(ax, -up.dot(ax)); if (up.lengthSq() < 1e-6) up.set(1, 0, 0); up.normalize();
      const side = new THREE.Vector3().crossVectors(up, ax);
      const Rk = new THREE.Matrix4().makeBasis(ax, side, up);
      m.boards[k].quaternion.setFromRotationMatrix(Rk);
      m.boards[k].position.copy(P[t]).add(P[l]).multiplyScalar(0.5);
      m.boots[k].position.copy(P[this.foot[k]]);
      if (this.released[k]) {
        const fx = P[this.foot[k]].clone().sub(P[this.knee[k]]).normalize();
        const s2 = new THREE.Vector3(fx.y, -fx.x, 0); if (s2.lengthSq() < 1e-6) s2.set(0, 1, 0); s2.normalize();
        m.boots[k].quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(new THREE.Vector3().crossVectors(s2, fx), s2, fx));
      } else m.boots[k].quaternion.copy(m.boards[k].quaternion);
    }
  }
}
