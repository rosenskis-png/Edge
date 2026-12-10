// Flight build, fifth pass: the look. A deep sky, a hard sun with baked
// terrain shadows and blue shade, wind-sculpted snow (two-scale ripple
// normals, sparkle), warm granite with snow on its ledges, and a mountain
// range round every level with forest in its valleys.
import * as THREE from './three.module.min.js';

export const SUN_DIR = new THREE.Vector3(0.24, 0.72, 0.62).normalize();

// ---------- noise (value noise, hashed; deterministic) ----------
function hash2(i, j) { let h = (i * 374761393 + j * 668265263) | 0; h = (h ^ (h >>> 13)) * 1274126177 | 0; return ((h ^ (h >>> 16)) >>> 0) / 4294967295; }
export function noise2(x, y) {
  const i = Math.floor(x), j = Math.floor(y), u = x - i, v = y - j;
  const su = u * u * (3 - 2 * u), sv = v * v * (3 - 2 * v);
  const a = hash2(i, j), b = hash2(i + 1, j), c = hash2(i, j + 1), d = hash2(i + 1, j + 1);
  return (a * (1 - su) + b * su) * (1 - sv) + (c * (1 - su) + d * su) * sv;
}
function ridged(x, y) {
  let s = 0, a = 1, f = 1, w = 0;
  for (let o = 0; o < 5; o++) { const n = 1 - Math.abs(noise2(x * f + o * 17.3, y * f - o * 9.1) * 2 - 1); s += a * n * n; w += a; a *= 0.5; f *= 2.03; }
  return s / w;
}

// ---------- sky ----------
export function makeSky() {
  const m = new THREE.ShaderMaterial({
    side: THREE.BackSide, depthWrite: false, fog: false, toneMapped: false,
    uniforms: { sun: { value: SUN_DIR.clone() } },
    vertexShader: 'varying vec3 vd; void main(){ vd = position; gl_Position = projectionMatrix * modelViewMatrix * vec4(position,1.0); }',
    fragmentShader: `uniform vec3 sun; varying vec3 vd;
      void main(){
        vec3 d = normalize(vd); float h = d.z;
        vec3 zen = vec3(0.09, 0.27, 0.62), mid = vec3(0.26, 0.48, 0.82), hor = vec3(0.76, 0.85, 0.94);
        vec3 c = mix(hor, mid, smoothstep(0.0, 0.16, h)); c = mix(c, zen, smoothstep(0.12, 0.8, h));
        if (h < 0.0) c = mix(hor, vec3(0.66, 0.74, 0.84), smoothstep(0.0, -0.25, h));
        float s = max(dot(d, sun), 0.0);
        c += vec3(1.0, 0.93, 0.80) * (pow(s, 1400.0) * 8.0 + pow(s, 90.0) * 0.30 + pow(s, 8.0) * 0.07);
        gl_FragColor = vec4(c, 1.0);
      }`,
  });
  const sky = new THREE.Mesh(new THREE.SphereGeometry(9000, 48, 24), m);
  sky.renderOrder = -1; sky.frustumCulled = false;
  return sky;
}

// ---------- snow maps: wind ripples and sastrugi (normal), sparkle (roughness) ----------
export function snowMaps(renderer) {
  const n = 512, H = new Float32Array(n * n);
  let s = 4242; const rnd = () => (s = (s * 1103515245 + 12345) & 0x7fffffff) / 0x7fffffff;
  // Ripples: integer wave vectors (so the tile repeats), mostly across one
  // wind direction, sharpened like real wind ripples; patchy.
  const waves = [];
  for (let k = 0; k < 7; k++) waves.push([Math.round(9 + rnd() * 9), Math.round((rnd() - 0.5) * 6), rnd() * 6.28, 0.5 + rnd() * 0.5]);
  const big = [[2, 1, rnd() * 6.28, 1.6], [3, -1, rnd() * 6.28, 1.1], [1, 2, rnd() * 6.28, 0.9]];
  for (let y = 0; y < n; y++) for (let x = 0; x < n; x++) {
    const u = x / n * 6.2832, v = y / n * 6.2832;
    const patch = 0.35 + 0.65 * noise2(x / 64, y / 64) * noise2((x + 999) / 37, y / 41) * 2.2;
    let h = 0;
    for (const [kx, ky, p, a] of waves) { const ph = kx * u + ky * v + p + 0.9 * Math.sin(u * 2 + v * 3 + p); h += a * patch * (Math.sin(ph) + 0.35 * Math.sin(2 * ph + 0.6)); }
    for (const [kx, ky, p, a] of big) h += a * 2.2 * Math.sin(kx * u + ky * v + p);
    h += (rnd() - 0.5) * 0.7;
    H[y * n + x] = h;
  }
  const c = document.createElement('canvas'); c.width = c.height = n;
  const g = c.getContext('2d'); const img = g.createImageData(n, n);
  const at = (x, y) => H[((y + n) % n) * n + ((x + n) % n)];
  for (let y = 0; y < n; y++) for (let x = 0; x < n; x++) {
    const dx = (at(x + 1, y) - at(x - 1, y)) * 1.0, dy = (at(x, y + 1) - at(x, y - 1)) * 1.0;
    const l = Math.hypot(dx, dy, 1), i = (y * n + x) * 4;
    img.data[i] = (-dx / l * 0.5 + 0.5) * 255; img.data[i + 1] = (-dy / l * 0.5 + 0.5) * 255; img.data[i + 2] = (1 / l * 0.5 + 0.5) * 255; img.data[i + 3] = 255;
  }
  g.putImageData(img, 0, 0);
  const normal = new THREE.CanvasTexture(c);
  normal.wrapS = normal.wrapT = THREE.RepeatWrapping; normal.colorSpace = THREE.NoColorSpace;
  normal.anisotropy = Math.min(8, renderer.capabilities.getMaxAnisotropy());
  const c2 = document.createElement('canvas'); c2.width = c2.height = 256;
  const g2 = c2.getContext('2d'); const im2 = g2.createImageData(256, 256);
  for (let i = 0; i < 256 * 256; i++) {
    const spark = rnd() < 0.012;
    const r = spark ? 40 : 205 + rnd() * 30;
    im2.data[i * 4] = r; im2.data[i * 4 + 1] = r; im2.data[i * 4 + 2] = r; im2.data[i * 4 + 3] = 255;
  }
  g2.putImageData(im2, 0, 0);
  const rough = new THREE.CanvasTexture(c2);
  rough.wrapS = rough.wrapT = THREE.RepeatWrapping; rough.colorSpace = THREE.NoColorSpace;
  return { normal, rough };
}

const NOISE_GLSL = `
float h3(vec3 p){ p = fract(p * 0.3183099 + 0.1); p *= 17.0; return fract(p.x * p.y * p.z * (p.x + p.y + p.z)); }
float vn3(vec3 x){ vec3 i = floor(x); vec3 f = fract(x); f = f * f * (3.0 - 2.0 * f);
  return mix(mix(mix(h3(i), h3(i + vec3(1,0,0)), f.x), mix(h3(i + vec3(0,1,0)), h3(i + vec3(1,1,0)), f.x), f.y),
             mix(mix(h3(i + vec3(0,0,1)), h3(i + vec3(1,0,1)), f.x), mix(h3(i + vec3(0,1,1)), h3(i + vec3(1,1,1)), f.x), f.y), f.z); }
`;

// The terrain's material: standard (physical) shading with a per-vertex
// `aux` = (sun visibility baked from the terrain, rock 0–1, ambient
// occlusion, groomed 0–1). Sun light is cut by the baked shadow, sky light
// by the occlusion; rock gets granite mottling and loses the snow ripples.
export function terrainMaterial(maps) {
  const m = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 1.0, metalness: 0.0, normalMap: maps.normal, normalScale: new THREE.Vector2(0.6, 0.6), roughnessMap: maps.rough });
  m.onBeforeCompile = sh => {
    sh.vertexShader = sh.vertexShader
      .replace('#include <common>', '#include <common>\nattribute vec4 aux; varying vec4 vAux; varying vec3 vWPos;')
      .replace('#include <begin_vertex>', '#include <begin_vertex>\nvAux = aux; vWPos = (modelMatrix * vec4(position, 1.0)).xyz;');
    sh.fragmentShader = sh.fragmentShader
      .replace('#include <common>', '#include <common>\nvarying vec4 vAux; varying vec3 vWPos;\n' + NOISE_GLSL)
      .replace('#include <color_fragment>', `#include <color_fragment>
        { float rk = vAux.y;
          float n1 = vn3(vWPos * 0.8), n2 = vn3(vWPos * 3.3 + 11.0), n3 = vn3(vec3(vWPos.xy * 0.12, vWPos.z * 1.7));
          float mott = 0.68 + 0.42 * n1 + 0.2 * n2 - 0.25 * smoothstep(0.6, 0.8, n3);
          diffuseColor.rgb *= mix(1.0, mott, rk);
          diffuseColor.rgb *= 1.0 - 0.025 * (1.0 - rk) * (n2 - 0.5); }`)
      .replace('vec3 mapN = texture2D( normalMap, vNormalMapUv ).xyz * 2.0 - 1.0;', `vec3 mapN = texture2D( normalMap, vNormalMapUv ).xyz * 2.0 - 1.0;
        vec3 mapN2 = texture2D( normalMap, vNormalMapUv * 0.137 + 0.31 ).xyz * 2.0 - 1.0;
        mapN.xy = (mapN.xy + 1.4 * mapN2.xy) * (1.0 - 0.9 * vAux.y) * (1.0 - 0.65 * vAux.w);
        mapN = normalize(mapN);`)
      .replace('#include <lights_fragment_begin>', THREE.ShaderChunk.lights_fragment_begin.replaceAll('RE_Direct( directLight,', 'directLight.color *= vAux.x; RE_Direct( directLight,'))
      .replace('#include <lights_fragment_end>', '#include <lights_fragment_end>\nreflectedLight.indirectDiffuse *= vAux.z;');
  };
  return m;
}

// Sun visibility (0–1) at every node of a height grid: a soft march toward
// the sun over the grid itself; `Z(i, j)` heights, spacing `d`.
export function bakeSun(Z, nx, ny, d, zmax) {
  const out = new Float32Array(nx * ny);
  const hl = Math.hypot(SUN_DIR.x, SUN_DIR.y), sx = SUN_DIR.x / hl, sy = SUN_DIR.y / hl, te = SUN_DIR.z / hl;
  const H = (x, y) => {
    const fi = x / d, fj = y / d, i = Math.floor(fi), j = Math.floor(fj);
    if (i < 0 || j < 0 || i >= nx - 1 || j >= ny - 1) return -Infinity;
    const u = fi - i, v = fj - j;
    return (Z(i, j) * (1 - u) + Z(i + 1, j) * u) * (1 - v) + (Z(i, j + 1) * (1 - u) + Z(i + 1, j + 1) * u) * v;
  };
  for (let j = 0; j < ny; j++) for (let i = 0; i < nx; i++) {
    const x = i * d, y = j * d, z0 = Z(i, j) + 0.25;
    let m = 1, t = 1.5 * d;
    while (t < 900) {
      const zr = z0 + t * te;
      if (zr > zmax + 2) break;
      const h = H(x + sx * t, y + sy * t);
      if (h === -Infinity) break;
      const mm = (zr - h) / t;
      if (mm < m) { m = mm; if (m < -0.03) break; }
      t = t * 1.12 + d;
    }
    out[j * nx + i] = Math.min(1, Math.max(0, (m + 0.012) / 0.045));
  }
  return out;
}

// Far mountains: a range round the level, its edge meeting the level's,
// sloping on down past its foot into forested valleys, rising behind.
export function farTerrain(lvl, mat, sunMat) {
  const { nx, ny, d, hAt, zTop, zBot } = lvl;
  const L = (nx - 1) * d, W = (ny - 1) * d, cx = L / 2, cy = W / 2;
  const S = 9000, N = 180, step = S / N;
  const x0 = cx - S / 2, y0 = cy - S / 2;
  const tree = zBot - 40;
  const trend = x => x < 0 ? zTop - x * 0.45 : x > L ? Math.max(zBot - 900, zBot - (x - L) * 0.22) : zTop + (zBot - zTop) * x / L;
  const Zf = new Float32Array((N + 1) * (N + 1));
  for (let j = 0; j <= N; j++) for (let i = 0; i <= N; i++) {
    const x = x0 + i * step, y = y0 + j * step;
    const qx = Math.min(L, Math.max(0, x)), qy = Math.min(W, Math.max(0, y));
    const dd = Math.hypot(x - qx, y - qy);
    let z;
    if (dd < 1) z = Math.min(hAt(qx, qy), trend(x)) - 60;
    else {
      const side = Math.max(0, Math.abs(y - cy) - W / 2);
      const amp = 120 + 0.18 * dd;
      const mount = trend(x) + side * 0.32 + amp * (ridged(x / 1400, y / 1400) * 1.6 - 0.25) + (x < 0 ? 300 * ridged(x / 900 + 3, y / 900) : 0);
      const edge = hAt(qx, qy);
      z = edge - 3 + (mount - edge + 3) * Math.min(1, Math.max(0, (dd - 20) / 380)) ** 0.7;
    }
    Zf[j * (N + 1) + i] = z;
  }
  const Z = (i, j) => Zf[Math.max(0, Math.min(N, j)) * (N + 1) + Math.max(0, Math.min(N, i))];
  let zmax = -Infinity; for (const z of Zf) zmax = Math.max(zmax, z);
  const vis = bakeSunOffset(Z, N + 1, step, zmax);
  const pos = new Float32Array((N + 1) * (N + 1) * 3), col = new Float32Array(pos.length), aux = new Float32Array((N + 1) * (N + 1) * 4), uv = new Float32Array((N + 1) * (N + 1) * 2);
  const forest = [];
  for (let j = 0; j <= N; j++) for (let i = 0; i <= N; i++) {
    const k = j * (N + 1) + i, x = x0 + i * step, y = y0 + j * step, z = Z(i, j);
    pos[k * 3] = x; pos[k * 3 + 1] = y; pos[k * 3 + 2] = z;
    uv[k * 2] = x / 40; uv[k * 2 + 1] = y / 40;
    const sl = Math.atan(Math.hypot(Z(i + 1, j) - Z(i - 1, j), Z(i, j + 1) - Z(i, j - 1)) / (2 * step)) * 57.3;
    const rock = Math.min(1, Math.max(0, (sl - 34) / 10)) * (0.75 + 0.25 * noise2(x / 90, y / 90));
    const nf = noise2(x / 260, y / 260);
    const fo = Math.min(1, Math.max(0, (tree - z) / 120)) * Math.min(1, Math.max(0, nf * 1.6 - 0.2)) * (1 - rock);
    let r = 0.93, g = 0.95, b = 0.98;
    r += (0.16 - r) * rock; g += (0.14 - g) * rock; b += (0.12 - b) * rock;
    r += (0.035 - r) * fo * 0.8; g += (0.06 - g) * fo * 0.8; b += (0.055 - b) * fo * 0.8;
    col[k * 3] = r; col[k * 3 + 1] = g; col[k * 3 + 2] = b;
    aux[k * 4] = vis[k]; aux[k * 4 + 1] = rock; aux[k * 4 + 2] = 1; aux[k * 4 + 3] = 1;
    if (fo > 0.35 && Math.hypot(x - cx, y - cy) < 3200) forest.push([x, y, z, fo]);
  }
  const idx = new Uint32Array(N * N * 6); let q = 0;
  for (let j = 0; j < N; j++) for (let i = 0; i < N; i++) { const a = j * (N + 1) + i, b = a + 1, c = a + N + 1, e = c + 1; idx[q++] = a; idx[q++] = b; idx[q++] = e; idx[q++] = a; idx[q++] = e; idx[q++] = c; }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(pos, 3)); g.setAttribute('color', new THREE.BufferAttribute(col, 3));
  g.setAttribute('aux', new THREE.BufferAttribute(aux, 4)); g.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
  g.setIndex(new THREE.BufferAttribute(idx, 1)); g.computeVertexNormals();
  const group = new THREE.Group();
  const mesh = new THREE.Mesh(g, mat); mesh.receiveShadow = false; group.add(mesh);
  // Forest: instanced firs, dense near the level, thinning out.
  let s = 99; const rnd = () => (s = (s * 1103515245 + 12345) & 0x7fffffff) / 0x7fffffff;
  const pts = [];
  for (const [x, y, z, fo] of forest) {
    const n = Math.round(fo * 7);
    for (let t = 0; t < n && pts.length < 9000; t++) {
      const px = x + (rnd() - 0.5) * step, py = y + (rnd() - 0.5) * step;
      const fi = (px - x0) / step, fj = (py - y0) / step, ii = Math.floor(fi), jj = Math.floor(fj), u = fi - ii, v = fj - jj;
      const pz = (Z(ii, jj) * (1 - u) + Z(ii + 1, jj) * u) * (1 - v) + (Z(ii, jj + 1) * (1 - u) + Z(ii + 1, jj + 1) * u) * v;
      pts.push([px, py, pz, 14 + rnd() * 12]);
    }
  }
  if (pts.length) {
    const cone = new THREE.ConeGeometry(1, 1, 6); cone.rotateX(Math.PI / 2); cone.translate(0, 0, 0.5);
    const tm = new THREE.InstancedMesh(cone, sunMat, pts.length);
    const m4 = new THREE.Matrix4(), q4 = new THREE.Quaternion(), v3 = new THREE.Vector3(), s3 = new THREE.Vector3(), c3 = new THREE.Color();
    pts.forEach(([x, y, z, h], k) => {
      m4.compose(v3.set(x, y, z - 1), q4, s3.set(h * 0.27, h * 0.27, h)); tm.setMatrixAt(k, m4);
      c3.setRGB(0.10 + 0.05 * rnd(), 0.20 + 0.06 * rnd(), 0.15 + 0.04 * rnd()); tm.setColorAt(k, c3);
    });
    group.add(tm);
  }
  return group;
}

// The march for a grid whose origin is not 0 (the far terrain).
function bakeSunOffset(Z, n, d, zmax) { return bakeSun(Z, n, n, d, zmax); }

// The far horizon: a ring of hazy peaks beyond the range, following the camera.
export function horizonRing() {
  const rp = [], rc = [], ri = [];
  const ranges = [[7600, 1.0, [0.80, 0.86, 0.93]], [8400, 1.5, [0.74, 0.81, 0.90]]];
  let base = 0;
  for (const [r, amp, c] of ranges) {
    const segs = 220;
    for (let i = 0; i <= segs; i++) {
      const a = i / segs * Math.PI * 2;
      const hgt = amp * (250 + 420 * Math.pow(ridged(Math.cos(a) * 3 + r, Math.sin(a) * 3), 2) + 120 * Math.abs(Math.sin(a * 13.7)));
      rp.push(Math.cos(a) * r, Math.sin(a) * r, -1500, Math.cos(a) * r, Math.sin(a) * r, hgt - 300);
      rc.push(c[0] * 0.92, c[1] * 0.94, c[2] * 0.97, c[0], c[1], c[2]);
    }
    for (let i = 0; i < segs; i++) { const a = base + i * 2; ri.push(a, a + 2, a + 1, a + 1, a + 2, a + 3); }
    base += (segs + 1) * 2;
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(rp, 3)); g.setAttribute('color', new THREE.Float32BufferAttribute(rc, 3)); g.setIndex(ri);
  const m = new THREE.Mesh(g, new THREE.MeshBasicMaterial({ vertexColors: true, side: THREE.DoubleSide, fog: false, toneMapped: false }));
  m.renderOrder = -0.5; m.frustumCulled = false;
  return m;
}
