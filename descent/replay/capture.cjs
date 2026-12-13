// Run from repo root after the release WASM build. Writes newline-delimited poses.
const fs = require('node:fs');
const wasm = fs.readFileSync('target/wasm32-unknown-unknown/release/edge_descent.wasm');
const w = new WebAssembly.Instance(new WebAssembly.Module(wasm)).exports;
function step(n, edge, pivot) {
  const p = w.advance(n, edge, pivot, 0, 1);
  if (!p) throw Error("Simulation failed");
  const a = Array.from(new Float64Array(w.memory.buffer, p, 97));
  if (a[27] || !a.every(Number.isFinite)) throw Error("Invalid pose");
  console.log(JSON.stringify(a.map(x=>+x.toFixed(7))));
  return a;
}
let a = step(0,0,0);
while (a[0]<8) {
  // Initiate turns before crossing the gate. Finish with a braking skid.
  const x=a[11];
  let edge=x<7?0:x<18?1:x<43?-1:1;
  if(a[0]>=5.9) edge=a[0]<6.6?0:-.68;
  a=step(6,edge,a[0]>=5.9?-1:0);
  if (a[8]<1) break;
}
