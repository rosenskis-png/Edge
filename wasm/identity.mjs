// Wasm side of the native/WASM identity gate: loads the edge-wasm module
// and prints edge_identity(steps) as 16 hex digits.
// Usage: node wasm/identity.mjs <module.wasm> [steps]
import { readFileSync } from 'node:fs';

const [file, steps = '300'] = process.argv.slice(2);
const { instance } = await WebAssembly.instantiate(readFileSync(file), {});
const d = BigInt.asUintN(64, instance.exports[process.argv[4] === 'single' ? 'edge_single_identity' : 'edge_identity'](Number(steps)));
console.log(d.toString(16).padStart(16, '0'));
