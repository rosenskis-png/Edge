#!/usr/bin/env python3
"""Packs clients/play/dist into one self-contained file, edge-offline.html,
that plays from disk with no server and no network (open it in a desktop
browser). The modules go in an import map as data: URLs, the worker in a
blob, the WebAssembly as base64. Run build.sh first."""
import base64, os, sys

d = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'dist')
read = lambda n: open(os.path.join(d, n), 'rb').read()
b64 = lambda b: base64.b64encode(b).decode('ascii')
mods = {'three': read('three.module.min.js')}
for n in ('scenery', 'venue', 'ragdoll'):
    mods[n] = read(n + '.js').replace(b"'./three.module.min.js'", b"'three'")
imap = '{"imports":{' + ','.join(f'"{k}":"data:text/javascript;base64,{b64(v)}"' for k, v in mods.items()) + '}}'
html = read('index.html').decode('utf-8')
subs = [
    ("@import url('https://fonts.googleapis.com/css2?family=Inter+Tight:wght@500;700&display=swap');", ''),
    ("from './three.module.min.js'", "from 'three'"),
    ("from './scenery.js'", "from 'scenery'"),
    ("from './venue.js'", "from 'venue'"),
    ("from './ragdoll.js'", "from 'ragdoll'"),
    ("new Worker('worker.js')", "new Worker(URL.createObjectURL(new Blob([B64('" + b64(read('worker.js')) + "')], { type: 'text/javascript' })))"),
    ("const r = await fetch('edge_wasm.wasm');", "const r = new Response(B64(WASM_B64));"),
    ('<script type="module">', '<script type="importmap">' + imap + '</script>\n<script>const WASM_B64 = "' + b64(read('edge_wasm.wasm')) + '";\nconst B64 = s => Uint8Array.from(atob(s), c => c.charCodeAt(0));</script>\n<script type="module">'),
]
for a, b in subs:
    if html.count(a) != 1:
        sys.exit(f'offline.py: expected one {a!r} in index.html, found {html.count(a)}')
    html = html.replace(a, b)
out = os.path.join(d, 'edge-offline.html')
open(out, 'w', encoding='utf-8').write(html)
print(f'{out}: {len(html) / 1e6:.1f} MB')
