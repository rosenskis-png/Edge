#!/bin/sh
# Builds the dev-playable prototype (decision 0013) into clients/play/dist:
# the page, its worker, three.js (pinned, fetched with npm once) and the
# core as WebAssembly. Serve dist with any static server, e.g.
#   python3 -m http.server -d clients/play/dist
set -e
cd "$(dirname "$0")/../.."
THREE=0.170.0
cargo build -q --release -p edge-wasm --target wasm32-unknown-unknown
mkdir -p clients/play/dist
cp clients/play/index.html clients/play/worker.js clients/play/scenery.js clients/play/venue.js clients/play/ragdoll.js clients/play/dist/
cp target/wasm32-unknown-unknown/release/edge_wasm.wasm clients/play/dist/
cp clients/play/manifest.webmanifest clients/play/icon-180.png clients/play/icon-512.png clients/play/dist/
if [ ! -f clients/play/dist/three.module.min.js ]; then
  tmp=$(mktemp -d)
  (cd "$tmp" && npm pack -q "three@$THREE" >/dev/null && tar xzf "three-$THREE.tgz")
  cp "$tmp/package/build/three.module.min.js" clients/play/dist/
  rm -rf "$tmp"
fi
# The offline cache's stamp: a hash of what it serves.
stamp=$(cd clients/play/dist && cat index.html worker.js scenery.js venue.js ragdoll.js edge_wasm.wasm manifest.webmanifest | sha256sum | cut -c1-12)
sed "s/__STAMP__/$stamp/" clients/play/sw.js > clients/play/dist/sw.js
ls -l clients/play/dist
