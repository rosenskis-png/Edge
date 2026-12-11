#!/bin/sh
# Builds the ski-first game (decision 0018) into clients/ski/dist: the page,
# its worker, three.js (pinned, fetched with npm once) and the core as
# WebAssembly. Serve dist with any static server, e.g.
#   python3 -m http.server -d clients/ski/dist
set -e
cd "$(dirname "$0")/../.."
THREE=0.170.0
cargo build -q --release -p edge-wasm --target wasm32-unknown-unknown
D=clients/ski/dist
mkdir -p $D
cp clients/ski/index.html clients/ski/worker.js clients/ski/manifest.webmanifest clients/ski/icon-180.png clients/ski/icon-512.png $D/
cp target/wasm32-unknown-unknown/release/edge_wasm.wasm $D/
if [ ! -f $D/three.module.min.js ]; then
  tmp=$(mktemp -d)
  (cd "$tmp" && npm pack -q "three@$THREE" >/dev/null && tar xzf "three-$THREE.tgz")
  cp "$tmp/package/build/three.module.min.js" $D/
  rm -rf "$tmp"
fi
stamp=$(cd $D && cat index.html worker.js edge_wasm.wasm manifest.webmanifest | sha256sum | cut -c1-12)
sed "s/__STAMP__/$stamp/" clients/ski/sw.js > $D/sw.js
ls -l $D
