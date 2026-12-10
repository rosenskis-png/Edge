#!/bin/sh
# Records every scenario of the perf suite and the free-running set
# (perfsuite SET=all RECORD) and builds the replay viewer into
# target/viewer: index.html plus data/index.json and per scenario a .bin
# (f32 frames, then the terrain; layout in perfsuite's `record`) and the
# .txt the page loads (base64 of the .bin's gzip).
# Watch it with any static server:
#   python3 -m http.server -d target/viewer 8000
# Args are perfsuite filters (all scenarios when none). T (s, default 3)
# is the driven scenarios' run time; free ones run their own.
# Takes ~15 min on the 4-core VM.
set -e
cd "$(dirname "$0")/.."
cargo build -q --release --examples
mkdir -p target/viewer/data
cp bench/viewer/index.html target/viewer/
note="$(git rev-parse --short HEAD) $(git log -1 --format=%cs)"
SET=all T="${T:-3}" RECORD=target/viewer/data RECORD_NOTE="$note" target/release/examples/perfsuite "$@"
# The page loads each recording as base64 of its gzip (.txt: a type any
# static host, and the artifact server, will serve).
for f in target/viewer/data/*.bin; do
  if [ ! -f "${f%.bin}.txt" ] || [ "$f" -nt "${f%.bin}.txt" ]; then gzip -9 -c "$f" | base64 -w0 > "${f%.bin}.txt"; fi
done
du -sh target/viewer
