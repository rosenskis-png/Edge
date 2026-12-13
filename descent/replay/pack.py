"""Assemble an offline camera study from the existing course renderer and recorded poses."""
from pathlib import Path
import json, sys

root = Path(__file__).resolve().parent
source = (root.parent/'web/index.html').read_text()
def block(start,end):
    a = source.index(start)
    return source[a:source.index(end,a)]
scene = block('const $=id', 'function skis(')
draw = block(" gl.uniform3f(uni('eye')", "let state='start'")
rows = [json.loads(line) for line in Path(sys.argv[1]).read_text().splitlines()]
assert len(rows)>2 and all(len(r)==97 and not r[27] for r in rows)
assert all(0<b[0]-a[0]<.009 for a,b in zip(rows,rows[1:]))
assert rows[-1][0]>=7.99
data = json.dumps(rows,separators=(',',':'),allow_nan=False)
page = (root/'player.html').read_text().replace('/*scene*/',scene).replace('/*draw*/',draw)
(root.parents[1]/'target/Edge-Replay.html').write_text(page.replace('/*poses*/',data))
