#!/usr/bin/env python3
"""Real-time factor on the target desktop, estimated from a perfsuite run on
this 4-core VM (docs/HANDOFF.md, "Cost").

Run the suite with pool statistics, two skis:
    POOLSTAT=1 PAIR=0.25 bench/perf.sh > run.txt
    python3 bench/tools/desktop_rt.py run.txt [rows]

Target: a ~$3k desktop, 16 cores, single-thread speed 1.7x this VM's.
Two estimates per scenario, as wall time per simulated time (1.0 = real time):
  model: (serial + in_pool/3.4) / 1.7 / h        (4 -> 16 threads at 85 %)
  sim:   (serial + sim16/0.85 + (in_pool - sim4)) / 1.7 / h
         (the pool's tasks as timed, longest first on 16 threads; the
         4-thread job overhead kept). `sim` is the number quoted in the docs.
  ser:   the serial part alone; RT_vm: measured on this VM.
"""
import re
import sys


def load(f):
    lines = open(f).read().splitlines()
    h, rows = {}, {}
    for l in lines:
        m = re.match(r'^(\S.*?)\s{2,}(\d\.\d+)\s', l)
        if m and not l.startswith(('POOL', 'PHASES', 'COUNTS', 'SERIAL')):
            h[m.group(1).strip()] = float(m.group(2))
    for l in lines:
        m = re.match(r'POOL (.*): wall ([\d.]+), in pool ([\d.]+), serial ([\d.]+), task sum ([\d.]+), jobs ([\d.]+), sim4 ([\d.]+), sim16 ([\d.]+)', l)
        if m:
            n = m.group(1)
            w, ip, se, ts, jb, s4, s16 = map(float, m.group(2, 3, 4, 5, 6, 7, 8))
            hh = h[n]
            rows[n] = ((se + ip / 3.4) / 1.7 / hh, (se + s16 / 0.85 + (ip - s4)) / 1.7 / hh, se / 1.7 / hh, w / hh)
    return rows


r = load(sys.argv[1])
print("%-40s %6s %6s %5s %6s" % ("scenario", "model", "sim", "ser", "RT_vm"))
for n in sorted(r, key=lambda n: -r[n][1])[:int(sys.argv[2]) if len(sys.argv) > 2 else 15]:
    print("%-40s %6.2f %6.2f %5.2f %6.2f" % ((n,) + r[n]))
for k, name in [(0, 'model'), (1, 'sim')]:
    v = [x[k] for x in r.values()]
    print("%s: above 1: %d of %d, worst %.2f, mean %.2f" % (name, sum(x > 1 for x in v), len(v), max(v), sum(v) / len(v)))
