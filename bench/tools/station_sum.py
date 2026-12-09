#!/usr/bin/env python3
"""Sum perfsuite's per-station means (STATIONLOG=1) into where along the ski
the sideways and vertical snow forces act.

    STATIONLOG=1 bench/perf.sh <scenario> | python3 bench/tools/station_sum.py <label>

Rows: s (along-ski position from the carriage, m), load, F_left, F_z, sinkage.
"""
import sys

rows, tail = [], ''
for l in sys.stdin:
    p = l.split()
    if len(p) == 5 and p[0][0] in '+-':
        rows.append([float(x) for x in p])
    elif l.startswith('carve'):
        tail = l[56:].strip()
L = sum(r[2] for r in rows)
Z = sum(r[3] for r in rows)
print(sys.argv[1] if len(sys.argv) > 1 else '', tail)
print('  total F_left %.0f F_z %.0f ratio %.2f' % (L, Z, L / Z))
for a, b in [(-1, -0.4), (-0.4, 0), (0, 0.4), (0.4, 1)]:
    rr = [r for r in rows if a <= r[0] < b]
    l = sum(r[2] for r in rr)
    z = sum(r[3] for r in rr)
    print('  s[%+.1f,%+.1f) F_left %6.0f F_z %6.0f ratio %.2f' % (a, b, l, z, l / z if z else 0))
print('  lateral centroid s=%.3f, vertical centroid s=%.3f' % (sum(r[0] * r[2] for r in rows) / L, sum(r[0] * r[3] for r in rows) / Z))
