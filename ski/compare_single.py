"""Run from repository root. Use --time separately for uncontended timing."""
import csv
import os
from pathlib import Path
from statistics import mean, pstdev, median
from math import radians, hypot
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

out = Path('target/single-v2')
binary = 'target/release/examples/single'
cases = {}


def case(name, script, yaw='servo', flags='', speed=8, slope=6, mode='direct'):
    cases[name] = [mode, script, str(speed), str(slope), yaw, flags]


for flag in ['', 'tight', 'fine', 'fine,tight']:
    suffix = flag.replace(',', '_')
    case('linked'+suffix, 'linked', flags=flag)
    case('turns'+suffix, 'turns', flags=flag)
    case('stop'+suffix, 'pivot', flags='nospring,'+flag)
for mode in ['direct','pads']:
    case(mode+'release','release',mode=mode)
    case(mode+'instant','release',flags='instant',mode=mode)
    case(mode+'coldinstant','release',flags='instant,cold',mode=mode)
    case(mode+'cold','release',flags='cold',mode=mode)
case('pads','linked',mode='pads')
case('free','turns','free')
case('rigidstop','pivot',flags='nospring,rigid')
for yaw in ['effort','servo']:
    for script in ['pivot','rotate']:
        case(yaw+script,script,yaw)
        case(yaw+script+'loose',script,yaw,'nospring')
for speed in [5,6,7,8]:
    case(f'carve{speed}_6','carve',speed=speed)
for speed in [12,20]:
    for slope in [15,30]:
        case(f'carve{speed}_{slope}','carve',speed=speed,slope=slope)
    case(f'traverse{speed}','carve',flags='traverse',speed=speed,slope=15)
    for flags in ['', 'pitch']:
        case(f'rollers{speed}'+flags,'rollers',speed=speed,flags=flags)
case('pair','linked',flags='pair')


def run(name):
    with (out/(name+'.csv')).open('w') as f:
        p = subprocess.run([binary]+cases[name], stdout=f, stderr=subprocess.PIPE, text=True,
                           env=dict(os.environ, EDGE_THREADS='1'))
    (out/(name+'.log')).write_text(p.stderr)
    print(name, p.stderr.strip(), flush=True)
    return p.returncode


def data(name, ski=0):
    with (out/(name+'.csv')).open() as f:
        return [{k:float(v) for k,v in r.items()} for r in csv.DictReader(f) if int(float(r['ski']))==ski]


def report():
    print('run t peak|Fx Fy Fz Mx My Mz| loadPeak CV zero_ms edgeRate slip1.1 slipEnd speedEnd sat% ang/lean/sat/roll yawAng/yawLean')
    for name in cases:
        for ski in range(2 if name=='pair' else 1):
            a=data(name,ski)
            if not a:
                print(name,'failed')
                continue
            def peak(k):
                return max(abs(r[k]) for r in a)
            loads=[r['load_N'] for r in a if cases[name][1]!='pivot' or r['t']>1.1]
            counts=[sum(r[k] and (i==0 or not a[i-1][k]) for i,r in enumerate(a))
                    for k in ['ang_fall','lean_fall','sat_fall','roll_fall']]
            for r in a:
                sign = -1 if r['edge_deg'] < -0.5 or (abs(r['edge_deg'])<=0.5 and r['yaw_proxy']<0) else 1
                r['yaw_ang'] = not -10 <= (r['edge_deg']-r['yaw_proxy'])*sign <= 40
                r['yaw_lean'] = abs(r['yaw_proxy'])>65
            counts += [sum(r[k] and (i==0 or not a[i-1][k]) for i,r in enumerate(a))
                       for k in ['yaw_ang','yaw_lean']]
            print(name+str(ski) if name=='pair' else name, a[-1]['t'],
                  *(round(peak(k),1) for k in ['fx','fy','fz','mx','my','mz']),
                  round(max(loads)),round(pstdev(loads)/mean(loads),3),2*loads.count(0),
                  round(peak('rate')),round(a[min(549,len(a)-1)]['slip_deg'],1),
                  round(a[-1]['slip_deg'],1),round(a[-1]['speed'],2),
                  round(100*mean(r['saturated'] for r in a),2),*map(int, counts))
    for name in cases:
        if cases[name][1]!='carve':
            continue
        a=[r for r in data(name) if r['t']>=1]
        heading=sum((q['course_deg']-p['course_deg']+180)%360-180 for p,q in zip(a,a[1:]))
        length=sum(hypot(q['x']-p['x'],q['y']-p['y']) for p,q in zip(a,a[1:]))
        print(name,'path,edge,slip,alpha min/median/max',*[round(i,2) for i in
              (length/radians(heading),median(r['edge_radius'] for r in a),mean(abs(r['slip_deg']) for r in a),
               *[f(r['alpha'] for r in a) for f in [min,median,max]])])
    for suf in ['', 'tight','fine','fine_tight']:
        ref=data('linked')
        a=data('linked'+suf)
        err=(sum((r['mx']-s['mx'])**2 for r,s in zip(a,ref))/sum(r['mx']**2 for r in ref))**0.5
        stop=data('stop'+suf)
        print(suf or 'base','Mx relative L2', round(err,4),'decel 1.1-2.5',round((stop[549]['speed']-stop[1249]['speed'])/1.4,4),
              'release slip',round(data('turns'+suf)[-1]['slip_deg'],3))


if __name__=='__main__':
    out.mkdir(exist_ok=True,parents=True)
    if '--report' in sys.argv:
        report()
    else:
        subprocess.run(['cargo','build','--release','-p','edge-ski','--example','single'],check=True)
        if '--time' in sys.argv:
            for name in ['linked','pair']*3:
                subprocess.run([binary]+cases[name],stdout=subprocess.DEVNULL,env=dict(os.environ,EDGE_THREADS='1'),check=True)
        else:
            with ThreadPoolExecutor(4) as pool:
                codes=list(pool.map(run,cases))
            report()
            sys.exit(any(codes))
