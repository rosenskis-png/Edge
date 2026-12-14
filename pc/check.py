"""Offline-compatible after Cargo has fetched the locked dependencies."""
import csv, os, platform, subprocess, sys, time, statistics
from pathlib import Path
root = Path(__file__).resolve().parents[1]
os.chdir(root)
target=root/'target'
target.mkdir(exist_ok=True)
report=target/'Edge-report.txt'
env={k:v for k,v in os.environ.items() if not k.startswith(('EDGE_','IMPACT_')) and k not in ('FLIGHT','SET','RUSTFLAGS','CARGO_BUILD_TARGET')}
env.update(CARGO_TARGET_DIR=str(target),EDGE_THREADS='1')
def note(msg):
    print(msg,flush=True)
    with report.open('a',encoding='utf8') as f: print(msg,file=f)
def run(*cmd,extra=None):
    print('Running',*cmd,flush=True)
    return subprocess.run(cmd,check=True,env={**env,**(extra or {})},stdout=subprocess.PIPE,text=True,encoding='utf8',errors='replace').stdout
def verify(ok,why):
    if not ok: raise ValueError(why)
def check():
    report.write_text('',encoding='utf8')
    note(f'{platform.system()} {platform.release()} {platform.machine()} | {os.cpu_count()} logical CPUs | Python {platform.python_version()}')
    for cmd in [('git','rev-parse','--short','HEAD'),('rustc','--version'),('cargo','--version')]:
        note(run(*cmd).strip())
    branch=run('git','branch','--show-current').strip()
    verify(branch.startswith('codex/'),'Open the experimental checkout')
    note('Tracked edits present: '+str(bool(run('git','status','--porcelain','-uno').strip())))
    for args in [('--workspace','--lib','--tests'),('-p','edge-bench','--example','perfsuite')]:
        out=run('cargo','test','--locked','--release',*args)
        note('Tests passed: '+str(sum(int(l.split()[3]) for l in out.splitlines() if l.startswith('test result: ok.'))))
    run('cargo','build','--locked','--release','-p','edge-bench','--example','golden','--example','perfsuite')
    exe=lambda name: str(target/'release'/'examples'/(name+('.exe' if os.name=='nt' else '')))
    for workers in ('1','4'):
        data=run(exe('golden'),extra={'EDGE_THREADS':workers})
        verify(data.splitlines()==Path('bench/golden.txt').read_text().splitlines(),'Golden mismatch at '+workers+' threads. Keep original fixtures.')
        note(f'Golden matches at {workers} thread(s)')
    for ex in ['line','preview']:
        out=run('cargo','run','--locked','--release','-p','edge-descent','--example',ex)
        if ex=='preview': (target/'motion.csv').write_text(out,encoding='utf8')
        note(ex+' passed')
    if '--flight' in sys.argv:
        trace=target/'roller.csv'
        run(exe('perfsuite'),'=skier roller400 straight e0 v20 stuben',extra=dict(EDGE_THREADS='4',SET='skier',FLIGHT='1',IMPACT_CSV=str(trace),IMPACT_STEPS='470'))
        with trace.open() as f: rows=list(csv.DictReader(f))
        expected=Path('pc/roller.hashes').read_text().splitlines()
        verify(len(rows)==470 and [r['hash'] for r in rows]==expected,'Roller state mismatch')
        with Path(str(trace)+'.air').open() as f: air=list(csv.DictReader(f))
        for ski in ('0','1'):
            a=[int(r['air_steps']) for r in air if r['ski']==ski]
            verify(len(a)==470 and a[87:421]==[*range(1,334),0],'Unexpected flight window')
        times=sorted(1000*float(r['seconds']) for r in rows)
        note(f'470 state hashes match. Both skis reload at 421. Traced ms/step median {statistics.median(times):.3f}, p95 {times[446]:.3f}')
    note('PASS '+('including roller' if '--flight' in sys.argv else 'standard checks'))
if __name__=='__main__':
    try: check()
    except (OSError,ValueError,subprocess.CalledProcessError) as e:
        if isinstance(e,subprocess.CalledProcessError): print((e.stdout or '')[-2000:])
        note('STOP '+type(e).__name__+' | Review terminal output')
        sys.exit(str(e))
