"""Offline RED practice dashboard. Re-run without arguments to rebuild from the local archive."""
import argparse
import csv
import io
import json
import math
from pathlib import Path
import re
import subprocess
from plotly.offline import get_plotlyjs

ROOT = Path(__file__).resolve().parent
HUB = '/sdcard/FIRST/AdaptivePractice'
LANES = ('POLLEN','NECTAR')
OUTCOMES = {'HIT','SHORT','LONG','LEFT','RIGHT','BOUNCE','UNKNOWN','FAILED'}
FILES = re.compile(r'(?:metadata|model-start|model-end)\.json|(?:balls|events|inventory|intake|exit_evidence|learning|volleys|telemetry-\d+)\.csv')
SESSION = re.compile(r'Session-\d+')

def pull(a):
    def run(*args):
        return subprocess.run([a.adb, '-s', a.serial, *args],check=True,
                              stdout=subprocess.PIPE, text=True).stdout
    found=sorted((s.strip() for s in run('shell','ls',HUB).splitlines()
                  if SESSION.fullmatch(s.strip())), key=lambda s:int(s.split('-')[1]))
    if not found: raise SystemExit('No adaptive sessions found on this Hub.')
    if a.session and a.session not in found: raise SystemExit('Requested session is unavailable.')
    for session in found if a.all else [a.session or found[-1]]:
        path=ROOT/'AdaptivePractice'/session
        path.mkdir(parents=True,exist_ok=True)
        print('Importing',session,flush=True)
        names=[s.strip() for s in run('shell','ls',f'{HUB}/{session}').splitlines()
               if FILES.fullmatch(s.strip())]
        if 'metadata.json' not in names: raise SystemExit('Session not yet initialized. Retry shortly.')
        # Capture the saved review cutoff before any of the append-only files.
        for name in sorted(names,key=lambda name:name!='metadata.json'):
            temp=path/(name+'.partial')
            run('pull',f'{HUB}/{session}/{name}',str(temp))
            # Never replace an earlier complete archive with a shorter partial copy.
            destination=path/name
            if name.endswith('.csv') and destination.exists() and temp.stat().st_size<destination.stat().st_size:
                raise SystemExit('Remote CSV shrank. Check '+str(temp))
            if name.endswith('.json'): json.loads(temp.read_text(encoding='utf-8-sig'))
            temp.replace(destination)

def rows(path):
    if not path.exists(): return []
    raw=path.read_bytes()
    if raw and not raw.endswith(b'\n'):
        # A periodic writer may be partway through one row during a live pull.
        raw=raw[:raw.rfind(b'\n')+1]
        print('Ignoring incomplete trailing row in',path.name)
    return list(csv.DictReader(io.StringIO(raw.decode('utf-8-sig'))))

def value(s):
    try: n=float(s)
    except (TypeError,ValueError): return None
    return round(n,4) if math.isfinite(n) else None

def summarize(folder,export):
    meta=json.loads((folder/'metadata.json').read_text(encoding='utf-8-sig'))
    if meta['schema']!=1 or not SESSION.fullmatch(meta['id']): raise ValueError('Unknown session metadata')
    session=meta['id']
    # Optional local review annotation. Keep original coordinates and every
    # command intact. Only translate positions when the start headings agree.
    note=folder/'start-correction.json'
    corrected=note.exists()
    dx=dy=0
    if corrected:
        fix=json.loads(note.read_text(encoding='utf8'))
        x,y,h=fix['logged_start']
        px,py,ph=fix['physical_start']
        if fix['session']!=session or h!=ph or not all(math.isfinite(z) for z in (x,y,h,px,py)):
            raise ValueError('Check start pose correction for '+session)
        dx,dy=px-x,py-y
    model={}
    for which in ('end','start'):
        path=folder/('model-'+which+'.json')
        if path.exists():
            model=json.loads(path.read_text(encoding='utf-8-sig'))
            if model.get('schema')!=1 or 'nodes' not in model:raise ValueError('Unrecognized model '+str(path))
            break
    key=lambda r:(int(r['attempt']),r['lane'])
    plans={key(r):r for r in rows(folder/'volleys.csv')}
    updates={key(r):r for r in rows(folder/'learning.csv')}
    grouped={}
    for r in rows(folder/'balls.csv'):
        if r['lane'] not in LANES or r['outcome'] not in OUTCOMES: raise ValueError('Invalid ball record')
        grouped.setdefault(key(r),{})[int(r['ordinal'])]=r
    confirmed=[]
    for k,plan in sorted(plans.items()):
        if plan['status']!='CONFIRMED' or k[0]>int(meta.get('savedAttempt',0)): continue
        records=sorted(grouped.get(k,{}).items())
        # A partially copied result never contributes a guessed miss.
        if len(records)!=int(plan['initial']):
            print('Incomplete review, pull again',session,k)
            continue
        learning=updates.get(k,{})
        hit=0
        for ordinal,r in records:
            if r['outcome']=='HIT':hit+=1
            entry=dict(session=session,**r,logged_x_in=r['x_in'],logged_y_in=r['y_in'],
                       start_corrected=corrected,learning_applied=learning.get('applied')=='true')
            if corrected:
                entry.update(x_in=float(r['x_in'])+dx,y_in=float(r['y_in'])+dy)
            export.append(entry)
        if hit!=int(plan['scored']): raise ValueError(f'Inconsistent results {session} {k}')
        item={n:value(plan.get(n)) for n in ('x_in','y_in','heading_deg','revision','volts_first_feed','volts_min','sag_v')}
        if corrected:
            item.update(x_in=value(float(plan['x_in'])+dx),y_in=value(float(plan['y_in'])+dy),startCorrected=True)
        item.update(attempt=k[0],lane=k[1],mode=meta['mode'],session=session,
                    confidence=value(learning.get('confidence')),applied=learning.get('applied')=='true',balls=[])
        for ordinal,r in records:
            b={n:value(r.get(n)) for n in ('volts_feed','rpm_before','target_rpm','rpm_min','base_rpm',
                  'hood_deg','base_hood','turret_deg','base_turret','recovery_ms','gap_ms')}
            b.update(outcome=r['outcome'],ordinal=ordinal,reliable=r['timing_reliable'].lower() in ('1','true'))
            item['balls'].append(b)
        confirmed.append(item)
    print(session, len(confirmed),'confirmed lane reviews,',len(plans)-len(confirmed),'pending or incomplete')
    for lane in LANES:
        outcomes=[b['outcome'] for a in confirmed if a['lane']==lane for b in a['balls']]
        if outcomes:
            launched=len(outcomes)-outcomes.count('FAILED')
            print(' ',lane,'launched',launched,'scored',outcomes.count('HIT'),'unknown',outcomes.count('UNKNOWN'),
                  'failed',outcomes.count('FAILED'))
    return dict(id=session,mode=meta['mode'],rows=confirmed,pending=len(plans)-len(confirmed),
                revision=model.get('revision'),nodes=model.get('nodes',[]),speed=model.get('speed',[]),
                snapshot=which if model else None)

def build(output,folders):
    data=[];export=[]
    for folder in folders:
        if not (folder/'metadata.json').exists(): continue
        data.append(summarize(folder,export))
    grid={lane:[] for lane in LANES}
    for r in rows(ROOT/'Red-gradient.csv'):
        if r['source']=='invalid' or float(r['heading_deg'])!=90: continue
        grid[r['ball']].append([float(r[k]) for k in ('x_in','y_in','rpm','hood_deg','turret_cw_deg')])
    payload=json.dumps(dict(sessions=data,grid=grid),separators=(',',':'),allow_nan=False).replace('<','\\u003c')
    page=(ROOT/'AdaptivePractice.template.html').read_text(encoding='utf8').replace('/*LIB*/',get_plotlyjs()).replace('/*DATA*/',payload)
    output.mkdir(parents=True,exist_ok=True)
    if export:
        with (output/'Adaptive-confirmed.csv').open('w',newline='',encoding='utf8') as f:
            w=csv.DictWriter(f,fieldnames=list(export[0]));w.writeheader();w.writerows(export)
    temp=output/'AdaptivePractice.html.partial'
    temp.write_text(page,encoding='utf8')
    temp.replace(output/'AdaptivePractice.html')
    print('Dashboard',output/'AdaptivePractice.html')

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--adb');p.add_argument('--serial');p.add_argument('--local',type=Path)
    p.add_argument('--session');p.add_argument('--all',action='store_true')
    args=p.parse_args()
    if args.adb: pull(args)
    if args.local: build(args.local,[args.local])
    else: build(ROOT,sorted((ROOT/'AdaptivePractice').glob('Session-*')))
