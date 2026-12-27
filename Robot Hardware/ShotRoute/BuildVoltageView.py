from pathlib import Path
import csv, json, re
from plotly.offline import get_plotlyjs

base=Path(__file__).parent
rows=[]
def add(name,b,x,y,h,v,r,a,d,t,e,lo):
    rows.append(dict(id=name,ball=b,**{k:round(float(n),3) for k,n in
        zip('x y heading v rpm actual hood turret encoder low'.split(),[x,y,h,v,r,a,d,t,e,lo])}))

for p in csv.DictReader((base/'Red-tested.csv').open(encoding='utf-8-sig')):
    add('Station '+p['station'],p['ball'],*[p[k] for k in
        'goal_x goal_y goal_deg volts_feed rpm rpm_feed hood turret turret_meas volts_min'.split()])

for folder in sorted(base.glob('Teleop-*')):
    for path in folder.glob('RR*TeleopTuned_RED*.log'):
        session=folder.name.split('-')[-1]
        events={}
        for line in path.read_text(errors='replace').splitlines():
            m=re.match(r'\d+ HIVE (\d+) (FEED|END) (.*)',line)
            if m: events.setdefault(m[1],{}).setdefault(m[2],dict(re.findall(r'(\w+)=(\S+)',m[3])))
        for i,ev in events.items():
            if not {'FEED','END'}<=ev.keys():continue
            f=ev['FEED']
            for j,b in enumerate(['POLLEN','NECTAR']):
                actual=float(f['measuredRPM'].split('/')[j])
                shot=f[b[0]]
                if shot=='-' or actual<1000:continue
                add(session[-6:]+' / '+i,b,*f['pose'].split('/'),f['volts'],shot.split('/')[0],actual,
                    shot.split('/')[1],f['turretCmd'],f['encoder'],ev['END']['volts_min'])
assert all(abs(p['actual'])<7000 and 0<p['v']<20 for p in rows)
with (base/'Voltage-feeds.csv').open('w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
html=(base/'Voltage.template.html').read_text(encoding='utf8')
(base/'Shooter-voltage.html').write_text(html.replace('/*LIB*/',get_plotlyjs()).replace('/*DATA*/',json.dumps(rows,allow_nan=False)),encoding='utf8')
print(len(rows),'feeds',rows[-1])
