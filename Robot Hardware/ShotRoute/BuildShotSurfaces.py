"""Rebuild offline surfaces from the archived RED first-feed logs and driver reports."""
import csv,json,runpy
from pathlib import Path
import numpy as np
from plotly.offline import get_plotlyjs

root=Path(__file__).resolve().parent
runpy.run_path(str(root/'BuildVoltageView.py'))
def read(file):
    with (root/file).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def save(file,columns,rows):
    with (root/file).open('w',newline='') as f:
        w=csv.writer(f);w.writerow(columns);w.writerows(rows)
feeds=read('Voltage-feeds.csv')
labels=read('Surface-outcomes.csv')
used=set()
validation=[]
out={}
width=9.
def transform(x,y,h):
    a=np.radians(90-h);c,s=np.cos(a),np.sin(a)
    return [59.242+c*(x-59.242)-s*(y-56.223),56.223+s*(x-59.242)+c*(y-56.223)]
def group(rows,id,kind,result,delta):
    m=np.array([[float(r[k]) for k in ('x','y','heading','rpm','hood','turret','v')] for r in rows])
    if np.any(np.ptp(m[:,:3],axis=0)>1):raise ValueError('Split distinct poses '+id)
    x,y,h,r,d,t,v=m.mean(axis=0)
    return dict(id=id,kind=kind,result=result,count=len(rows),pose=[x,y,h],xy=transform(x,y,h),
                z=[r,d,t],volts=v,delta=delta)
def kernel(a,b):
    return np.exp(-np.sum((a[:,None]-b[None,:])**2,axis=2)/(2*width**2))
def bearing(xy,lat):
    return np.degrees(np.arctan2(59.242-xy[:,0]+lat,56.223-xy[:,1]-105/25.4))
def train(points,lat):
    xy=np.array([p['xy'] for p in points])
    z=np.array([p['z'] for p in points])
    z[:,0]+=[p['delta'] for p in points]
    z[:,2]-=bearing(xy,lat)
    # Exact calibration knots, softer session-level observations, weak trial suggestions.
    noise=np.array([{'station':0.,'good':.12,'trial':.75}[p['kind']] for p in points])
    K=kernel(xy,xy)+np.diag(noise)
    n=len(K)
    A=np.block([[K,np.ones((n,1))],[np.ones((1,n)),np.zeros((1,1))]])
    weights=np.linalg.solve(A,np.vstack([z,np.zeros(3)]))
    def predict(q):
        answer=kernel(q,xy)@weights[:-1]+weights[-1]
        answer[:,2]+=bearing(q,lat)
        return answer
    return weights,predict
for ball in ['POLLEN','NECTAR']:
    lat=(-1 if ball=='POLLEN' else 1)*100/25.4
    records={p['id']:p for p in feeds if p['ball']==ball}
    assert len(records)==sum(p['ball']==ball for p in feeds)
    stations=[group([p],i,'station','Saved calibration',0.) for i,p in records.items() if i.startswith('Station')]
    assert len(stations)==7
    extra=[]
    for a in labels:
        if a['ball']!=ball:continue
        ids=[a['session']+' / '+i for i in a['attempts'].split()]
        for i in ids:
            assert (ball,i) not in used
            used.add((ball,i))
        delta=a['rpm_trial_delta']
        kind='unrated' if not delta else 'trial' if float(delta) else 'good'
        extra.append(group([records[i] for i in ids],a['session']+' #'+a['attempts'],kind,a['result'],float(delta or 0)))
    models={}
    for name,kinds in [('Original',[]),('Reported',['good']),('Trial',['good','trial'])]:
        pts=stations+[p for p in extra if p['kind'] in kinds]
        weights,predict=train(pts,lat)
        assert np.max(np.abs(predict(np.array([p['xy'] for p in stations]))-np.array([p['z'] for p in stations])))<1e-6
        errors=[]
        for i,p in enumerate(stations):
            _,test=train(pts[:i]+pts[i+1:],lat)
            predicted=test(np.array([p['xy']]))[0]
            e=predicted-p['z'];errors.append(e)
            validation.append([ball,name,p['id'],*predicted.round(4),*e.round(4)])
        mae=np.abs(errors).mean(axis=0)
        print(ball,name,mae.round(2))
        models[name]=dict(weights=weights.tolist(),ids=[p['id'] for p in pts],mae=mae.tolist())
    out[ball]=dict(lat=lat,points=stations+extra,models=models)
pending=[p for p in feeds if not p['id'].startswith('Station') and (p['ball'],p['id']) not in used]
save('Surface-pending.csv',list(feeds[0]),[list(p.values()) for p in pending])
save('ShotSurface-errors.csv',['ball','fit','held_out','rpm','hood','turret','rpm_error','hood_error','turret_error'],validation)
payload=json.dumps(dict(width=width,balls=out),allow_nan=False)
(root/'ShotSurfaces.json').write_text(payload)
template=root/'ShotSurfaces.template.html'
if template.exists():
    (root/'ShotSurfaces.html').write_text(template.read_text(encoding='utf8').replace('/*PLOTLY*/',get_plotlyjs()).replace('/*MODEL*/',payload),encoding='utf8')
