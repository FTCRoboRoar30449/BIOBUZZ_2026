from pathlib import Path
import numpy as np,csv,json
d=Path(__file__).parent
def read(file):return list(csv.DictReader((d/file).open(encoding='utf-8-sig')))
data={}
with (d/'Surface-validation.csv').open('w',newline='') as f:
 w=csv.writer(f);w.writerow(['ball','station','model','predicted RPM','predicted hood','predicted turret','RPM error','hood error','turret error'])
 for b in ['POLLEN','NECTAR']:
  R=[a for a in read('Red-tested.csv') if a['ball']==b]
  H={a['station']:a for a in read('Red-holdout.csv') if a['ball']==b}
  def cols(rows,n):return np.array([[float(a[k]) for k in n.split()] for a in rows])
  S=cols(R,'station goal_x goal_y rpm hood turret')
  x,y=S[:,1:3].T;z=S[:,3:]
  g={(int(a['x_in']),int(a['y_in'])):a for a in read('Red-gradient.csv') if a['ball']==b}
  grid=cols([g[i,j] for j in range(19,25) for i in range(42,85)],'rpm hood_deg turret_cw_deg').reshape(6,43,3)
  assert np.max(abs(grid[y.astype(int)-19,x.astype(int)-42]-z))<.01
  u=(x-63)/21;v=(y-21.5)/2.5
  dx=59.242-x+(-1 if b=='POLLEN' else 1)*100/25.4;dy=56.223-y-105/25.4
  dist=np.hypot(dx,dy)
  angle=np.degrees(np.arctan2(dx,dy))
  models={}
  for name in ['Current','Plane','Curved','Range']:
   def fit(mask):
    X={'Plane':np.c_[u,v],'Curved':np.c_[u,v,u*u],'Range':dist[:,None]}[name]
    A=np.c_[np.ones(len(x)),X]
    offset=np.zeros_like(z)
    if name=='Range':offset[:,2]=angle
    return np.linalg.lstsq(A[mask],(z-offset)[mask],rcond=None)[0],A,offset
   if name=='Current':
    e=cols([H[a['station']] for a in R],'rpm_error hood_error_deg turret_error_deg')
    c=[]
   else:
    e=[]
    for i in range(len(x)):
     c,A,off=fit(np.arange(len(x))!=i)
     e.append(A[i]@c+off[i]-z[i])
    e=np.array(e);c=fit(slice(None))[0].round(9).tolist()
   mae=np.abs(e).mean(0)
   print(b,name,mae.round(2),np.argmax(abs(e),axis=0))
   for a,obs,err in zip(R,z,e):w.writerow([b,a['station'],name,*np.round(obs+err,4),*err.round(4)])
   models[name]=dict(c=c,mae=mae.round(3).tolist(),err=e.round(3).tolist())
  data[b]=dict(s=S.tolist(),grid=grid.tolist(),m=models)
(d/'Surface-fit.json').write_text(json.dumps(data,separators=(',',':')))
