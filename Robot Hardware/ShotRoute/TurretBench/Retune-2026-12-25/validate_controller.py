import csv,json,math,statistics,sys
from pathlib import Path
file=Path(sys.argv[1]);plan=Path(sys.argv[2]);tolerance=float(sys.argv[3])
rows=list(csv.DictReader(file.open()))
expected=[x.split(',') for x in plan.read_text().splitlines() if x and not x.startswith(('mode,','goal,','trim,','load,','gains,','start,'))]
assert {int(x['step']) for x in rows if int(x['step'])>0}==set(range(1,len(expected)+1)), 'partial target list'
assert all(abs((float(x['servo'])-.39335)*840)<=105.000001 for x in rows), 'servo travel'
summary=[]
for i,entry in enumerate(expected,1):
 r=[x for x in rows if int(x['step'])==i];last=max(int(x['step_ms']) for x in r);goal=float(entry[0])
 assert last>=int(entry[2])-150, 'partial hold'
 assert all(math.isfinite(float(x['encoder_deg'])) and abs(float(x['encoder_deg']))<=105 for x in r), 'encoder travel'
 assert all(float(x['goal_deg'])==goal for x in r), 'goal mismatch'
 tail=[float(x['encoder_deg']) for x in r if int(x['step_ms'])>=last-500]
 ready=[x for x in r if x['ready']=='true']
 assert not any(x['preparing']=='true' for x in ready), 'ready during preparation'
 assert all(abs(float(x['encoder_deg'])-goal)<=tolerance for x in ready), 'ready outside acceptance'
 first=int(ready[0]['step_ms']) if ready else None
 future=[float(x['encoder_deg']) for x in r if first is not None and int(x['step_ms'])>=first]
 summary.append(dict(step=i,goal=goal,final=statistics.median(tail),error=statistics.median(tail)-goal,tail_spread=max(tail)-min(tail),first_ready_ms=first,future_peak_error=max(abs(v-goal) for v in future) if future else None,movement_after_ready=max(abs(v-float(ready[0]['encoder_deg'])) for v in future) if future else None,volts_min=min(float(x['volts']) for x in r)))
e=[abs(x['error']) for x in summary];ready=[x['first_ready_ms'] for x in summary if x['first_ready_ms'] is not None]
result=dict(file=file.name,n=len(e),mae=statistics.mean(e),rmse=math.sqrt(statistics.mean(x*x for x in e)),peak=max(e),within_tolerance=sum(x<=tolerance for x in e),ready=len(ready),ready_median_ms=statistics.median(ready) if ready else None,ready_max_ms=max(ready) if ready else None,late_excursions=[x['step'] for x in summary if x['future_peak_error'] is not None and x['future_peak_error']>tolerance],encoder_min=min(float(x['encoder_deg']) for x in rows if math.isfinite(float(x['encoder_deg']))),encoder_max=max(float(x['encoder_deg']) for x in rows if math.isfinite(float(x['encoder_deg']))),volts_min=min(float(x['volts']) for x in rows))
print(json.dumps(result,indent=2))
for x in summary:
 if abs(x['error'])>tolerance or x['first_ready_ms'] is None or (x['future_peak_error'] is not None and x['future_peak_error']>tolerance):print('CHECK',x)
file.with_suffix('.validation.json').write_text(json.dumps(dict(summary=result,targets=summary),indent=2))
