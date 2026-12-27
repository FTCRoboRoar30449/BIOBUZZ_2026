from pathlib import Path
import csv,json,statistics,sys,math
file=Path(sys.argv[1]);plan=Path(sys.argv[2]);tol=float(sys.argv[3])
r=list(csv.DictReader(file.open()));expected=[x.split(',') for x in plan.read_text().splitlines() if x and not x.startswith(('goal,','mode,','trim,','load,','gains,'))]
assert {int(x['step']) for x in r if int(x['step'])>0}==set(range(1,len(expected)+1)), 'partial list'
assert all(abs((float(x['servo'])-.39335)*840)<=105.000001 for x in r)
results=[]
for i,e in enumerate(expected,1):
 a=[x for x in r if x['step']==str(i)];goal=float(e[0]);last=int(a[-1]['step_ms']);assert last>=int(e[2])-150,'partial hold'
 assert all(math.isfinite(float(x['encoder_deg'])) and abs(float(x['encoder_deg']))<=105 for x in a)
 ac=[x for x in a if x.get('acquired')=='true'];first=int(ac[0]['step_ms']) if ac else None
 if ac:assert abs(float(ac[0]['encoder_deg'])-goal)<=1.500001,'acquired outside inner gate'
 after=[x for x in a if first is not None and int(x['step_ms'])>=first]
 tail=[float(x['encoder_deg']) for x in a if int(x['step_ms'])>=last-500]
 results.append(dict(step=i,goal=goal,last_ms=last,final_median=statistics.median(tail),final_error=statistics.median(tail)-goal,tail_spread=max(tail)-min(tail),acquired_ms=first,post_acquire_peak=max(abs(float(x['encoder_deg'])-goal) for x in after) if after else None,ready_duty=sum(x['ready']=='true' for x in after)/len(after) if after else None,p_rpm_min=min(float(x['p_rpm']) for x in a),p_amps_max=max(float(x['p_amps']) for x in a),volts_min=min(float(x['volts']) for x in a)))
summary=dict(file=file.name,n=len(results),acquired=sum(x['acquired_ms'] is not None for x in results),future_outside=[x['step'] for x in results if x['post_acquire_peak'] is not None and x['post_acquire_peak']>tol],unacquired=[x['step'] for x in results if x['acquired_ms'] is None],ready_median_ms=statistics.median(x['acquired_ms'] for x in results if x['acquired_ms'] is not None) if any(x['acquired_ms'] for x in results) else None)
print(json.dumps(summary,indent=2));print(json.dumps(results,indent=2))
file.with_suffix('.validation.json').write_text(json.dumps(dict(summary=summary,targets=results),indent=2))
