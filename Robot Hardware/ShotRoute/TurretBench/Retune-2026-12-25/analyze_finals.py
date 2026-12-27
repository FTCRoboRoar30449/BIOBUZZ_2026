from pathlib import Path
import csv,statistics,sys
for file in sys.argv[1:]:
 rows=[x for x in csv.DictReader(open(file)) if int(x['step'])%2==0]
 e=[abs(float(x['error'])) for x in rows]
 print(Path(file).name,'finals',len(e),'MAE',statistics.mean(e),'peak',max(e),'within1',sum(x<=1 for x in e),'within2',sum(x<=2 for x in e))
 for x in rows:print('goal',x['goal'],'pulse',x['pulse'],'median',x['median'],'error',x['error'],'settle',x['settle_ms'])
