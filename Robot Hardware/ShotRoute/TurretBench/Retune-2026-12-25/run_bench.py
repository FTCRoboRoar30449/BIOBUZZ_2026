import websocket,json,subprocess,os,time,sys,csv,statistics
from pathlib import Path
adb=os.path.join(os.environ['LOCALAPPDATA'],'Android/Sdk/platform-tools/adb.exe')
serial='7c39aa9f19f0a212'
def command(*args):return subprocess.check_output([adb,'-s',serial,*args],text=True,stderr=subprocess.STDOUT)
def send(msg):
 w=websocket.create_connection('ws://127.0.0.1:18000',timeout=8)
 w.send(json.dumps(msg));time.sleep(.2);w.close()
def status():
 w=websocket.create_connection('ws://127.0.0.1:18000',timeout=8);w.send(json.dumps({'type':'GET_ROBOT_STATUS'}))
 for _ in range(40):
  d=json.loads(w.recv())
  if d.get('type')=='RECEIVE_ROBOT_STATUS':w.close();return d['status']
 raise RuntimeError('No status')
base=Path(__file__).resolve().parent
plan=Path(sys.argv[1]).resolve();label=sys.argv[2]
assert status()['activeOpMode']=='$Stop$Robot$'
command('shell','mkdir','-p','/sdcard/FIRST/TurretRetune')
print(command('push',str(plan),'/data/local/tmp/turret-retune-plan.csv'),flush=True)
command('shell','run-as','com.qualcomm.ftcrobotcontroller','mkdir','-p','files')
command('shell','run-as','com.qualcomm.ftcrobotcontroller','cp','/data/local/tmp/turret-retune-plan.csv','files/turret-retune-plan.csv')
before=command('shell','ls -t /sdcard/FIRST/TurretRetune/run-*.csv').splitlines()[0].strip()
send({'type':'INIT_OP_MODE','opModeName':'Turret Retune Bench'})
for _ in range(15):
 s=status()
 if s['activeOpMode']=='Turret Retune Bench' and s['activeOpModeStatus']=='INIT':break
 time.sleep(1)
else:raise RuntimeError('Bench init failed '+str(s))
print('INIT',s,flush=True)
send({'type':'START_OP_MODE'})
started=time.time();seen=False
try:
 while time.time()-started<260:
  time.sleep(4);s=status()
  if s['activeOpMode']=='Turret Retune Bench':seen=True
  print('STATUS',round(time.time()-started),s['activeOpMode'],s['activeOpModeStatus'],s['batteryVoltage'],flush=True)
  if s.get('errorMessage'):raise RuntimeError(s['errorMessage'])
  if (seen or time.time()-started>8) and s['activeOpMode']=='$Stop$Robot$':break
 else:raise RuntimeError('Bench timeout')
finally:send({'type':'STOP_OP_MODE'})
path=command('shell','ls -t /sdcard/FIRST/TurretRetune/run-*.csv').splitlines()[0].strip()
if path==before:raise RuntimeError('No new run file; prior trace will not be reused')
file=base/(label+'-'+Path(path).name)
print(command('pull',path,str(file)),flush=True)
try:print(command('pull',path+'.meta.txt',str(file.with_suffix('.meta.txt'))),flush=True)
except subprocess.CalledProcessError:print('No metadata in this bench version',flush=True)
rows=list(csv.DictReader(file.open()));summary=[];prior=0
expected=[line.split(',') for line in plan.read_text().splitlines() if line and not line.startswith(('goal,','mode,','trim,','load,','gains,','start,'))]
assert {int(x['step']) for x in rows if int(x['step'])>0}==set(range(1,len(expected)+1)), 'incomplete target list'
for i,entry in enumerate(expected,1):
 assert max(int(x['step_ms']) for x in rows if int(x['step'])==i)>=int(entry[2])-150, 'incomplete hold '+str(i)
for step in sorted({int(x['step']) for x in rows}):
 r=[x for x in rows if int(x['step'])==step];last=max(int(x['step_ms']) for x in r)
 tail=[float(x['encoder_deg']) for x in r if int(x['step_ms'])>=last-500]
 med=statistics.median(tail);goal=float(r[0]['goal_deg']);pulse=float(r[0]['pulse_deg'])
 if step>0:
  stable=max([int(x['step_ms']) for x in r if abs(float(x['encoder_deg'])-med)>.2] or [0])
  v={'step':step,'goal':goal,'pulse':pulse,'from':prior,'cw':goal>prior,'median':med,'error':med-goal,'spread':max(tail)-min(tail),'settle_ms':stable,'volts_min':min(float(x['volts']) for x in r)}
  summary.append(v);print(v,flush=True)
 prior=med if step else 0
if summary:
 with file.with_suffix('.summary.csv').open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=summary[0].keys());w.writeheader();w.writerows(summary)
 print('RESULT moves',len(summary),'mean_abs',statistics.mean(abs(x['error']) for x in summary),'peak',max(abs(x['error']) for x in summary),'within2',sum(abs(x['error'])<=2 for x in summary),flush=True)
print('RAW',file,flush=True)
