import websocket,json,subprocess,time,os,csv,statistics,sys
from pathlib import Path
base=Path(__file__).resolve().parent
adb=os.path.join(os.environ['LOCALAPPDATA'],'Android/Sdk/platform-tools/adb.exe')
def command(*args):return subprocess.check_output([adb,'-s','7c39aa9f19f0a212',*args],text=True,stderr=subprocess.STDOUT)
def send(d):
 w=websocket.create_connection('ws://127.0.0.1:18000',timeout=8);w.send(json.dumps(d));time.sleep(.2);w.close()
def status():
 w=websocket.create_connection('ws://127.0.0.1:18000',timeout=8);w.send(json.dumps({'type':'GET_ROBOT_STATUS'}))
 for _ in range(40):
  d=json.loads(w.recv())
  if d.get('type')=='RECEIVE_ROBOT_STATUS':w.close();return d['status']
 raise RuntimeError('status unavailable')
assert status()['activeOpMode']=='$Stop$Robot$'
duration=int(sys.argv[1]) if len(sys.argv)>1 else 1000
kind=sys.argv[2] if len(sys.argv)>2 else "pair"
assert kind in ["pair","states","sweep"]
assert 1000<=duration<=3000
assert kind!="states" or duration==1000
assert kind!="sweep" or duration==2000
config=base/'pulse-duration.txt';config.write_text(str(duration))
kindfile=base/'pulse-kind.txt';kindfile.write_text(kind)
command('push',str(kindfile),'/data/local/tmp/pollen-feedback-kind.txt')
command('shell','run-as','com.qualcomm.ftcrobotcontroller','mkdir','-p','files')
command('shell','run-as','com.qualcomm.ftcrobotcontroller','cp','/data/local/tmp/pollen-feedback-kind.txt','files/pollen-feedback-kind.txt')
command('push',str(config),'/data/local/tmp/pollen-feedback-ms.txt')
command('shell','run-as','com.qualcomm.ftcrobotcontroller','mkdir','-p','files')
command('shell','run-as','com.qualcomm.ftcrobotcontroller','cp','/data/local/tmp/pollen-feedback-ms.txt','files/pollen-feedback-ms.txt')
try:before=command('shell','ls -t /sdcard/FIRST/PollenFeedback/run-*.csv').splitlines()[0].strip()
except subprocess.CalledProcessError:before=''
send({'type':'INIT_OP_MODE','opModeName':'Pollen Feedback Pulse'})
for _ in range(20):
 s=status()
 if s['activeOpMode']=='Pollen Feedback Pulse' and s['activeOpModeStatus']=='INIT':break
 time.sleep(.5)
else:raise RuntimeError('pulse INIT failed '+str(s))
print('INIT',s,flush=True)
for _ in range(5):
 time.sleep(1);s=status();print('SERVO_SETTLE',s['batteryVoltage'],flush=True)
if s['batteryVoltage']<10.8:
 send({'type':'STOP_OP_MODE'});raise RuntimeError('Supply remains low with motors OFF; no pulse started')
send({'type':'START_OP_MODE'});began=time.time()
try:
 while time.time()-began<(120 if kind=="sweep" else 90):
  time.sleep(3);s=status();print('STATUS',round(time.time()-began),s,flush=True)
  if s['activeOpMode']=='$Stop$Robot$':break
 else:raise RuntimeError('pulse timeout')
finally:send({'type':'STOP_OP_MODE'})
remote=command('shell','ls -t /sdcard/FIRST/PollenFeedback/run-*.csv').splitlines()[0].strip();assert remote!=before
file=base/('feedback-'+Path(remote).name);print(command('pull',remote,str(file)),flush=True)
print(command('pull',remote+'.meta.txt',str(file.with_suffix('.meta.txt'))),flush=True)
rows=list(csv.DictReader(file.open()));meta=file.with_suffix('.meta.txt').read_text()
if kind=='sweep':assert 'completedSweep=9' in meta,'incomplete cable sweep'
elif kind=='states':assert 'completedStates=4' in meta,'incomplete state diagnostic'
else:assert max(int(x['ms']) for x in rows)>=16000+2*duration-200,'partial pulse run'
summary=[]
for phase in (list(range(1,10)) if kind=='sweep' else [1,2,3,4] if kind=='states' else [1,2]):
 groups=[];current=[]
 for x in [x for x in rows if int(x['phase'])==phase]:
  if float(x['p_power'])>0:current.append(x)
  elif current:groups.append(current);current=[]
 if current:groups.append(current)
 assert len(groups)==(2 if kind=='states' else 1),'pulse count'
 for repeat,a in enumerate(groups,1):
  assert len(a)>=10
  data=dict(phase=phase,state=a[0].get('state','PAIR'),repeat=repeat,pulse_deg=float(a[0]['turret_pulse_deg']),ticks_delta=int(a[-1]['p_ticks'])-int(a[0]['p_ticks']),rpm_max=max(float(x['p_rpm']) for x in a),amps_max=max(float(x['p_amps']) for x in a),v0_min=min(float(x['v0']) for x in a),v1_min=min(float(x['v1']) for x in a));summary.append(data);print(data,flush=True)
file.with_suffix('.summary.json').write_text(json.dumps(summary,indent=2))
print('RAW',file,flush=True)
