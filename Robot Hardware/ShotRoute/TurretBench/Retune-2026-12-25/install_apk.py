import websocket,json,subprocess,os,time,sys,hashlib
adb=os.path.join(os.environ['LOCALAPPDATA'],'Android/Sdk/platform-tools/adb.exe')
def status():
 w=websocket.create_connection('ws://127.0.0.1:18000',timeout=8);w.send(json.dumps({'type':'GET_ROBOT_STATUS'}))
 for _ in range(40):
  d=json.loads(w.recv())
  if d.get('type')=='RECEIVE_ROBOT_STATUS':w.close();return d['status']
 raise RuntimeError('No status')
s=status();print('BEFORE',s,flush=True);assert s['activeOpMode']=='$Stop$Robot$'
apk=sys.argv[1]
subprocess.run([adb,'-s','7c39aa9f19f0a212','install','--no-streaming','-r',apk],check=True)
subprocess.run([adb,'-s','7c39aa9f19f0a212','shell','am','start','-n','com.qualcomm.ftcrobotcontroller/org.firstinspires.ftc.robotcontroller.internal.FtcRobotControllerActivity'],check=True)
for _ in range(20):
 try:
  s=status()
  if s['available'] and s['activeOpMode']=='$Stop$Robot$':print('READY',s,flush=True);break
 except Exception:pass
 time.sleep(3)
else:raise RuntimeError('Hub not ready')
print('APK_SHA256',hashlib.sha256(open(apk,'rb').read()).hexdigest(),flush=True)
