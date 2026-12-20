"""Run all competition OpModes on a host JDK 17+ with a simulated clock and drivetrain.
Paths arrive instantly unless a fault is injected. For actual motor controls use simulate_hive.py.
"""
import os
import re
import subprocess
import tempfile
from pathlib import Path

tools = Path(__file__).resolve().parent
main = tools.parent / "TeamCode/src/main"
src = main / "java/org/firstinspires/ftc/teamcode"
package = "org.firstinspires.ftc.teamcode"
jdk = Path(os.environ.get("JAVA_HOME", "")) / "bin" if os.environ.get("JAVA_HOME") else Path()

with tempfile.TemporaryDirectory() as folder:
    tmp = Path(folder)

    def stub(name, code):
        package_name, class_name = name.rsplit(".", 1)
        (tmp / (class_name + ".java")).write_text(
            "package " + package_name + ";\n" + code, encoding="utf8")

    stub("com.acmerobotics.dashboard.config.Config", "public @interface Config {}")
    stub("com.pedropathing.math.Pose", "public record Pose(double x,double y,double heading) {}")
    stub("com.pedropathing.paths.Path", """
import com.pedropathing.math.Pose;
public record Path(Pose end) {
    public Path linear(Pose a,Pose b){return this;}
    public Path tangent(){return this;}
    public Path with(double v){assert v==20;return this;}
}""")
    stub("com.pedropathing.api.Paths", """
import com.pedropathing.paths.Path;
import com.pedropathing.math.Pose;
public class Paths {
    public static Path line(Pose a,Pose b){return new Path(b);}
    public static Path curve(Pose a,Pose c,Pose b){return new Path(b);}
}""")
    stub("com.pedropathing.follower.Follower", """
import com.pedropathing.paths.Path;
import com.pedropathing.math.Pose;
public class Follower {
    public Pose pos;
    public boolean busy,stopped;
    public java.util.List<Pose> targets=new java.util.ArrayList<>();
    public Pose pose(){return pos;}
    public void setPose(Pose p){pos=p;}
    public void follow(Path path){pos=path.end(); targets.add(pos); stopped=false;}
    public void update(){}
    public boolean isBusy(){return busy;}
    public void manual(int f,int l,int t){assert f==0 && l==0 && t==0;stopped=true;}
}""")
    stub(package+".pedro.Constants", """
import com.pedropathing.follower.Follower;
public class Constants {
    public static Follower create(Object map){return new Follower();}
    public static Constants foresightConfig=new Constants(), maxVelocityConstraint=new Constants();
    public double at(double v){return v;}
}""")
    sdk = "com.qualcomm.robotcore."
    stub(sdk+"util.ElapsedTime", """
public class ElapsedTime {
    public static long now;
    private long start;
    public void reset(){start=now;}
    public double seconds(){return (now-start)/1000.;}
}""")
    stub(sdk+"eventloop.opmode.Autonomous", "public @interface Autonomous {String name(); String group();}")
    stub(sdk+"eventloop.opmode.OpMode", """
public abstract class OpMode {
    public static class Input {
        public Input appContext=this;
        public boolean a,b,x,y,dpad_left,dpad_right,badFile;
        public Input getAssets(){return this;}
        public java.io.InputStream open(String file) throws java.io.IOException {
            if(badFile)throw new java.io.IOException("missing file");
            return new java.io.FileInputStream(file);
        }
        public void addData(String k,Object...args){} public void addLine(String s){} public void update(){}
    }
    public Input telemetry=new Input(), hardwareMap=new Input(), gamepad1=new Input();
    public void init(){} public void init_loop(){} public void start(){} public void loop(){} public void stop(){}
}""")
    robot = package+".robot."
    hardware = (src/"robot/RobotHardware.java").read_text(encoding="utf8")
    constants = [line for line in hardware.splitlines() if re.search(
        r"public static (final )?double (LIMELIGHT_|SHOOTER_WHEEL_DIA_M|SHOOTER_EFF_|SHOOTER_TICKS_PER_REV)", line)]
    stub(robot+"RobotHardware", "public class RobotHardware {\n" + "\n".join(constants) + """
    public static double shooterEfficiency(boolean nectar){return nectar?SHOOTER_EFF_NECTAR:SHOOTER_EFF_POLLEN;}
    public RobotHardware(Object h,Object t){}
    public RobotHardware pinpoint=this;
    public boolean ready=true;
    public String getDeviceStatus(){return ready?"READY":"FAULT";}
}""")
    stub(robot+"TurretController", """
public class TurretController {
    public TurretController(RobotHardware h){}
    public void zeroAtServoZero(){} public void update(){}
    public String getHomeMessage(){return "";}
    public boolean isHomed(){return true;}
}""")
    stub(robot+"VisionController", """
public class VisionController {
    public ShooterAdapter.Target target;
    public VisionController(RobotHardware h,ShooterAdapter a){}
    public void initAprilTag(){} public void startHiveAprilTagPipeline(){}
    public void serviceDashboardStream(){} public void stopDashboardStream(){} public void stop(){}
    public Object nearestWantedBall(int color){return null;}
    public void setPose(double x,double y,double h){}
    public ShooterAdapter.Target getRaisedTarget(){return target;}
    public ShooterAdapter.Target updateRaisedTarget(){return target;}
}""")
    stub(robot+"BallSeek", """
import com.pedropathing.math.Pose;
public class BallSeek { public static Pose targetFor(Pose p,Object ball){return null;} }
""")
    stub(robot+"MechController", """
import com.qualcomm.robotcore.util.ElapsedTime;
public class MechController {
    public int countPollen,countNectar,cellPollenIn,cellNectarIn,shots,feeds;
    public boolean deployed,steady=true,slow,enabled;
    public double power;
    HiveVolley volley;
    public MechController(RobotHardware h,VisionController v,ShooterAdapter a,TurretController t){}
    public void armDeploy(){throw new AssertionError("Auto must keep the arm stowed");}
    public void setState(MechState state){
        assert state!=MechState.SHOOTING_HIVE : "unconfigured shot";
        if(state==MechState.IDLE){volley=null;power=0;}
    }
    public void initPositions(){} public void allTelemetry(){} public void dashboardField(){}
    public void requireHiveSide(ShooterAdapter.Target s){} public void setHiveDriveState(boolean a,boolean b){}
    public int allianceTeamNectar(){return 0;}
    public void startRunLog(String n){}public void closeRunLog(){}public void practiceEvent(String s){}
    public void updatePose(double x,double y,double h){}public boolean isSteadyEnoughToFire(){return steady;}
    public void enableAutoShots(){enabled=true;} public void enableHiveDrive(){}
    public boolean isDeployed(){return deployed;} public String hiveShotStatus(){return "";}
    public void stopAll(){power=0;}
    public boolean hasMatchVolley(){return volley!=null;}
    public boolean isOperationComplete(){return volley!=null && volley.finished;}
    public boolean matchFeedCompleted(){return isOperationComplete()&&!volley.failed;}
    public String startMatchVolley(HiveVolley.Settings s){
        assert enabled && !deployed && steady && volley==null;
        assert s.rpm==2952 && s.hood==62.3 && s.autoPivot==0 && s.preset==HiveVolley.Preset.POLLEN_CLOSE;
        shots++;volley=new HiveVolley(s,900);return null;
    }
    public void update(){
        if(volley==null)return;
        volley.step(ElapsedTime.now,0,!slow);
        if(power<=0 && volley.power>0){feeds++;countPollen=0;}
        power=volley.power;
    }
}""")
    stub(package+".auto.AutoChecks", """
import com.qualcomm.robotcore.util.ElapsedTime;
import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.robot.*;
public class AutoChecks {
    static void check(String route, int shots, int mode, int fault) throws Exception {
        ElapsedTime.now=0;
        Auto_Base c=(Auto_Base)Class.forName(AutoChecks.class.getPackageName()+"."+route).getConstructor().newInstance();
        c.hardwareMap.badFile=fault==7;
        c.init();
        c.gamepad1.b=fault==1 || fault>=11;
        if(c instanceof MatchAuto){
            c.gamepad1.x=(mode&1)!=0;
            c.gamepad1.dpad_right=(mode&2)!=0;
            c.gamepad1.y=(mode&4)!=0;
        }
        c.init_loop();
        c.init_loop();
        boolean audience=c.startPose().y()<72;
        boolean blue=c.alliance()==ShooterAdapter.Alliance.BLUE;
        c.start();
        c.mech.slow=fault==2;
        c.follower.busy=fault==3;
        if(fault==4)c.vision.target=audience?ShooterAdapter.Target.SCORING_SIDE:ShooterAdapter.Target.AUDIENCE_SIDE;
        boolean injected=false;
        int observed=0;
        for(int i=0;i<1100;i++){
            ElapsedTime.now=i*25;
            if(c.mech.hasMatchVolley()){
                if(fault==5)c.robot.ready=false;
                if(fault==6)c.mech.steady=false;
                if(fault==8)c.follower.pos=new Pose(42,42,0);
                if(fault==9){c.stop();break;}
                if(fault==10)c.follower.pos=new Pose(Double.NaN,42,0);
            }
            if((fault==11 || fault==12) && !injected && c.follower.targets.size()==fault-10){
                Pose from=fault==11?c.startPose():c.follower.targets.get(0);
                Pose to=c.follower.pose();
                c.follower.pos=new Pose(from.x()-3*Math.signum(to.x()-from.x()),from.y(),from.heading());
                c.follower.busy=true;
                injected=true;
            }
            c.loop();
            if(c.mech.shots>observed){
                observed++;
                Pose mark=c.follower.pose();
                assert !c.follower.busy && c.follower.stopped;
                if(c instanceof CloseParkAuto){
                    // The simulated drive arrives at t=0. Allow one 25 ms loop of rounding.
                    boolean direct=route.equals("Auto_R1_S_G_P") || route.equals("Auto_B1_S_G_P");
                    long minMs=direct?700:200;
                    assert ElapsedTime.now>=minMs && ElapsedTime.now<=minMs+25 : route+" start ms="+ElapsedTime.now;
                    if(fault==0)System.out.println("PASS "+route+" spin-up at "+ElapsedTime.now+" ms");
                }
                boolean front=mark.y()<72;
                double x=front?(blue?80.816:55.3):(blue?88.7:63.184);
                assert Math.abs(mark.x()-x)<1e-5 && Math.abs(mark.y()-(front?34.22:109.78))<1e-5 : mark;
                assert Math.abs(Math.toDegrees(mark.heading())-(front?90:-90))<1e-6;
            }
        }
        String label=route+" mode="+mode+" fault="+fault;
        assert c.mech.power==0 : label;
        if(fault==0){
            assert c.mech.shots==shots && c.mech.feeds==shots : label+" shots="+c.mech.shots+" feeds="+c.mech.feeds;
            if(c instanceof MatchAuto)assert c.follower.targets.size()==((mode&4)==0?1:3);
            if(c instanceof CloseParkAuto)assert c.follower.targets.size()==(route.contains("_A_Shoot")?3:2);
        } else {
            assert c.mech.feeds==0 : label;
            if(fault==1 || fault==3 || fault==4 || fault==7 || fault>=11)assert c.mech.shots==0 : label;
            if(fault==7)assert c.follower.targets.isEmpty() : label;
            if(fault>=11)assert injected && c.follower.stopped && c.follower.targets.size()==fault-10 : label;
            if(fault==5 || fault==6 || fault==8 || fault==9 || fault==10)
                assert c.follower.targets.size()==1 && c.mech.shots==1 : label;
        }
        c.stop();
        assert c.mech.enabled && !c.mech.deployed;
        assert !org.firstinspires.ftc.teamcode.field.MatchState.deployed : "False arm handoff";
    }
    public static void main(String[] args) throws Exception {
        Auto_Base.SWEEP_ACQUIRE_S=0;
        for(String arg:args){
            String name=arg.split(":")[0];
            int expected=Integer.parseInt(arg.split(":")[1]);
            if(expected<0){
                for(int mode=0;mode<8;mode++)check(name,mode&1,mode,0);
                for(int f:new int[]{2,3,4,6,7,8,10})check(name,1,1,f);
            } else if(expected==0){
                for(int f=0;f<=10;f++)check(name,1,0,f);
                if(name.startsWith("RED_A_") || name.equals("Auto_B1_S_G_P")){
                    check(name,0,0,11);check(name,0,0,12);
                }
            } else {
                check(name,expected,0,0);
                for(int f:new int[]{3,6,7,8,10})check(name,expected,0,f);
            }
            System.out.println("PASS "+name);
        }
        System.out.println("PASS "+args.length+" autonomous OpModes, stowed arm and handoff, 2952 RPM, 62.3 hood, 0 pivot");
    }
}""")
    routes = []
    for file in sorted((src / "auto").glob("*.java")):
        code = file.read_text(encoding="utf8")
        if "@Autonomous" not in code:
            continue
        if "extends MatchAuto" in code:
            expected = -1
        elif "extends CloseParkAuto" in code:
            expected = 0
        else:
            expected = len(re.findall(r"\bshoot(Leg|Curve|To)\(", code))
            assert expected, file
        routes.append(f"{file.stem}:{expected}")
    assert len(routes) >= 18
    sources = [*tmp.glob("*.java"), *(src / "auto").glob("*.java"), tools / "MatchRouteChecks.java"]
    sources += [src / "robot" / (name + ".java") for name in (
        "CloseParkAuto", "HiveVolley", "HoodMap", "MechState", "ShooterAdapter",
        "BoxCalibration", "PracticeDrive", "HiveTagFix")]
    sources += [src / "field" / (name + ".java") for name in (
        "CellShotFit", "ShooterRed", "ShooterBlue", "MatchState", "Red", "Blue")]
    subprocess.run([str(jdk/"javac"), "-encoding", "UTF-8", "-d", tmp, *sources], check=True)
    for test in ("MatchRouteChecks", "AutoChecks"):
        subprocess.run([str(jdk/"java"), "-ea", "-cp", tmp, package+".auto."+test, *routes],
                       cwd=main/"assets", check=True)
