package org.firstinspires.ftc.teamcode.calibration;

import com.pedropathing.math.Pose;
import com.pedropathing.drivetrain.DrivePowers;
import org.firstinspires.ftc.teamcode.robot.ShotPlanner;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.HoodMap;
import org.firstinspires.ftc.teamcode.robot.TurretController;
import org.firstinspires.ftc.teamcode.robot.LimelightStream;
import java.io.ByteArrayInputStream;
import java.io.ByteArrayOutputStream;
import java.io.EOFException;
import java.io.File;
import javax.imageio.ImageIO;
import org.firstinspires.ftc.teamcode.calibration.ShotRoute.Result;
import java.nio.file.Files;
import java.util.List;

/** Run from the checkout via CheckShotRoute.ps1 after the Android debug build. */
public final class CheckShotRoute {
    static void checkFrames(File folder) throws Exception {
        ByteArrayOutputStream data = new ByteArrayOutputStream();
        ImageIO.write(new java.awt.image.BufferedImage(32,24,1),"jpg",data);
        byte[] jpeg=data.toByteArray();
        data.reset();
        for(int j=0;j<3;j++){
            data.write(("--boundary\r\nContent-Type: image/jpeg\r\n\r\n").getBytes("US-ASCII"));
            data.write(jpeg,0,j==2 ? jpeg.length-2 : jpeg.length);
        }
        LimelightStream parser = new LimelightStream(new ByteArrayInputStream(data.toByteArray()));
        byte[] frame=new byte[4096];
        for(int j=0;j<2;j++){
            int n=parser.next(frame);
            assert java.util.Arrays.equals(jpeg,java.util.Arrays.copyOf(frame,n));
        }
        try {parser.next(frame);throw new AssertionError("truncated JPEG");} catch(EOFException expected) {}
        ShotFrames burst = new ShotFrames(folder);
        for(long time: new long[]{-400,-60,0,20,75,150,600,1200,1800}) burst.accept(jpeg,jpeg.length,time);
        assert !burst.accept(jpeg,jpeg.length,1801);
        assert folder.list().length==9;
        assert ImageIO.read(new File(folder,"feed_600ms.jpg")).getWidth()==32;
        burst.close();
        assert !burst.accept(jpeg,jpeg.length,1000);
    }

    static void checkAdjust() {
        var base = new ShotPlanner.Shot(true, 15,70,3000,30,75,95);
        var invalid = new ShotPlanner.Shot(false,0,0,0,0,0,0);
        var p = new ShotAdjust(ShotPlanner.Ball.POLLEN);
        var n = new ShotAdjust(ShotPlanner.Ball.NECTAR);
        assert p.updateRPM(base,1) && p.apply(base).rpm==3005;
        assert n.apply(base)==base && !p.updateRPM(invalid,1);
        for(int i=0;i<59;i++) assert p.updateRPM(base,1);
        assert p.apply(base).rpm==3300;
        p.update(0,0,0,true,base,0,105);
        assert p.apply(base).rpm==3000;
        p.clear();
        assert !ShotAdjust.moving(.25,-.2) && ShotAdjust.moving(-.35,0);
        p.update(0,.2,.15,false,base,0,105);
        assert !p.active() && p.apply(base)==base;
        p.update(1,1,-1,false,base,0,105);
        assert p.turret()==15.5 && p.hood()==70.5;
        p.update(300,1,-1,false,base,0,105);
        assert p.turret()==15.5;
        p.update(321,1,-1,false,base,0,105);
        assert p.turret()==16 && p.hood()==71;
        var locked=p.apply(base);
        assert locked.rpm==3000 && locked.rangeIn==30 && locked.valid;
        p.remember(locked);
        var drift = new ShotPlanner.Shot(true,14.8,70.1,3000.25,30.02,75,95);
        assert p.apply(drift).rpm==3000 && p.apply(drift).hoodDeg==71 && p.apply(drift).turretDeg==16;
        assert p.updateRPM(drift,1) && p.apply(base).rpm==3005 && p.apply(drift).rpm==3005;
        assert n.apply(base)==base && !p.apply(invalid).valid;
        p.update(325,-1,1,false,base,0,105);
        assert p.turret()==15.5 && p.hood()==70.5 && locked.turretDeg==16;
        p.release();
        p.update(326,-1,1,false,base,0,105);
        assert p.turret()==15 && p.hood()==70;
        for(int i=0;i<500;i++) {
            n.update(i*400,1,-1,false,base,0,110);
            p.update(500+i*400,-1,1,false,base,0,99);
        }
        assert n.turret()==105 && n.hood()==80 && p.turret()==-99 && p.hood()==55;
        assert HoodMap.pollenPos(71)<HoodMap.pollenPos(70);
        assert HoodMap.nectarPos(71)>HoodMap.nectarPos(70);
        n.update(201000,0,0,true,base,0,105);
        assert n.turret()==15 && n.hood()==70;
        n.clear();
        n.update(202000,-1,1,false,null,5,105);
        assert n.turret()==4.5 && n.hood()==64.5;
        n.update(203000,0,0,true,null,5,105);
        assert n.turret()==0 && n.hood()==65;
        n.clear();
        assert !n.active() && n.apply(base)==base;
        System.out.println("Live adjustments, release, repeat, lane isolation, limits and reset passed");
    }

    static void checkTurret() {
        assert ShotPlanner.turretDegToPoint(0,0,90,1,0)==90;
        assert ShotPlanner.turretDegToPoint(0,0,90,-1,0)==-90;
        assert ShotPlanner.turretDegToPoint(0,0,90,0,1)==0;
        assert ShotPlanner.turretDegToPoint(0,0,350,1,0)==-10;
        RobotHardware hw = new RobotHardware();
        TurretController t = new TurretController(hw);
        t.requireCalibrationFeedback();
        assert !t.isSettled();
        TurretController.ZERO_SETTLE_MS=0;
        TurretController.SETTLE_BASE_MS=0;
        TurretController.SERVO_MS_PER_TURRET_DEG=0;
        t.zeroAtServoZero();
        assert !t.isSettled();
        t.update();
        assert t.isSettled() && t.getMeasuredDeg()==0;
        assert TurretController.servoPositionFor(15) > TurretController.SERVO_AT_ZERO;
        assert TurretController.servoPositionFor(-15) < TurretController.SERVO_AT_ZERO;
        hw.ticks=439;
        assert Math.abs(t.getMeasuredDeg()+19.3)<.05;
        for(int deg:new int[]{15,-15,0,45,-45,90,-90,-105,105,119,-119}) {
            t.setTurretDeg(deg);
            double cmd = Math.max(-105, Math.min(deg,105));
            assert t.getCommandedDeg()==cmd;
            assert Math.abs(TurretController.turretDegFor(hw.pos))<=105.0001;
            hw.ticks=-(int)Math.round((cmd+4)*8192/360);
            assert !t.isSettled();
            hw.ticks=-(int)(cmd*8192/360);
            assert t.isSettled();
        }
        assert !ShotRoute.reachable(new ShotPlanner.Shot(true,105.01,70,3000,30,0,95),110);
        assert !ShotRoute.reachable(new ShotPlanner.Shot(true,-105.01,70,3000,30,0,95),110);
        RobotHardware bench = new RobotHardware();
        TurretController fixed = new TurretController(bench);
        fixed.useFixedStationMap();
        fixed.zeroAtServoZero();
        fixed.update();
        double zero = bench.pos;
        assert zero == TurretController.SERVO_AT_ZERO;
        for(int deg : new int[]{15,0,-15,0,15,-15,0,105,-105,119,-119}) {
            fixed.setTurretDeg(deg);
            double requested = Math.max(-105,Math.min(deg,105));
            assert Math.abs((bench.pos-zero)*840-requested)<1e-7;
            assert fixed.settleTimeMs()>=750;
            if (requested==0) assert bench.pos==zero;
        }
        t.setTurretDeg(15);
        assert Math.abs(hw.pos-TurretController.servoPositionFor(15+TurretController.LASH_DEG/2))<1e-8;
        fixed.setTurretDeg(28.390602);
        bench.ticks=-693; // 30.4541 degrees after the timed Nectar feed
        fixed.setNectarTrial(true);
        double before=bench.pos;
        long now=System.currentTimeMillis()+3000;
        assert !fixed.correctStationDrift(now,false);
        assert !fixed.correctStationDrift(now+20,true);
        assert !fixed.correctStationDrift(now+350,true) && bench.pos==before;
        bench.ticks=-695;
        assert !fixed.correctStationDrift(now+400,true);
        assert fixed.correctStationDrift(now+750,true);
        assert bench.pos<before && Math.abs(fixed.getCommandedDeg()-28.390602)<.001;
        System.out.println("Nectar +2.06 stationary, +2.15 drift correction and unchanged target passed");
        System.out.println("Fixed-station pulse map, both zero returns, travel limits and isolation passed");
    }

    static int checkPractice(boolean blue, double left, double back) {
        ShotRoute r = new ShotRoute(blue,left,back);
        ShotPlanner planner=new ShotPlanner(r.alliance);
        Pose prev=r.start;
        assert Math.abs(prev.x()-left-48)<1e-8 && prev.y()==back && prev.heading()==Math.PI/2;
        assert r.inside(prev) && !r.inside(new Pose(prev.x(),prev.y(),0));
        assert !r.inside(new Pose(34,24,Math.PI/2)) && !r.inside(new Pose(60,34,Math.PI/2));
        assert r.stops[0].x()==prev.x() && r.stops[0].heading()==prev.heading();
        assert r.targetX==(blue ? 84.758 : 59.242) && r.targetY==56.223;
        boolean verbose=!blue && back==ShotRoute.WALL_TO_CENTER_IN;
        int checked=0;
        for(int i=0;i<r.stops.length;i++) {
            Pose p=r.stops[i], f=p;
            double h=Math.toDegrees(p.heading());
            assert r.inside(p) && planner.inHiveZone(r.side,f.x(),f.y());
            double radius=Math.hypot(214.2,291.7)/25.4;
            for(int j=0;j<=100;j++){
                double px=prev.x()+(p.x()-prev.x())*j/100, py=prev.y()+(p.y()-prev.y())*j/100;
                assert px-radius>24 && px+radius<120 && py+radius<48;
                if(i==0) assert py>=back && px==r.start.x();
                else assert py-radius>0;
                assert r.inside(new Pose(px,py,prev.heading()+(p.heading()-prev.heading())*j/100));
            }
            prev=p;
            if (verbose) System.out.printf("%2d %.2f %.2f h%.2f ",i+1,p.x(),p.y(),h);
            for(ShotPlanner.Ball b:ShotPlanner.Ball.values()) {
                ShotPlanner.Shot s=planner.solve(b,r.side,f.x(),f.y(),h);
                assert ShotRoute.reachable(s,105) : "bad stop "+(i+1)+" "+b;
                assert Math.abs(s.turretDeg)<=91;
                assert Math.abs(ShotPlanner.wrap180(h-s.turretDeg-s.bearingDeg))<1e-6;
                if(i==11) assert Math.abs(s.turretDeg-90)<1e-6;
                if(i==15) assert Math.abs(s.turretDeg+90)<1e-6;
                if((i==2 || i==3) && (b==ShotPlanner.Ball.POLLEN)==((i==2)!=blue))
                    assert Math.abs(s.turretDeg)<1e-6;
                planner.setupTrial(r.side,b,s);
                assert planner.planForLoad(r.side,f.x(),f.y(),h,b==ShotPlanner.Ball.POLLEN?1:0,
                        b==ShotPlanner.Ball.NECTAR?1:0).valid;
                if (verbose) System.out.printf(" %s %+.1f hood %.1f rpm %.0f",b,s.turretDeg,s.hoodDeg,s.rpm);
                checked++;
            }
            if (verbose) System.out.println();
        }
        return checked;
    }

    static void checkChute() {
        PreloadTrial p = new PreloadTrial();
        assert p.select(ShotRoute.UP) && p.count() == 4;
        assert !p.select(ShotRoute.DOWN) && !p.select(ShotRoute.X);
        assert !p.request(0,true,0,0,10,true,false);
        assert !p.request(740,true,0,0,10,false,true);
        assert !p.request(2000,true,0,0,10,false,true) && !p.holding();
        assert !p.request(2010,true,0,0,10,true,false) && p.ready();
        assert !p.request(2020,true,0,0,10,false,true) && p.holding();
        assert !p.request(2900,true,0,0,10,false,false) && !p.holding();
        assert !p.request(3900,true,0,0,10,false,true);
        assert !p.request(4000,true,0,0,10,true,false);
        assert !p.request(4100,true,0,0,10,false,true);
        assert !p.request(5100,true,1,0,10,false,true) && !p.ready();
        assert !p.request(5110,true,0,0,10,true,false);
        assert !p.request(6000,true,0,0,11,true,false) && !p.ready();
        assert !p.request(6750,true,0,0,11,true,false) && p.ready();
        assert !p.request(6800,true,0,0,11,false,true);
        assert !p.request(7799,true,0,0,11,false,true);
        assert p.request(7800,true,0,0,11,false,true);
        assert !p.request(8800,true,0,0,11,false,true);
        assert !p.request(9900,true,0,0,11,false,true);
        assert !p.request(10000,true,0,0,11,true,false);
        assert !p.request(10010,true,0,0,11,false,true);
        assert !p.request(11010,false,0,0,11,false,true);
        p.clear();
        assert !p.request(13000,true,0,0,11,false,true) && !p.ready();
        System.out.println("Chute quiet time, early holds, chords, movement, cancellation and no repeat passed");
    }
    static void checkRedDrive() {
        ShotRoute r=ShotRoute.redDrive();
        ShotPlanner planner=new ShotPlanner(ShotPlanner.Alliance.RED);
        assert r.guided && r.practice && !r.fixed && r.manualShots();
        assert r.start.x()==48 && r.start.y()==24 && r.stops.length==14;
        assert r.stops[1].x()==60 && r.stops[1].y()==24;
        Pose loggedStart=new Pose(48.00082,24.00082,Math.toRadians(90.0033));
        r.startLeg(loggedStart,1,16954);
        assert r.travelLimit(loggedStart,16954)==.61;
        assert r.travelLimit(loggedStart,17253)==.61;
        assert r.travelLimit(loggedStart,17254)==.30;
        assert r.stalled(loggedStart,1,17804);
        assert r.travelLimit(loggedStart,17804)==.30;
        r.startLeg(r.start,1,20000);
        assert r.travelLimit(new Pose(48.25,24,Math.PI/2),20090)==.30;
        assert r.travelLimit(r.start,20100)==.30;
        r.startLeg(r.stops[3],4,30000);
        assert r.travelLimit(r.stops[3],30001)==.30;
        Pose near=new Pose(58,24,Math.PI/2);
        r.startLeg(near,1,40000);
        assert r.travelLimit(near,40001)==.30;
        r.startLeg(r.stops[1],0,50000);
        assert r.travelLimit(r.stops[1],50001)==.61;
        assert r.travelLimit(r.stops[1],49999)==.30;
        System.out.println("Strafe start, movement cutoff, 300 ms limit, no repeat, short retry and stall replay passed");
        var replay=ShotRoute.limitDrivePower(new DrivePowers(-.00019149991047,-.75214483846691,0));
        assert Math.abs(replay.forward()+replay.strafe()+.75)<1e-9 && replay.strafe()<0;
        var cruise=new DrivePowers(0,-.370,0);
        assert ShotRoute.limitDrivePower(cruise)==cruise;
        assert ShotRoute.limitDrivePower(new DrivePowers(0,Double.NaN,0)).strafe()==0;
        for(int f=-4; f<=4; f++) for(int s=-4; s<=4; s++) for(int w=-4; w<=4; w++) {
            var v=ShotRoute.limitDrivePower(new DrivePowers(f*.25,s*.25,w*.25));
            for(int i:new int[]{-1,1}) for(int j:new int[]{-1,1})
                assert Math.abs(v.forward()+i*v.strafe()+j*v.turn())<=.750000001;
        }
        System.out.println("75% wheel power cap, station 1 replay, mixed commands and cruise passed");
        r.startLeg(r.start,1,87344);
        assert !r.stalled(new Pose(48.00146,23.994,Math.PI/2),1,87733);
        assert !r.stalled(r.start,1,88193);
        assert r.stalled(new Pose(47.999,23.992,Math.PI/2),1,88200);
        r.startLeg(r.start,1,90000);
        for(int i=1;i<=12;i++)
            assert !r.stalled(new Pose(48+i,24,Math.PI/2),1,90000+i*200);
        assert !r.stalled(r.stops[1],1,94000);
        r.startLeg(r.stops[1],0,95000);
        assert !r.stalled(new Pose(59,24,Math.PI/2),0,95500);
        assert r.stalled(new Pose(59,24,Math.PI/2),0,96351);
        System.out.println("Drive timeout replay, retry, arrival and reverse stall passed");
        assert r.intakeHeld(ShotRoute.X) && !r.intakeHeld(ShotRoute.Y);
        for (var phase:ShotRoute.Phase.values()) {
            assert r.driveEnabled(phase)==(phase==ShotRoute.Phase.TRAVEL);
            assert !new ShotRoute(false).driveEnabled(phase);
            if(phase!=ShotRoute.Phase.READY) assert r.destination(phase,0,-1,true)==-1;
            if(phase!=ShotRoute.Phase.STOPPED) assert r.destination(phase,1,0,true)==-1;
        }
        assert !r.onLeg(new Pose(54,27,Math.PI/2),0,1);
        assert !r.onLeg(new Pose(54,24,Math.toRadians(105)),0,1);
        assert !r.onLeg(r.start,0,2) && !r.onLeg(r.start,-1,0);
        for(int i=0;i<r.stops.length;i++){
            Pose p=r.stops[i];
            assert r.inside(p) && planner.inHiveZone(r.side,p.x(),p.y()) && p.heading()==Math.PI/2;
            assert r.stationNumber(i)==i+1;
            r.reset();
            assert !r.settled(i,p,true,0) && !r.settled(i,p,true,349) && r.settled(i,p,true,350);
            assert !r.settled(i,p,false,351);
            var b=planner.solve(ShotPlanner.Ball.POLLEN,r.side,p.x(),p.y(),90);
            ShotAdjust adjust=new ShotAdjust(ShotPlanner.Ball.POLLEN);
            adjust.stationTrial(b,r.stationNumber(i));
            var s=adjust.apply(b);
            assert adjust.active() && ShotRoute.reachable(s,105) : "Invalid stop " + (i+1);
            if(i==0) assert s.rpm==3245 && s.hoodDeg==72 && s.turretDeg==28.4;
            if(i==1) assert s.rpm==3035 && s.hoodDeg==70;
            System.out.printf("DRIVE %d %.0f %.0f %.2f %.0f %.0f%n",i+1,p.x(),p.y(),s.turretDeg,s.hoodDeg,s.rpm);
            for(boolean next:new boolean[]{true,false}) {
                int j=i+(next?1:-1);
                int dest=r.destination(ShotRoute.Phase.READY,i,-1,next);
                if(j<0 || j>=r.stops.length){ assert dest==-1; continue; }
                assert dest==j && r.destination(ShotRoute.Phase.STOPPED,j,i,true)==j;
                assert r.destination(ShotRoute.Phase.STOPPED,j,i,false)==i;
                Pose q=r.stops[j];
                assert Math.hypot(p.x()-q.x(),p.y()-q.y())<=12;
                for(int n=0;n<=24;n++){
                    double a=n/24.0;
                    assert r.onLeg(new Pose(p.x()+(q.x()-p.x())*a,p.y()+(q.y()-p.y())*a,p.heading()),i,j);
                }
            }
        }
        System.out.println("Red drive 14 stops, 26 directed legs, retry/return, loading and bounds passed");
    }

    static void checkDrivePollen() throws Exception {
        ShotRoute r=ShotRoute.redDrive();
        var lane=ShotPlanner.Ball.POLLEN;
        var planner=new ShotPlanner(r.alliance);
        Pose here=r.stops[1];
        assert !r.settled(1,here,true,0) && r.settled(1,here,true,350);
        var base=planner.solve(lane,r.side,here.x(),here.y(),90);
        ShotAdjust adjust=new ShotAdjust(lane);
        adjust.stationTrial(base,r.stationNumber(1));
        var aim=adjust.apply(base);
        assert aim.rpm==3035 && aim.hoodDeg==70 && Math.abs(aim.turretDeg+9.49)<.02;
        assert !r.hasShotLoad(ShotRoute.Phase.TRAVEL,lane,4,true);
        assert !r.hasShotLoad(ShotRoute.Phase.CHUTE,lane,0,true);
        assert !r.hasShotLoad(ShotRoute.Phase.CHUTE,lane,2,false);
        assert !r.hasShotLoad(ShotRoute.Phase.CHUTE,ShotPlanner.Ball.NECTAR,4,true);
        assert !r.hasShotLoad(ShotRoute.Phase.READY,lane,0,false);
        var log=new ShotLog();
        for(int n:new int[]{1,4}) {
            var load=new PreloadTrial();
            assert load.select(n==1?ShotRoute.DOWN:ShotRoute.UP);
            assert !r.driveEnabled(ShotRoute.Phase.CHUTE);
            assert !load.request(400,true,0,0,50,true,false);
            assert !load.request(1150,true,0,0,50,true,false) && load.ready();
            assert !load.request(1200,true,0,0,50,false,true);
            assert load.request(2200,true,0,0,50,false,true);
            assert r.hasShotLoad(ShotRoute.Phase.CHUTE,lane,load.count(),false);
            load.confirm();
            assert load.confirmed() && load.count()==n && !r.driveEnabled(ShotRoute.Phase.FIRING);
            log.begin(r,1,lane,here,aim,2200,12.4,aim.turretDeg,true,base,true,n);
            log.sample(4600,here,true,3035,aim.turretDeg,12,1);
            log.finish(5000,Result.PENDING);
            if(n==4) for(int hit=0;hit<3;hit++) assert load.grade(ShotRoute.UP)==null;
            log.grade(load.grade(ShotRoute.X),load.hits());
            String row=Files.readAllLines(log.file.toPath()).get(log.count());
            assert row.contains(",2,POLLEN,") && row.contains(",RED_DRIVE,") : row;
            assert row.endsWith(n==1?",1,,HIT":",4,3,VOLLEY") : row;
        }
        System.out.println("Station 2 Red drive, zero inventory Pollen x1 and x4, A hold and grades passed");
        var nectar=ShotPlanner.Ball.NECTAR;
        var n=planner.solve(nectar,r.side,here.x(),here.y(),90);
        var trim=new ShotAdjust(nectar);
        trim.update(0,0,0,true,n,aim.turretDeg,105);
        assert trim.active() && ShotRoute.reachable(trim.apply(n),105);
        assert trim.updateRPM(n,1) && adjust.apply(base).rpm==3035;
        assert r.hasShotLoad(ShotRoute.Phase.CHUTE,nectar,1,false);
        assert r.hasShotLoad(ShotRoute.Phase.READY,nectar,0,true);
        assert !r.hasShotLoad(ShotRoute.Phase.READY,nectar,0,false);
        assert !r.hasShotLoad(ShotRoute.Phase.CHUTE,nectar,4,false);
        planner.setupTrial(r.side,nectar,trim.apply(n));
        var plan=planner.planForLoad(r.side,60,24,90,0,1);
        assert plan.valid && !plan.pollen.valid && plan.nectar.valid && plan.nectar.rpm==n.rpm+5;
        assert !planner.planForLoad(r.side,60,24,90,1,0).valid;
        planner.setupTrial(null,null,null);
        log.begin(r,1,nectar,here,trim.apply(n),6000,12.5,aim.turretDeg,true,n,true,1);
        assert log.frameFolder().getParentFile().getName().equals("NECTAR");
        log.sample(7200,here,true,2950,n.turretDeg,12,1);
        log.finish(7800,Result.PENDING);
        android.util.AtomicFile.fail=true;
        log.grade(Result.LEFT,0);
        assert log.error!=null;
        android.util.AtomicFile.fail=false;
        log.save();
        assert log.error==null;
        log.begin(r,1,lane,here,aim,9000,12.5,n.turretDeg,true,base,true,1);
        log.finish(9100,Result.ABORTED);
        var all=Files.readAllLines(log.file.toPath());
        var pollenRows=Files.readAllLines(log.laneFile(lane).toPath());
        var nectarRows=Files.readAllLines(log.laneFile(nectar).toPath());
        assert all.size()==5 && pollenRows.size()==4 && nectarRows.size()==2;
        assert all.get(3).equals(nectarRows.get(1)) && all.get(3).contains("/NECTAR/shot-3,")
                && all.get(3).contains(",2,NECTAR,") && all.get(3).endsWith(",1,,LEFT");
        for(int i=1;i<4;i++) assert pollenRows.get(i).contains(",2,POLLEN,")
                && pollenRows.get(i).contains("/POLLEN/shot-") && !pollenRows.get(i).contains("NECTAR");
        assert pollenRows.get(3).equals(all.get(4)) && all.get(4).endsWith(",ABORTED");
        assert !log.canScore(lane);
        log.begin(r,1,nectar,here,trim.apply(n),10000,12.5,n.turretDeg,false,n,true,1);
        log.sample(11000,here,true,2950,n.turretDeg,12,1);
        log.finish(12000,Result.PENDING);
        assert log.canScore(nectar) && !log.canScore(lane) && log.lastHits()==-1;
        for(int i=1;i<=3;i++) log.recordHits(nectar,false);
        assert log.hits(nectar)==3 && log.hits(lane)==0 && log.lastHits()==3;
        var three=Files.readAllLines(log.laneFile(nectar).toPath()).get(2);
        assert three.endsWith(",1,3,VOLLEY") && three.split(",",-1).length==52;
        assert Files.readAllLines(log.file.toPath()).get(5).equals(three);
        log.recordHits(nectar,false);
        assert log.hits(nectar)==0 && log.lastHits()==0;
        log.recordHits(nectar,true);
        assert log.lastHits()==-1 && Files.readAllLines(log.file.toPath()).get(5).endsWith(",1,,NO_FEED");
        log.recordHits(nectar,false);
        log.begin(r,1,lane,here,aim,13000,12.5,n.turretDeg,false,base,true,4);
        log.sample(14000,here,true,3035,aim.turretDeg,12,1);
        log.finish(15000,Result.PENDING);
        log.recordHits(lane,false);
        log.recordHits(lane,false);
        assert log.hits(lane)==2 && log.hits(nectar)==1 && log.scoreLimit()==4;
        log.recordHits(lane,false);
        log.recordHits(lane,false);
        assert log.lastHits()==4 && Files.readAllLines(log.file.toPath()).get(6).endsWith(",4,4,VOLLEY");
        log.begin(r,1,nectar,here,trim.apply(n),16000,12.5,n.turretDeg,false,n,true,1);
        log.sample(17000,here,true,2950,n.turretDeg,12,1);
        log.finish(18000,Result.TIMEOUT);
        log.recordHits(nectar,false);
        assert log.hits(nectar)==2 && Files.readAllLines(log.file.toPath()).get(7).endsWith(",1,1,TIMEOUT");
        System.out.println("Optional hits, correction, timeout, totals and lane isolation passed");
        System.out.printf("Nectar at station 2 %.2f deg, %.1f hood, %.0f RPM. Lane files, grades, retry and frames passed%n",
                n.turretDeg,n.hoodDeg,n.rpm);
    }

    static void checkPreloads() {
        checkRedDrive();
        checkChute();
        PreloadTrial manual = new PreloadTrial();
        assert !manual.requestReadyShot(ShotPlanner.Ball.POLLEN,0,true,0,0,90,true,false);
        assert !manual.requestReadyShot(ShotPlanner.Ball.POLLEN,750,true,0,0,90,true,false) && manual.ready();
        assert !manual.requestReadyShot(ShotPlanner.Ball.POLLEN,800,true,0,0,90,false,true) && manual.holding();
        assert !manual.requestReadyShot(ShotPlanner.Ball.POLLEN,850,true,0,0,90,true,false) && manual.count()==0;
        assert !manual.requestReadyShot(ShotPlanner.Ball.POLLEN,900,true,0,0,90,false,true);
        assert !manual.requestReadyShot(ShotPlanner.Ball.POLLEN,1900,true,0,0,91,false,true) && !manual.holding();
        assert !manual.requestReadyShot(ShotPlanner.Ball.POLLEN,2900,true,0,0,91,false,true);
        assert !manual.requestReadyShot(ShotPlanner.Ball.POLLEN,3000,true,0,0,91,true,false);
        assert !manual.requestReadyShot(ShotPlanner.Ball.POLLEN,3020,true,0,0,91,false,true);
        assert !manual.requestReadyShot(ShotPlanner.Ball.POLLEN,4019,true,0,0,91,false,true) && manual.count()==0;
        assert manual.requestReadyShot(ShotPlanner.Ball.POLLEN,4020,true,0,0,91,false,true) && manual.volley();
        manual.confirm();
        assert !manual.requestReadyShot(ShotPlanner.Ball.POLLEN,5020,true,0,0,91,false,true);
        manual.clear();
        assert !manual.requestReadyShot(ShotPlanner.Ball.POLLEN,6000,true,0,0,91,true,false);
        assert !manual.requestReadyShot(ShotPlanner.Ball.POLLEN,6800,true,0,0,91,true,false);
        assert manual.select(ShotRoute.DOWN) && !manual.ready() && manual.count()==1;
        assert !manual.requestReadyShot(ShotPlanner.Ball.POLLEN,7900,true,0,0,91,false,true) && manual.count()==1;
        System.out.println("Manual READY four without inventory, tap cancel, belt movement, no repeat and single selection passed");
        var nectarLane=ShotPlanner.Ball.NECTAR;
        for (ShotRoute station : new ShotRoute[]{new ShotRoute(false), ShotRoute.redDrive()}) {
            var single=new PreloadTrial();
            assert !single.requestReadyShot(nectarLane,0,true,0,0,44,true,false);
            assert !single.requestReadyShot(nectarLane,750,true,0,0,44,true,false) && single.ready();
            assert !single.requestReadyShot(nectarLane,800,true,0,0,44,false,true);
            assert !single.requestReadyShot(nectarLane,1000,true,0,0,44,true,false) && single.count()==0;
            assert !single.requestReadyShot(nectarLane,62900,true,0,0,44,false,true);
            assert !single.requestReadyShot(nectarLane,63899,true,0,0,44,false,true);
            assert single.requestReadyShot(nectarLane,63900,true,0,0,44,false,true);
            assert single.count()==1 && !single.volley();
            assert station.hasShotLoad(ShotRoute.Phase.CHUTE,nectarLane,single.count(),false);
            single.confirm();
            assert !single.requestReadyShot(nectarLane,67746,true,0,0,44,false,true);
            single.clear();
            assert !single.requestReadyShot(nectarLane,68000,true,0,0,44,false,true);
            assert !single.requestReadyShot(nectarLane,70000,true,0,0,44,false,true);
            assert single.count()==0;
        }
        System.out.println("Nectar READY 4.8 s hold replay, zero inventory, single only, release and no repeat passed");
        PreloadTrial.PostShotReverse reverse = new PreloadTrial.PostShotReverse();
        for (boolean blue : new boolean[]{false,true}) {
            ShotRoute station = new ShotRoute(blue);
            assert !station.settled(-1,station.start,true,0);
            assert station.settled(-1,station.start,true,350);
            assert !station.settled(-1,new Pose(60,24,Math.PI/2),true,400);
            assert station.canReverse(ShotRoute.Phase.STOPPED);
            assert station.canReverse(ShotRoute.Phase.READY);
            assert station.canReverse(ShotRoute.Phase.GRADE);
            assert !station.canReverse(ShotRoute.Phase.CHUTE);
            assert !station.canReverse(ShotRoute.Phase.FIRING);
            assert !station.intakeHeld(ShotRoute.Y) && station.intakeHeld(ShotRoute.X);
            assert !station.intakeHeld(ShotRoute.Y | ShotRoute.X);
            ShotRoute moving = new ShotRoute(blue,false,48,16);
            assert moving.intakeHeld(ShotRoute.Y) && !moving.intakeHeld(ShotRoute.X);
            for (var phase : ShotRoute.Phase.values()) assert !moving.canReverse(phase);
        }
        var pollenWheel=ShotPlanner.Ball.POLLEN;
        var nectarWheel=ShotPlanner.Ball.NECTAR;
        assert !reverse.wheelsSafe(pollenWheel,-20,0) && !reverse.wheelsSafe(nectarWheel,0,-20);
        assert reverse.update(true,true,reverse.wheelsSafe(pollenWheel,0,0));
        assert reverse.wheelsSafe(pollenWheel,-50,0) && reverse.wheelsSafe(nectarWheel,0,-50);
        assert !reverse.wheelsSafe(pollenWheel,50,0) && !reverse.wheelsSafe(nectarWheel,0,50);
        assert !reverse.wheelsSafe(pollenWheel,0,-10) && !reverse.wheelsSafe(nectarWheel,-10,0);
        reverse.cancel();
        assert !reverse.update(true,true,false);
        assert !reverse.update(false,true,true);
        assert reverse.update(true,true,true);
        for(int i=0;i<10000;i++) assert reverse.update(false,true,reverse.wheelsSafe(nectarWheel,0,-120));
        assert !reverse.update(false,false,true);
        assert reverse.update(true,true,true);
        assert !reverse.update(false,true,false);
        assert !reverse.update(false,true,true);
        assert reverse.update(true,true,true);
        reverse.cancel();
        assert !reverse.running() && !reverse.update(false,true,true);
        PreloadTrial repeat = new PreloadTrial();
        assert repeat.select(ShotRoute.DOWN);
        repeat.confirm();
        repeat.rememberLoad(pollenWheel);
        repeat.clear();
        assert repeat.repeatCount(pollenWheel)==1 && repeat.repeatCount(nectarWheel)==1;
        assert !repeat.requestReadyShot(pollenWheel,0,true,0,0,0,true,false);
        assert !repeat.requestReadyShot(pollenWheel,750,true,0,0,0,true,false);
        assert !repeat.requestReadyShot(pollenWheel,800,true,0,0,0,false,true);
        assert repeat.requestReadyShot(pollenWheel,1800,true,0,0,0,false,true) && repeat.count()==1;
        repeat.resetLoad();
        assert repeat.repeatCount(pollenWheel)==4 && repeat.repeatCount(nectarWheel)==1;
        System.out.println("Continuous Y, release, loss of eligibility, cancellation and same load repeat passed");
        PreloadTrial p = new PreloadTrial();
        assert !p.select(ShotRoute.X) && !p.confirmed();
        assert !p.select(ShotRoute.DOWN | ShotRoute.X);
        assert p.select(ShotRoute.DOWN) && p.count() == 1 && !p.confirmed();
        p.confirm();
        assert p.confirmed() && !p.volley();
        assert p.shotDeadline(1000)==13500 && p.deadlineResult(false)==Result.TIMEOUT;
        assert !p.select(ShotRoute.UP) && p.count() == 1;
        assert p.grade(ShotRoute.X) == Result.HIT;
        p.clear();
        assert !p.confirmed() && p.count() == 0;
        assert p.select(ShotRoute.UP) && p.volley();
        p.confirm();
        long deadline=p.shotDeadline(22782);
        assert deadline==30782 && p.deadlineResult(true)==Result.TIMEOUT;
        p.trackFeed(22782,false);
        p.trackFeed(25327,true);
        assert deadline-25327==5455;
        p.trackFeed(25953,false);
        p.trackFeed(26256,true);
        p.trackFeed(deadline,false);
        assert p.poweredMs()==5152 && p.deadlineResult(false)==Result.PENDING;
        assert p.grade(ShotRoute.Y) == null;
        for(int i=0;i<6;i++) assert p.grade(ShotRoute.UP)==null;
        assert p.hits()==4 && p.grade(ShotRoute.DOWN)==null;
        assert p.hits()==3 && p.grade(ShotRoute.X)==Result.VOLLEY;
        assert p.grade(ShotRoute.BACK)==Result.NO_FEED;
        p.clear();
        assert p.select(ShotRoute.UP) && p.hits()==0;
        p.confirm();
        assert !p.alignmentTimeout(0,false) && !p.alignmentTimeout(999,false);
        p.trackFeed(1000,true);
        p.trackFeed(1010,false);
        assert !p.alignmentTimeout(1050,false) && !p.alignmentTimeout(2049,false);
        assert !p.alignmentTimeout(2050,true);
        assert !p.alignmentTimeout(2100,false) && p.alignmentTimeout(3100,false);
        assert p.deadlineResult(false)==Result.PENDING && p.poweredMs()==10;
        p.clear();
        assert p.select(ShotRoute.UP);
        p.confirm();
        assert !p.beltStalled(-188);
        p.trackFeed(100,true); assert !p.beltStalled(-188);
        p.trackFeed(300,true); assert !p.beltStalled(-138);
        p.trackFeed(800,false); assert !p.beltStalled(-113);
        p.trackFeed(2800,true); assert !p.beltStalled(-132);
        p.trackFeed(3299,true); assert !p.beltStalled(-100);
        p.trackFeed(3300,true); assert p.beltStalled(-100);
        System.out.println("8 s total, 5.455 s after spin-up, grade, timeout, single and stall checks passed");
        p.clear();
        p.trackFeed(7100,true);
        assert p.poweredMs()==0 && !p.confirmed();
        assert p.select(ShotRoute.UP);
        p.confirm();
        assert !p.allowResettle(100,false,true);
        p.trackFeed(200,true);
        assert p.allowResettle(1670,false,true) && p.paused();
        p.trackFeed(1670,false);
        assert p.allowResettle(2050,true,true) && !p.paused();
        assert !p.allowResettle(2060,false,false);
        assert p.allowResettle(2100,false,true);
        assert !p.allowResettle(3100,true,true);
        p.clear();
        assert p.select(ShotRoute.DOWN);
        p.confirm();
        assert !p.allowResettle(3400,false,true);
        p.clear();
        System.out.println("Four-ball timing and brief stop recovery passed");
        System.out.println("One and four preload selection, clear, feed caps and grading passed");
    }
    public static void main(String[] args) throws Exception {
        checkPreloads();
        checkDrivePollen();
        checkTurret();
        checkAdjust();
        ShotRoute fixed = new ShotRoute(false);
        ShotPlanner red = new ShotPlanner(fixed.alliance);
        assert fixed.fixed && fixed.stops.length==1 && fixed.inside(fixed.start);
        assert fixed.start.x()==48 && fixed.start.y()==24 && fixed.start.heading()==Math.PI/2;
        assert !fixed.inside(new Pose(50,24,Math.PI/2)) && !fixed.inside(new Pose(48,24,Math.toRadians(94)));
        assert !fixed.settled(0,fixed.start,true,0) && fixed.settled(0,fixed.start,true,350);
        assert red.inHiveZone(fixed.side,48,24);
        var match = new org.firstinspires.ftc.teamcode.field.RedStations.Selector(0);
        assert match.number()==0 && !match.update(true,false);
        match.update(false,false);
        assert match.update(false,true) && match.number()==1;
        match.update(false,false);
        assert match.update(true,false) && match.number()==0;
        var pick = new org.firstinspires.ftc.teamcode.field.RedStations.Selector(5);
        assert pick.number()==5 && pick.size()==14;
        assert pick.update(false,true) && pick.number()==6;
        assert !pick.update(false,true) && !pick.update(false,false);
        assert !pick.update(true,true) && !pick.update(false,false);
        for (int k=0;k<16;k++) { pick.update(true,false); pick.update(false,false); }
        assert pick.number()==1;
        var guidedStops = ShotRoute.redDrive().stops;
        for (int k=1;k<=14;k++) {
            var sr = new ShotRoute(false,pick.number());
            assert sr.stationNumber(0)==k && sr.fixed && !sr.guided && sr.stops.length==1;
            assert sr.inside(guidedStops[k-1]) && red.inHiveZone(sr.side,sr.start.x(),sr.start.y());
            for (var phase : ShotRoute.Phase.values()) assert !sr.driveEnabled(phase);
            for (var ball : ShotPlanner.Ball.values()) {
                var model=red.solve(ball,sr.side,sr.start.x(),sr.start.y(),90);
                var manual=new ShotAdjust(ball);
                manual.stationTrial(model,k,true);
                var trial=manual.apply(model);
                boolean isP=ball==ShotPlanner.Ball.POLLEN;
                if (k==2) assert trial.rpm==(isP?3010:3160) && trial.hoodDeg==(isP?70:72);
                if (k==4) assert trial.rpm==(isP?3145:3120.82) && trial.hoodDeg==(isP?66:73);
                if (k>=5) {
                    assert manual.active() && ShotRoute.reachable(trial,105);
                    assert Math.abs(trial.turretDeg-model.turretDeg)<25;
                    if (k==5) assert trial.rpm==(isP?3080:3200) && trial.hoodDeg==(isP?67:71);
                    System.out.printf("Estimate %d %s %.0f %.1f %+.2f%n",k,ball,trial.rpm,trial.hoodDeg,trial.turretDeg);
                }
                if (k==3) {
                    assert trial.rpm==(isP?3090:3030) && trial.hoodDeg==(isP?65:67.5);
                    assert Math.abs(trial.turretDeg-(isP?-49.99:-39.24))<.001 && ShotRoute.reachable(trial,105);
                }
            }
            pick.update(false,true); pick.update(false,false);
        }
        assert pick.number()==14;
        System.out.println("Main selector, 14 fixed poses, Red presets and drive disabled passed");
        ShotRoute second = new ShotRoute(false,2);
        assert second.fixed && second.practice && second.stops.length==1;
        assert second.start.x()==60 && second.start.y()==24 && second.start.heading()==Math.PI/2;
        assert fixed.stationNumber(0)==1 && second.stationNumber(0)==2;
        assert !second.inside(fixed.start) && !fixed.inside(second.start);
        assert second.inside(second.start) && red.inHiveZone(second.side,60,24);
        assert !second.settled(-1,second.start,true,0) && second.settled(0,second.start,true,350);
        var secondBase=red.solve(ShotPlanner.Ball.POLLEN,second.side,60,24,90);
        var secondPreset=new ShotAdjust(ShotPlanner.Ball.POLLEN);
        secondPreset.stationTrial(secondBase,second.stationNumber(0));
        var secondShot=secondPreset.apply(secondBase);
        var nb=red.solve(ShotPlanner.Ball.NECTAR,second.side,60,24,90);
        var na=new ShotAdjust(ShotPlanner.Ball.NECTAR);
        na.stationTrial(nb,2);
        var ns=na.apply(nb);
        assert na.active() && ShotRoute.reachable(ns,105) && ns.rpm%5==0;
        assert ns.hoodDeg==nb.hoodDeg-1 && Math.abs(ns.turretDeg-nb.turretDeg+8.20)<.001;
        System.out.printf("Red 2 Nectar turret %+.2f hood %.1f RPM %.1f%n",ns.turretDeg,ns.hoodDeg,ns.rpm);
        assert secondPreset.active() && ShotRoute.reachable(secondShot,105);
        assert secondShot.hoodDeg==70 && secondShot.rpm==3035 && secondShot.turretDeg<0;
        System.out.printf("Station 2 checks passed: %.2f deg, %.2f in, %.0f RPM, %.0f hood%n",
                secondShot.turretDeg,secondShot.rangeIn,secondShot.rpm,secondShot.hoodDeg);
        for (ShotPlanner.Ball lane : ShotPlanner.Ball.values()) {
            var shot=red.solve(lane,fixed.side,48,24,90);
            assert ShotRoute.reachable(shot,105);
            var preset = new ShotAdjust(lane);
            preset.stationTrial(shot,fixed.stationNumber(0));
            if (lane == ShotPlanner.Ball.POLLEN) {
                var nextTrial = preset.apply(shot);
                assert nextTrial.hoodDeg == 72 && nextTrial.rpm==3245;
                assert nextTrial.turretDeg==28.4;
                assert preset.updateRPM(shot,1) && preset.apply(shot).rpm==3250;
                assert preset.updateRPM(shot,-1) && preset.apply(shot).rpm==3245;
                assert preset.updateRPM(shot,-1) && preset.apply(shot).rpm==3240;
                assert preset.apply(shot).hoodDeg==72;
                System.out.println("Red (48,24,90) 72 deg 3245 RPM +28.4 preset and 5 RPM adjustments passed");
                preset.clear();
                assert preset.apply(shot).rpm==shot.rpm;
            } else {
                var approved=preset.apply(shot);
                assert preset.active() && approved.rpm==3200.30 && approved.hoodDeg==71 && approved.turretDeg==20.14;
                assert ShotRoute.reachable(approved,105);
                var check=new ShotAdjust(lane);
                check.update(278927,0,-1,false,null,20.14,105);
                assert check.active() && check.hood()!=approved.hoodDeg;
                assert !fixed.hasShotLoad(ShotRoute.Phase.STOPPED,lane,1,true);
                assert !fixed.driveEnabled(ShotRoute.Phase.STOPPED);
                preset.release();
                check.clear();
                assert preset.apply(shot).rpm==3200.30 && preset.apply(shot).hoodDeg==71;
                assert preset.updateRPM(shot,1) && preset.apply(shot).rpm==3205.30;
                preset.stationTrial(shot,3);
                assert !preset.active();
                System.out.println("Red Nectar 3200.30 RPM, 71 hood, +20.14 turret, isolated servo check, STOPPED lock and station 3 isolation passed");
            }
            System.out.printf("Fixed red %s turret %+.2f hood %.1f RPM %.1f%n",lane,shot.turretDeg,shot.hoodDeg,shot.rpm);
            red.setupTrial(fixed.side,lane,shot);
            assert red.planForLoad(fixed.side,48,24,90,lane==ShotPlanner.Ball.POLLEN?1:0,lane==ShotPlanner.Ball.NECTAR?1:0).valid;
        }
        int shots=checkPractice(false,ShotRoute.INTAKE_LEFT_IN,ShotRoute.WALL_TO_CENTER_IN)
                +checkPractice(true,ShotRoute.INTAKE_LEFT_IN,ShotRoute.WALL_TO_CENTER_IN)
                +checkPractice(false,7.56,11.18)+checkPractice(true,7.56,11.18);
        for (boolean blue : new boolean[]{false,true}) for (boolean scoring : new boolean[]{false,true}) {
            ShotRoute route = new ShotRoute(blue, scoring, blue ? 96 : 48, scoring ? 128 : 16);
            ShotPlanner p = new ShotPlanner(route.alliance);
            for (int i = 0; i < route.stops.length; i++) {
                Pose point = route.stops[i];
                assert p.inHiveZone(route.side, point.x(), point.y());
                assert !route.settled(i, point, false, 1);
                assert !route.settled(i, point, true, 2);
                assert !route.settled(i, point, true, 351);
                assert route.settled(i, point, true, 352);
                assert !route.settled(i, route.start, true, 353);
                for (ShotPlanner.Ball b : ShotPlanner.Ball.values()) {
                    ShotPlanner.Shot s = p.solve(b, route.side, point.x(), point.y(), Math.toDegrees(point.heading()));
                    assert s.valid && s.rpm > 0 && s.rpm < 6500 && s.hoodDeg <= 80 && s.hoodDeg >= 55
                            && Math.abs(s.turretDeg) <= 105;
                    shots++;
                }
            }
        }
        Result[] outcomes = {Result.HIT,Result.MISS,Result.HIGH,Result.LOW,Result.LEFT,Result.RIGHT,Result.NO_FEED};
        for(int i=0; i<outcomes.length; i++) assert ShotRoute.grade(1<<i) == outcomes[i];
        assert ShotRoute.grade(0)==null && ShotRoute.grade(3)==null && ShotRoute.grade(128)==null;
        ShotRoute route = new ShotRoute(false,false,48,16);
        ShotPlanner p = new ShotPlanner(route.alliance);
        Pose pose = route.stops[1];
        ShotPlanner.Ball b = ShotPlanner.Ball.NECTAR;
        ShotPlanner.Shot s = p.solve(b,route.side,pose.x(),pose.y(),90);
        var tune = new ShotAdjust(b);
        tune.update(25,-1,-1,false,s,0,105);
        var chosen = tune.apply(s);
        p.setupTrial(route.side,b,chosen);
        var trial = p.planForLoad(route.side,pose.x(),pose.y(),90,0,1);
        assert trial.valid && trial.nectar.turretDeg==s.turretDeg-.5;
        assert trial.nectar.hoodDeg==s.hoodDeg+.5 && trial.nectar.rpm==s.rpm;
        assert !p.planForLoad(route.side,pose.x(),pose.y(),90,1,0).valid;
        assert !p.planForLoad(route.side,pose.x(),pose.y(),90,1,1).valid;
        assert !p.planForLoad(route.side,0,0,90,0,1).valid;
        p.setupTrial(null,null,null);
        assert p.planForLoad(route.side,pose.x(),pose.y(),90,0,1).nectar.turretDeg==s.turretDeg;
        ShotLog log = new ShotLog();
        log.camera(19,69.5,"34/-12.71/0.100");
        log.direction(1,1500,15,15.25,-347,0.416,true);
        log.direction(2,1500,0,0,0,0.39335,true);
        log.saveChecks();
        File check = new File(log.file.getParentFile(),log.file.getName().replace("Route-", "Check-"));
        assert Files.readAllLines(check.toPath()).get(1).endsWith(",15.00,15.250,0.250,-347,0.416000,true,19,69.5,34/-12.71/0.100");
        assert Files.readAllLines(check.toPath()).get(2).endsWith("true,,,");
        assert !log.file.exists();
        var baseline = new ShotPlanner.Shot(true,s.turretDeg-1,s.hoodDeg+.5,s.rpm,s.rangeIn,s.bearingDeg,s.confidencePct);
        log.begin(route,1,b,pose,s,0,13,0,true,baseline,true,1);
        checkFrames(log.frameFolder());
        log.sample(10,pose,false,1800,39,12.6,1);
        assert log.awaitingFeed();
        log.camera(5,63.41,"34/-18.673/8.378 35/-13.758/7.567");
        log.sample(20,pose,true,2900,41,12.4,1);
        assert !log.awaitingFeed();
        log.sample(30,pose,true,2600,42,12.3,1);
        log.finish(40,Result.PENDING);
        assert Files.readAllLines(log.file.toPath()).get(1).endsWith(",PENDING");
        log.grade(Result.RIGHT,0);
        log.begin(route,1,b,pose,s,50,12.8,0,false,s,false,0);
        android.util.AtomicFile.fail = true;
        log.finish(60,Result.ABORTED);
        assert log.error != null;
        assert Files.readAllLines(log.file.toPath()).size()==2;
        android.util.AtomicFile.fail = false;
        log.save();
        assert log.error == null;
        List<String> lines=Files.readAllLines(log.file.toPath());
        assert lines.size()==3 && log.count()==2;
        for (String line:lines) assert line.split(",",-1).length==52 : line;
        assert lines.get(1).contains(",MANUAL,") && lines.get(1).contains(",-0.50,1.00,");
        assert lines.get(2).contains(",AUTO,") && lines.get(2).contains(",0.00,0.00,") && lines.get(2).contains(",,,,CW,");
        assert lines.get(1).contains(",5,63.4,34/-18.673/8.378 35/-13.758/7.567,CW,");
        assert !lines.get(2).contains("34/");
        assert ShotLog.nextSession(log.file.getParentFile(), 200) == Long.parseLong(lines.get(1).split(",")[0])+1;
        assert lines.get(1).contains(",41.00,2900.0,2600.0,13.000,12.400,12.300,20,20,FIELD,");
        assert lines.get(1).contains(",CW,Route-");
        assert lines.get(1).endsWith("/shot-1,1,0.39,1,,RIGHT");
        assert lines.get(2).contains(",-1,-1,FIELD,") && lines.get(2).endsWith(",0,,ABORTED");
        log.begin(route,1,b,pose,s,90,12.8,0,false,s,false,4);
        log.sample(100,pose,true,3000,41,12.4,1);
        log.sample(120,pose,false,2743,41,12.2,1);
        log.finish(200,Result.PENDING);
        log.grade(Result.VOLLEY,3);
        String volley=Files.readAllLines(log.file.toPath()).get(3);
        assert volley.endsWith(",4,3,VOLLEY") && volley.split(",",-1).length==52;
        assert volley.contains(",3000.0,2743.0,");
        System.out.println(shots+" solver checks, settling, labels, CSV and retry passed");
    }
}
