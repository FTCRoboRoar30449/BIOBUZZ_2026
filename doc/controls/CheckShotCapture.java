package org.firstinspires.ftc.teamcode.calibration;

import java.io.File;
import java.nio.file.Files;
import java.util.Arrays;
import org.firstinspires.ftc.teamcode.robot.ShotPlanner;

/** Standalone JVM checks. Compile alongside the current calibration classes. */
public final class CheckShotCapture {
    private static ShotPlanner.Shot shot(double rpm) {
        return new ShotPlanner.Shot(true, 15, 73, rpm, 30, 75, 95);
    }

    private static void trims() {
        ShotAdjust p = new ShotAdjust(ShotPlanner.Ball.POLLEN);
        ShotAdjust n = new ShotAdjust(ShotPlanner.Ball.NECTAR);
        ShotPlanner.Shot base = shot(3000);
        ShotPlanner.Shot invalid = new ShotPlanner.Shot(false,0,0,0,0,0,0);
        assert !p.updateRPM(null,1) && !p.updateRPM(invalid,1);
        assert !p.updateRPM(shot(Double.NaN),1) && !p.updateRPM(shot(3600),-1);
        assert !p.updateRPM(shot(2499),1) && !p.updateRPM(shot(3496),1);
        assert !p.active() && p.rpmDelta()==0;
        assert p.updateRPM(base,1) && p.active() && p.rpmDelta()==5;
        assert p.hood()==73 && p.turret()==15;
        assert p.apply(base).rpm==3005 && !p.apply(shot(3496)).valid;
        p.update(1000,1,-1,false,base,0,105);
        assert p.apply(base).rpm==3005 && p.hood()==73.5 && p.turret()==15.5;
        for(int i=0; i<59; ++i) assert p.updateRPM(base,1);
        assert p.rpmDelta()==300 && !p.updateRPM(base,1);
        assert p.hood()==73.5 && p.turret()==15.5 && !p.apply(invalid).valid;
        for(int i=0; i<120; ++i) assert p.updateRPM(base,-1);
        assert p.rpmDelta()==-300 && !p.updateRPM(base,-1);
        assert !n.active() && n.apply(base)==base;
        p.update(2000,0,0,true,base,0,105);
        assert p.rpmDelta()==0 && p.apply(base).rpm==3000 && p.hood()==73 && p.turret()==15;
        assert p.updateRPM(base,-1);
        p.clear();
        assert !p.active() && p.rpmDelta()==0;
    }

    public static void main(String[] args) throws Exception {
        trims();
        File root = Files.createTempDirectory("shot-frames-").toFile();
        File folder = new File(root,"shot-1");
        ShotFrames frames = new ShotFrames(folder);
        byte[] data = new byte[256];
        for(int i=0; i<1000; i+=40) {
            data[0]=(byte)(i/40);
            assert frames.receive(data,data.length,i);
        }
        assert !folder.exists();
        frames.feeding(1000);
        frames.feeding(1500);
        for(int i=1000;i<2800;i+=40) assert frames.receive(data,data.length,i);
        assert !frames.receive(data,data.length,2800);
        assert !frames.receive(data,data.length,2801);
        frames.saveAim();
        assert folder.list().length==56 : Arrays.toString(folder.list());
        for(int i=-400;i<=1800;i+=40){
            File f=new File(folder,"feed_"+i+"ms.jpg");
            assert f.isFile() && f.length()==data.length;
            if(i<0) assert Files.readAllBytes(f.toPath())[0]==(i+1000)/40;
        }
        frames.close();
        assert !frames.receive(data,data.length,3000);
        folder=new File(root,"shot-2");
        frames=new ShotFrames(folder);
        byte[] large = new byte[512*1024];
        for(int i=0;i<10;++i) assert frames.receive(large,large.length,i);
        frames.feeding(10);
        frames.saveAim();
        assert folder.list().length==4;
        assert new File(folder,"feed_-4ms.jpg").isFile();
        folder=new File(root,"shot-3");
        frames=new ShotFrames(folder);
        assert frames.receive(data,data.length,1);
        frames.feeding(500);
        frames.saveAim();
        assert !folder.exists();
        frames.close();
        assert !frames.recording() && !frames.receive(data,data.length,501);
        assert !folder.exists();
        frames=new ShotFrames(folder);
        frames.feeding(1000);
        frames.extendVolley(6500);
        assert frames.receive(data,data.length,8200);
        assert !frames.receive(data,data.length,8301);
        assert new File(folder,"feed_7200ms.jpg").isFile();
        System.out.println("Shot capture, rolling history, feed time, cancellation and RPM trim checks passed");
    }
}
