package org.firstinspires.ftc.teamcode.robot;

import java.io.File;
import java.nio.file.Files;
import java.util.List;

/** Run on a laptop with the pure Java RunLog class and -ea. */
public class RunLogChecks {
    public static void main(String[] args) throws Exception {
        if (!RunLogChecks.class.desiredAssertionStatus()) throw new AssertionError("Use -ea");
        File dir = Files.createTempDirectory("rr-check").toFile();
        File other = new File(dir, "keep.log");
        assert other.createNewFile();
        for (int i=0; i<24; i++) assert new File(dir,"RR-123-Test-" + i + ".log").createNewFile();
        RunLog run = new RunLog(dir, "FlowerIntakeTest");
        run.record("BUTTON pad=1 key=X down=true");
        run.record("SCOOP state=DOWN cmd=0.164");
        run.record("Flower/DOWN gateCmd=closed P=0 N=0");
        run.record("BUTTON pad=1 key=X down=false");
        run.record("SCOOP state=REST cmd=0.06");
        run.close();
        assert run.error == null && other.exists() && dir.list().length == 25;
        File file = dir.listFiles((d,n) -> n.contains("FlowerIntakeTest"))[0];
        List<String> lines = Files.readAllLines(file.toPath());
        assert lines.size() == 7 && lines.get(0).contains("START mode=FlowerIntakeTest");
        assert lines.get(6).endsWith("STOP dropped=0");
        RunLog broken = new RunLog(other, "BadStorage");
        broken.record("test");
        broken.close();
        assert broken.error != null;
        System.out.println(file);
    }
}
