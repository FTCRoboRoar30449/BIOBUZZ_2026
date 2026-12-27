package org.firstinspires.ftc.teamcode.robot;

import java.io.File;
import java.nio.file.Files;
import java.nio.charset.StandardCharsets;

/** Desktop-only storage replay. Run as a standalone program with -ea. */
public final class AdaptivePracticeLogTest {
    private static void await(AdaptivePracticeLog log, int attempt) throws InterruptedException {
        long until = System.nanoTime() + 15_000_000_000L;
        while (log.error == null && (!log.ready || log.savedAttempt < attempt) && System.nanoTime() < until)
            Thread.sleep(5);
        assert log.error == null && log.ready && log.savedAttempt == attempt : log.status();
    }

    private static String read(File dir, String file) throws Exception {
        return new String(Files.readAllBytes(new File(dir, file).toPath()), StandardCharsets.UTF_8);
    }

    private static AdaptiveShotModel snapshot(int revision) {
        AdaptiveShotModel model=new AdaptiveShotModel();
        model.revision=revision;
        return model;
    }

    public static void main(String[] args) throws Exception {
        File dir = Files.createTempDirectory("adaptive-log-test").toFile();
        AdaptiveModelStore store = new AdaptiveModelStore(dir);
        assert store.load(false) == null && store.load(true) == null;
        AdaptivePracticeLog log = new AdaptivePracticeLog(dir, "{}", "ADAPTIVE");
        await(log, 0);
        String block = new String(new char[20000]).replace('\0','a');
        for (int i=0; i<1000; i++) log.row("telemetry", i + "," + block);
        log.row("events", "7000,1,example,made");
        log.row("exit_evidence","7000,1,100,2,2,500,1,0,1000,0,3200,0,3200,NaN,NaN,6,7,12,0,1,0,2,0,1,10,50,90");
        log.commitModel(1, snapshot(1));
        await(log, 1);
        File session = new File(dir,log.id);
        assert new File(session,"telemetry-001.csv").length() <= 16 * 1024 * 1024;
        assert new File(session,"telemetry-002.csv").length() > 100;
        assert read(session, "metadata.json").contains("\"savedAttempt\":1");
        assert read(session, "events.csv").contains("7000,1,example,made");
        assert read(session,"exit_evidence.csv").contains("p_l_mm,p_r_mm,n_l_mm,n_r_mm");
        assert read(session,"exit_evidence.csv").contains("7000,1,100,2,2,500");
        assert store.load(true).equals("{}") && store.load(false).equals(snapshot(1).toJson());
        log.commitModel(2, snapshot(2));
        await(log, 2);
        log.close();
        assert log.error == null : log.status();
        assert store.load(true).equals(snapshot(1).toJson());
        assert read(session,"model-end.json").equals(store.load(false));
        AdaptivePracticeLog base = new AdaptivePracticeLog(dir, "{}", "BASELINE");
        await(base, 0);
        base.commitModel(1, snapshot(3));
        await(base, 1);
        base.close();
        assert store.load(false).equals(snapshot(2).toJson());
        assert store.load(true).equals(snapshot(1).toJson());
        AdaptiveModelStore.write(new File(dir, "current.json"), "bad");
        AdaptivePracticeLog rollback = new AdaptivePracticeLog(dir,store.load(true),"PREVIOUS");
        await(rollback, 0);
        rollback.commitModel(1, snapshot(4));
        rollback.close();
        assert rollback.savedAttempt == 1 && rollback.error == null : rollback.status();
        assert store.load(false).equals(snapshot(4).toJson()) && store.load(true).equals(snapshot(1).toJson());
        AdaptivePracticeLog bad = new AdaptivePracticeLog(new File(dir,"current.json"),"{}","ADAPTIVE");
        bad.close();
        assert bad.error != null && !bad.ready;
        System.out.println("Adaptive journal rotation, flush, rollback, baseline isolation and failure passed");
    }
}
