package org.firstinspires.ftc.teamcode.robot;

import java.io.*;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.TimeUnit;

/** Practice-only session files. Never rotate older sessions or wait on storage in the control loop. */
final class PracticeLog {
    static final String SAMPLES = "attempt,ms,phase,x_in,y_in,heading_deg,speed_ips,turn_dps,volts,"
            + "p_rpm,p_target_rpm,n_rpm,n_target_rpm,p_ticks,n_ticks,p_hood_deg,n_hood_deg,"
            + "p_aim_deg,n_aim_deg,turret_cmd_deg,turret_encoder_deg,belt_ticks,belt_power,"
            + "p_bed,n_bed,gate_open,p_inventory,n_inventory,p_dip_count,n_dip_count,p_drop_tps,n_drop_tps,"
            + "feed_mask,plan,aim_model,reason";
    static final String SCORES = "attempt,lane,status,reason,initial,estimated_launched,launched,scored,"
            + "x_in,y_in,heading_deg,volts_start,volts_first_feed,volts_min,sag_v,"
            + "rpm_first_feed,rpm_min_feed,rpm_max_feed,largest_rpm_drop,feed_ms,elapsed_ms,dual_fed";
    static final String COMMANDS = "attempt,source,mode,x_in,y_in,heading_deg,volts,"
            + "p_hood_deg,p_rpm,p_turret_deg,n_hood_deg,n_rpm,n_turret_deg,shared_turret_deg";
    final String id;
    private final ArrayBlockingQueue<String> pending = new ArrayBlockingQueue<>(1024);
    private final Thread thread;
    volatile boolean ready;
    private volatile boolean closing;
    volatile String error;

    PracticeLog(File parent) {
        id = "Red-" + System.currentTimeMillis();
        thread = new Thread(() -> {
            try { write(new File(parent,id)); }
            catch (Exception e) { error = e.toString(); }
            finally { ready=false; }
        }, "Practice-CSV");
        thread.setDaemon(true);
        thread.start();
    }

    void sample(String row) { offer("S"+row); }
    void result(String row) { offer("R"+row); }
    void command(String row) { offer("C"+row); }
    private void offer(String row) {
        if (closing || error != null) return;
        if (!pending.offer(row)) error="CSV queue full. Stop and check storage.";
    }

    private void write(File dir) throws Exception {
        if (!dir.mkdirs() || dir.getUsableSpace()<32L*1024*1024) throw new IOException("Check practice storage");
        try (BufferedWriter samples=new BufferedWriter(new FileWriter(new File(dir,"samples.csv")));
             BufferedWriter results=new BufferedWriter(new FileWriter(new File(dir,"results.csv")));
             BufferedWriter commands=new BufferedWriter(new FileWriter(new File(dir,"commands.csv")))) {
            samples.write(SAMPLES+"\n"); results.write(SCORES+"\n");
            commands.write(COMMANDS+"\n");
            samples.flush(); results.flush(); commands.flush();
            ready=true;
            long next=0;
            while (!closing || !pending.isEmpty()) {
                String line=pending.poll(50,TimeUnit.MILLISECONDS);
                boolean result=line!=null && line.charAt(0)=='R';
                if (line!=null) {
                    BufferedWriter file=result?results:line.charAt(0)=='C'?commands:samples;
                    file.write(line,1,line.length()-1);
                    file.newLine();
                }
                long now=System.nanoTime()/1000000L;
                if (result || now>=next) {
                    samples.flush(); results.flush(); commands.flush();
                    next=now+500;
                    if (dir.getUsableSpace()<16L*1024*1024) throw new IOException("Low practice storage");
                }
            }
        }
    }

    void close() {
        closing=true;
        try { thread.join(600); }
        catch (InterruptedException e) { Thread.currentThread().interrupt(); }
    }
}
