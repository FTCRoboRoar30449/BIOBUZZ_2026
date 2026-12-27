package org.firstinspires.ftc.teamcode.robot;
import java.nio.file.*;
public class CheckRunCapacity {
 public static void main(String[] args)throws Exception {
  HiveTestLog h=new HiveTestLog(null,null);
  assert h.frameDue(0,true,"empty",true);
  assert !h.frameDue(1999,true,"empty",true);
  assert h.frameDue(2000,true,"empty",true);
  assert h.frameDue(2001,true,"empty",false);
  assert h.frameDue(2002,true,"aim",false);
  assert !h.frameDue(2076,true,"aim",false);
  assert h.frameDue(2077,true,"aim",false);
  assert h.frameDue(2078,false,"off",false);
  int mb=1024*1024;
  assert RunLog.capacity("TeleopTuned_RED",47L*mb)==4*mb;
  assert RunLog.capacity("Other",100L*mb)==4*mb;
  assert RunLog.capacity("TeleopTuned_RED",48L*mb)==16*mb;
  Path dir=Files.createTempDirectory("rr-check");
  RunLog log=new RunLog(dir.toFile(),"TeleopTuned_RED");
  String sample="a".repeat(1024);
  for(int i=0;i<16600;i++){
   log.record(sample);
   if(i%32==0)Thread.sleep(3);
   if(i==6000)assert log.error==null;
  }
  log.close();
  Path p=Files.list(dir).findFirst().get();
  String s=Files.readString(p);
  assert s.contains("LIMIT dropped=0") : log.status();
  assert Files.size(p)>15*mb && Files.size(p)<16*mb+128;
  Files.delete(p);Files.delete(dir);
  System.out.println("Quiet, resume, active cadence, fallback, 16 MiB limit and zero drops passed");
 }
}
