$ErrorActionPreference = 'Stop'
$root = (Resolve-Path "$PSScriptRoot\..\..\BIOBUZZ_2026").Path
$classes = "$root\TeamCode\build\intermediates\javac\debug\compileDebugJavaWithJavac\classes"
$pkg = "$root\TeamCode\src\main\java\org\firstinspires\ftc\teamcode"
$jdk = 'C:\Program Files\Android\Android Studio\jbr\bin'
$jar = (Get-ChildItem "$env:USERPROFILE/.gradle/caches/modules-2/files-2.1/com.pedropathing/core/3.0.2" -Recurse -Filter 'core-3.0.2.jar')[0].FullName
$tmp = (New-Item -ItemType Directory -Path (Join-Path $env:TEMP ('route-check-'+[guid]::NewGuid()))).FullName
# Only shim Android platform services and the hardware-only class on the desktop JVM.
@'
package android.util;
import java.io.*;
public class AtomicFile {
    public static boolean fail;
    final File file;
    public AtomicFile(File f) { file=f; }
    public FileOutputStream startWrite() throws IOException {
        if(fail) throw new IOException("synthetic failure");
        file.getParentFile().mkdirs();
        return new FileOutputStream(file);
    }
    public void finishWrite(FileOutputStream s) {try {s.close();} catch(IOException e){throw new AssertionError(e);} }
    public void failWrite(FileOutputStream s) {finishWrite(s);}
}
'@ | Set-Content "$tmp\AtomicFile.java" -Encoding ascii
'package android.util; public class Log {public static int i(String t,String s){return 0;} public static int e(String t,String s,Throwable e){return 0;}}' | Set-Content "$tmp\Log.java" -Encoding ascii
'package org.firstinspires.ftc.robotcore.internal.system; public class AppUtil {public static final java.io.File FIRST_FOLDER=new java.io.File(System.getProperty("tmp"));}' | Set-Content "$tmp\AppUtil.java" -Encoding ascii
$hw = Get-Content "$pkg\robot\RobotHardware.java" -Raw
$part = [regex]::Match($hw,'(?s)public static double SHOOTER_EFF_NECTAR.*?shooterEfficiency\(boolean nectar\).*?\}').Value
if (!$part) {throw 'Missing speed conversion'}
@"
package org.firstinspires.ftc.teamcode.robot;
import com.qualcomm.robotcore.hardware.*;
public class RobotHardware {
    $part
    public int ticks;
    public double pos;
    public Servo turretRot = new Servo() { public void setPosition(double p){pos=p;} public double getPosition(){return pos;} };
    public DcMotor intakeMot = () -> ticks;
    public DigitalChannel magneticLimitSwitch = () -> true;
}
"@ | Set-Content "$tmp\RobotHardware.java" -Encoding ascii
$sdk = 'package com.qualcomm.robotcore.hardware;'
"$sdk public interface Servo { void setPosition(double p); double getPosition(); }" | Set-Content "$tmp\Servo.java"
"$sdk public interface DigitalChannel { boolean getState(); }" | Set-Content "$tmp\DigitalChannel.java"
"$sdk public interface DcMotor { enum RunMode { RUN_TO_POSITION } int getCurrentPosition(); }" | Set-Content "$tmp\DcMotor.java"
"$sdk public interface DcMotorEx extends DcMotor { PIDFCoefficients getPIDFCoefficients(RunMode mode); void setPIDFCoefficients(RunMode mode, PIDFCoefficients params); }" | Set-Content "$tmp\DcMotorEx.java"
"$sdk public class PIDFCoefficients { public double p,i,d,f; public PIDFCoefficients(){} public PIDFCoefficients(PIDFCoefficients c){p=c.p;i=c.i;d=c.d;f=c.f;} }" | Set-Content "$tmp\PIDFCoefficients.java"
"$sdk public interface ServoImplEx extends Servo {void setPwmRange(PwmControl.PwmRange r);}" | Set-Content "$tmp\ServoImplEx.java"
"$sdk public interface PwmControl {class PwmRange {public PwmRange(double a,double b){}}}" | Set-Content "$tmp\PwmControl.java"
'package org.firstinspires.ftc.robotcore.external; public interface Telemetry {void addData(String s,Object... data);}' | Set-Content "$tmp\Telemetry.java"
$files = (Get-ChildItem "$tmp\*.java").FullName
& "$jdk\javac.exe" -encoding UTF-8 -d $tmp -classpath "$jar;$classes" $files "$pkg\robot\TurretController.java" "$pkg\calibration\VolleyIndexGain.java" "$PSScriptRoot\CheckVolleyIndex.java" "$PSScriptRoot\CheckShotRoute.java" "$PSScriptRoot\CheckShotCapture.java" "$PSScriptRoot\CheckSpinUp.java"
if ($LASTEXITCODE) {throw 'Test compile failed'}
& "$jdk\java.exe" -ea -classpath "$tmp;$jar;$classes" org.firstinspires.ftc.teamcode.calibration.CheckVolleyIndex
if ($LASTEXITCODE) {throw 'Indexer gain test failed'}
& "$jdk\java.exe" -ea -classpath "$tmp;$jar;$classes" org.firstinspires.ftc.teamcode.robot.CheckSpinUp
if ($LASTEXITCODE) {throw 'Spin-up test failed'}
& "$jdk\java.exe" -ea "-Dtmp=$tmp" -classpath "$tmp;$jar;$classes" org.firstinspires.ftc.teamcode.calibration.CheckShotRoute
if ($LASTEXITCODE) {throw 'Test failed'}
& "$jdk\java.exe" -ea "-Dtmp=$tmp" -classpath "$tmp;$jar;$classes" org.firstinspires.ftc.teamcode.calibration.CheckShotCapture
if ($LASTEXITCODE) {throw 'Capture test failed'}
