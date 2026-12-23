package org.firstinspires.ftc.teamcode.calibration;

import android.util.Log;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.field.MatchState;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.MechController;
import org.firstinspires.ftc.teamcode.robot.ShotPlanner;
import org.firstinspires.ftc.teamcode.robot.VisionController;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.util.Locale;

/** Push by hand from a known chassis center. No follower, position hold or mechanisms. */
@Config
@TeleOp(name = "Odometry Push", group = "calibration")
public class OdometryPush extends OpMode {
    public static double START_X = 48, START_Y = 24, START_H = 90;
    public static boolean FLOAT_DRIVE = true, FIELD_VIEW = true;
    public static int ALLIANCE = 0;

    private PinpointLocalizer localizer;
    private GoBildaPinpointDriver pinpoint;
    private ShotPlanner shooter;
    private VisionController vision;
    private final DcMotor[] drive = new DcMotor[4];
    private final DcMotor.ZeroPowerBehavior[] previous = new DcMotor.ZeroPowerBehavior[4];
    private Pose reference;
    private boolean pA, pB, pX;
    private String note = "Push by hand only. X saves the current center.";

    @Override public void init() {
        String[] names = { Constants.DRIVE.frontLeftName.get(), Constants.DRIVE.frontRightName.get(),
                Constants.DRIVE.backLeftName.get(), Constants.DRIVE.backRightName.get() };
        for (int i = 0; i < names.length; i++) {
            drive[i] = hardwareMap.get(DcMotor.class, names[i]);
            drive[i].setPower(0);
            previous[i] = drive[i].getZeroPowerBehavior();
            if (FLOAT_DRIVE) drive[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.PINPOINT.name.get());
        localizer = new PinpointLocalizer(hardwareMap, Constants.PINPOINT);
        shooter = new ShotPlanner(ALLIANCE == 0 ? ShotPlanner.Alliance.RED : ShotPlanner.Alliance.BLUE);
        vision = VisionController.dashboardOnly(hardwareMap);
    }

    @Override public void init_loop() { service(); }
    @Override public void loop() { service(); }

    private void service() {
        vision.serviceDashboardStream();
        telemetry.addData("Dashboard camera", vision.dashboardStatus());
        boolean a = gamepad1.a, b = gamepad1.b, x = gamepad1.x;
        boolean reset = a && !pA, snap = b && !pB, capture = x && !pX;
        pA = a; pB = b; pX = x;
        localizer.update();
        GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
        telemetry.addData("Pinpoint", status);
        if (status != GoBildaPinpointDriver.DeviceStatus.READY) {
            telemetry.addLine("Keep still. Wait for READY and a center reading.");
            return;
        }
        if (reference == null || reset) {
            if (!Double.isFinite(START_X) || !Double.isFinite(START_Y) || !Double.isFinite(START_H)) {
                telemetry.addLine("Check Dashboard START_X, START_Y and START_H.");
                return;
            }
            reference = new Pose(START_X, START_Y, Math.toRadians(START_H));
            localizer.setPose(reference);
            note = "Reference set. Push by hand to the wall.";
            return; // Wait for a fresh sample in the new frame.
        }
        Pose p = localizer.state().pose();
        double hd = Math.toDegrees(p.heading());
        if (!Double.isFinite(p.x()) || !Double.isFinite(p.y()) || !Double.isFinite(hd)) {
            telemetry.addLine("Invalid pose. Check Pinpoint.");
            return;
        }
        if (snap) {
            localizer.setPose(new Pose(p.x(), p.y(), Math.toRadians(Math.round(hd / 45.0) * 45.0)));
            note = "Heading snapped. Recheck physical alignment.";
            return;
        }

        // Robot Setup's MEASURED preset reads this pose. Never mark it as an auto handoff.
        MatchState.save(null, p.x(), p.y(), hd, 0, 0, false, 0, 0);
        if (capture) save(p, hd);

        telemetry.addData("Pedro center", "X %.3f   Y %.3f   %.2f deg", p.x(), p.y(), hd);
        telemetry.addData("From (48, 0)", "X %+.3f   Y %+.3f in", p.x() - 48, p.y());
        telemetry.addData("Reference", "%.2f, %.2f @ %.1f deg",
                reference.x(), reference.y(), Math.toDegrees(reference.heading()));
        telemetry.addLine("A reset at reference | B snap 45 deg | X save");
        telemetry.addLine(note);
        range("Pollen", ShotPlanner.Ball.POLLEN, p, hd);
        range("Nectar", ShotPlanner.Ball.NECTAR, p, hd);
        telemetry.addLine("Robot Setup step 29 MEASURED uses the latest live pose.");
        if (FIELD_VIEW) sendField(p, hd);
    }

    private void save(Pose p, double hd) {
        File file = new File(AppUtil.FIRST_FOLDER, "OdometryPush.csv");
        String row = String.format(Locale.US, "%d,%.4f,%.4f,%.3f,%.4f,%.4f,%.3f,%.4f,%.4f",
                System.currentTimeMillis(), reference.x(), reference.y(), Math.toDegrees(reference.heading()),
                p.x(), p.y(), hd, p.x() - 48, p.y());
        Log.i("OdometryPush", row);
        try (FileOutputStream out = new FileOutputStream(file, true)) {
            if (file.length() == 0) out.write(("time_ms,ref_x,ref_y,ref_deg,center_x,center_y,"
                    + "heading_deg,offset_x_from_48,offset_y_from_0\n").getBytes(StandardCharsets.UTF_8));
            out.write((row + "\n").getBytes(StandardCharsets.UTF_8));
            note = String.format(Locale.US, "Saved X %.3f Y %.3f @ %.2f deg", p.x(), p.y(), hd);
        } catch (IOException | SecurityException e) {
            note = "Save failed. Tap X to retry. " + e.getMessage();
        }
    }

    @Override public void stop() {
        for (int i = 0; i < drive.length; i++) {
            if (drive[i] == null) continue;
            drive[i].setPower(0);
            if (previous[i] != null) drive[i].setZeroPowerBehavior(previous[i]);
        }
        if (vision != null) vision.stop();
    }

    private void range(String label, ShotPlanner.Ball ball, Pose p, double hd) {
        ShotPlanner.Target t = shooter.hiveTargetForPosition(p.x(), p.y());
        if (t == null) t = ShotPlanner.Target.AUDIENCE_SIDE;
        ShotPlanner.Shot s = shooter.solve(ball, t, p.x(), p.y(), hd);
        if (!s.valid) {
            telemetry.addLine(label + ": no solution from here");
            return;
        }
        telemetry.addLine(String.format(Locale.US,
                "%s: range %.1f   turret %+.1f   hood %.1f   %.0f rpm",
                label, s.rangeIn, s.turretDeg, s.hoodDeg, s.rpm));
    }

    private void sendField(Pose p, double hd) {
        TelemetryPacket pk = MechController.newPacket();
        pk.put("in_x", p.x());
        pk.put("in_y", p.y());
        pk.put("deg_heading", hd);
        Canvas f = pk.fieldOverlay();
        MechController.drawFieldImage(f);
        f.setStroke("#FFC107").setStrokeWidth(1);
        for (ShotPlanner.Target t : ShotPlanner.Target.values()) {
            MechController.strokeFieldCircle(f, shooter.goalX(t), shooter.goalY(t), 4.0);
        }
        MechController.drawRobotOn(f, p.x(), p.y(), hd, true);
        FtcDashboard.getInstance().sendTelemetryPacket(pk);
    }
}
