package org.firstinspires.ftc.teamcode.teleop;

import java.util.Locale;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.field.MatchState;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.MechController;
import org.firstinspires.ftc.teamcode.robot.ShooterAdapter;

@Config
@TeleOp(name = "Odometry Push", group = "calibration")
public class OdometryPush extends OpMode {

    public static double START_X = 72.0;
    public static double START_Y = 72.0;
    public static double START_H = 90.0;
    public static boolean FLOAT_DRIVE = true;
    public static boolean FIELD_VIEW = true;
    public static int ALLIANCE = 0;

    private Follower follower;
    private DcMotor[] drive = new DcMotor[0];
    private ShooterAdapter shooter;
    private boolean pA, pB;
    private String note = "";

    @Override public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(START_X, START_Y, Math.toRadians(START_H)));
        shooter = new ShooterAdapter(ALLIANCE == 0
                ? ShooterAdapter.Alliance.RED : ShooterAdapter.Alliance.BLUE);
        grabDrive();
        note = "pose set to start -- push the robot";
    }

    private void grabDrive() {
        String[] names = { "LFMot", "RFMot", "LBMot", "RBMot" };
        DcMotor[] got = new DcMotor[names.length];
        int n = 0;
        for (String nm : names) {
            try { got[n] = hardwareMap.get(DcMotor.class, nm); n++; }
            catch (Exception ignored) { }
        }
        drive = new DcMotor[n];
        System.arraycopy(got, 0, drive, 0, n);
    }

    // Pedro's config brakes in manual mode, which makes the robot hard to
    // push. Zero and float them after every update so nothing holds.
    private void releaseDrive() {
        if (!FLOAT_DRIVE) return;
        for (DcMotor m : drive) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            m.setPower(0);
        }
    }

    @Override public void init_loop() { service(); }

    @Override public void loop()      { service(); }

    private void service() {
        follower.update();
        releaseDrive();

        Pose p = follower.pose();
        double hd = Math.toDegrees(p.heading());

        boolean a = gamepad1.a, b = gamepad1.b;
        if (a && !pA) {
            follower.setPose(new Pose(START_X, START_Y, Math.toRadians(START_H)));
            note = String.format(Locale.US, "re-zeroed to %.2f, %.2f @ %.0f",
                    START_X, START_Y, START_H);
        }
        if (b && !pB) {
            follower.setPose(new Pose(p.x(), p.y(), Math.toRadians(Math.round(hd / 45.0) * 45.0)));
            note = "heading snapped to the nearest 45";
        }
        pA = a; pB = b;

        // Written every loop so switching to Robot Setup carries the pose.
        // alliance is left null, so no teleop treats this as auto data.
        MatchState.poseX = p.x();
        MatchState.poseY = p.y();
        MatchState.headingDeg = hd;
        MatchState.savedAtMs = System.currentTimeMillis();

        telemetry.addLine(String.format(Locale.US, "x %.2f   y %.2f   heading %.1f",
                p.x(), p.y(), hd));
        telemetry.addLine("");
        range("POLLEN", ShooterAdapter.Ball.POLLEN, p, hd);
        range("NECTAR", ShooterAdapter.Ball.NECTAR, p, hd);
        telemetry.addLine("");
        telemetry.addLine(note);
        telemetry.addLine("A = re-zero here to START_X/Y/H   B = snap heading to 45s");
        telemetry.addLine("Pose is saved continuously: switch to Robot Setup,");
        telemetry.addLine("step 29, stand = MEASURED.");
        telemetry.update();

        if (FIELD_VIEW) sendField(p, hd);
    }

    private void range(String label, ShooterAdapter.Ball ball, Pose p, double hd) {
        ShooterAdapter.Target t = shooter.hiveTargetForPosition(p.x(), p.y());
        if (t == null) t = ShooterAdapter.Target.AUDIENCE_SIDE;
        ShooterAdapter.Shot s = shooter.solve(ball, t, p.x(), p.y(), hd);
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
        for (ShooterAdapter.Target t : ShooterAdapter.Target.values()) {
            MechController.strokeFieldCircle(f, shooter.goalX(t), shooter.goalY(t), 4.0);
        }
        MechController.drawRobotOn(f, p.x(), p.y(), hd, true);
        FtcDashboard.getInstance().sendTelemetryPacket(pk);
    }
}
