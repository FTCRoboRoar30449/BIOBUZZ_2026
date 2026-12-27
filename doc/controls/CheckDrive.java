import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import org.firstinspires.ftc.teamcode.robot.ActiveHold;
import org.firstinspires.ftc.teamcode.robot.DriveController;
import org.firstinspires.ftc.teamcode.pedro.HoldTuning;

public class CheckDrive {
    static final ActiveHold hold = new ActiveHold();
    static final DrivePowers idle = DrivePowers.zero();
    static final DrivePowers move = new DrivePowers(.5, 0, 0);
    static final DrivePowers spin = new DrivePowers(0, 0, .5);
    static final double speed = .5 * HoldTuning.FORWARD_IPS;

    static void check(boolean ok, String label) {
        if (!ok) throw new AssertionError(label);
    }

    static void eq(double actual, double expected) {
        check(Math.abs(actual - expected) < 1e-7, actual + " vs " + expected);
    }

    static DrivePowers step(DrivePowers request, double x, double y, double a,
                            double vx, double vy, double omega, double cap) {
        MotionState m = MotionState.ofVelocity(new Pose(x, y, a), new Velocity(vx, vy, omega));
        // Foresight 3.0.2's hold calculation needs no motor I/O.
        DrivePowers p = hold.update(null, m, request, cap, .02);
        double peak = Math.abs(p.forward()) + Math.abs(p.strafe()) + Math.abs(p.turn());
        check(peak <= cap + 1e-8, "nonfinite or excessive wheel power " + peak);
        return p;
    }

    static DrivePowers at(DrivePowers r, double x, double y, double a) {
        return step(r, x, y, a, 0, 0, 0, 1);
    }

    public static void main(String[] args) {
        DriveController red = new DriveController(0), blue = new DriveController(Math.PI);
        eq(red.command(0,-1,0,Math.PI/2).strafe(), -1);
        eq(blue.command(0,-1,0,Math.PI/2).strafe(), 1);
        eq(red.command(0,-1,0,0).forward(), 1);
        eq(blue.command(0,-1,0,0).forward(), -1);
        eq(red.command(0,-.5,0,0).forward(), .5);
        eq(red.command(.01,.01,.01,0).turn(), 0);
        eq(red.command(.01,.01,.01,0).forward(), 0);
        eq(at(idle, 0, 0, 0).forward(), 0);
        check(at(idle, .5, 0, 0).forward() < 0, "push forward");
        check(at(idle, 0, -.5, 0).strafe() > 0, "push right");
        check(at(idle, 0, 0, .1).turn() < 0, "twist");
        eq(at(idle, 3, 0, 0).forward(), -HoldTuning.MAX_CORRECTION_POWER);
        check(step(idle, 5, 0, 0, 8, 0, 0, 1).forward() < 0, "resist large shove");
        eq(at(idle, 7, 0, 0).forward(), 0);
        check(at(idle, 6.9, 0, 0).forward() > 0, "lock new position");
        eq(at(idle, 7, 0, 1).turn(), 0);
        check(at(idle, 7, 0, .99).turn() > 0, "lock new heading");

        hold.reset();
        at(idle, 10, 10, Math.PI-.01);
        check(at(idle, 10, 10, -Math.PI+.01).turn() < 0, "angle wrap");
        hold.reset();
        at(idle, 0, 0, Math.PI/2);
        check(at(idle, .5, 0, Math.PI/2).strafe() > 0, "field to robot");

        hold.reset();
        eq(step(move, 0, 0, 0, speed, 0, 0, 1).forward(), .5);
        eq(step(move, 10, 0, 0, speed, 0, 0, 1).forward(), .5);
        check(step(move, 11, .5, 0, speed, 0, 0, 1).strafe() < 0, "cross track");
        check(at(move, 11, 0, .1).turn() < 0, "heading while driving");
        for (int i=0; i<150; i++) check(at(move, 11, 0, 0).forward() > .5, "blocked");
        eq(hold.target().x(), 11);
        check(step(idle, 12, 0, 0, speed, 0, 0, 1).forward() < 0, "immediate braking");
        eq(hold.target().x(), 12);
        eq(at(spin, 12, 0, 0).turn(), .5);
        check(at(spin, 12, .5, .1).strafe() < 0, "position during spin");
        check(step(spin, 12, 0, .1, 0, 0, -1, 1).turn() > .5, "counter spin");
        eq(at(idle, 12, 0, .2).turn(), 0);
        check(at(idle, 12, 0, .21).turn() < 0, "turn release");

        hold.reset();
        DrivePowers both = new DrivePowers(.5, 0, .2);
        at(both, 0, 0, 0);
        check(step(both, 1, .5, 0, speed, 0, 1, 1).strafe() < 0, "both sticks");
        for (DriveController driver : new DriveController[]{red, blue}) {
            eq(driver.command(0,0,1,2.39).turn(), 1);
            for (int i=-180; i<=180; i+=3) for (int j=0; j<=10; j++) {
                double turn = (j-5)/5., a = Math.toRadians(i);
                DrivePowers p = driver.command(.6, -.8, turn, a);
                eq(Math.abs(p.forward()) + Math.abs(p.strafe()) + Math.abs(p.turn()), 1);
                step(p, Math.cos(a), Math.sin(a), a, j-5, 2*j, 1, 1);
            }
        }
        System.out.println("PASS: hold, pushes, reanchor, release, moving feedback, angle wrap, alliances and 2662 mixed commands");
    }
}
