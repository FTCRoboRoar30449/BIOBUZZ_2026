package org.firstinspires.ftc.teamcode.robot.intake;

import android.graphics.Color;

import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import static org.firstinspires.ftc.teamcode.robot.intake.IntakeConstants.*;

/** TeleOp hardware only. Start with the arm deployed and both holders empty. */
public final class IntakeHardware {
    private final IntakeController control;
    private final BedIndexer beds = new BedIndexer();
    private final DcMotor roller, belt;
    private final Servo gate, pollenBed, nectarBed;
    private final RevColorSensorV3 left, right, pollenL, pollenR, nectarL, nectarR;
    private final float[] hsv = new float[3];
    private final long startNs = System.nanoTime();

    public IntakeHardware(HardwareMap map, boolean blue) {
        control = new IntakeController(blue);
        roller = map.get(DcMotor.class, "intakeMot");
        belt = map.get(DcMotor.class, "conveyorMot");
        roller.setPower(0);
        belt.setPower(0);
        roller.setDirection(DcMotor.Direction.FORWARD);
        // E3's encoder belongs to the turret. Never reset it for collection.
        roller.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        roller.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        belt.setDirection(DcMotor.Direction.REVERSE);
        belt.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        belt.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        gate = map.get(Servo.class, "gatePollen");
        if (gate instanceof ServoImplEx) {
            ((ServoImplEx) gate).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
        pollenBed = map.get(Servo.class, "conveyorPollen");
        nectarBed = map.get(Servo.class, "conveyorNectar");
        left = map.get(RevColorSensorV3.class, "sensorIntakeL");
        right = map.get(RevColorSensorV3.class, "sensorIntakeR");
        pollenL = map.get(RevColorSensorV3.class, "sensorPollenL");
        pollenR = map.get(RevColorSensorV3.class, "sensorPollenR");
        nectarL = map.get(RevColorSensorV3.class, "sensorNectarL");
        nectarR = map.get(RevColorSensorV3.class, "sensorNectarR");
        stop();
    }

    public void stop() {
        control.stop();
        beds.reset();
        applyMotorsAndGate(0);
        positionBeds(true);
    }

    public void update(boolean held, Telemetry telemetry) {
        if (!held) {
            stop();
        } else {
            // Once full, the final belt timer needs no I2C reads.
            double l = Double.POSITIVE_INFINITY, r = Double.POSITIVE_INFINITY;
            BallColor color = BallColor.UNKNOWN;
            if (control.total() < TOTAL_CAPACITY && control.state() != IntakeController.State.CHECK_INTAKE) {
                l = mm(left);
                r = mm(right);
                color = BallColor.choose(read(left, l), l, read(right, r), r);
                telemetry.addData("Entrance L/R", "%.1f / %.1f mm  %s", l, r, color);
            }
            long now = (System.nanoTime() - startNs) / 1_000_000L;
            control.update(now, true, l, r, color);
            applyMotorsAndGate(now);

            // Give the fourth ball priority over any bed index, including its final advance.
            boolean bothUp = control.beltPower() == 0 || control.fourthEntering()
                    || control.total() == TOTAL_CAPACITY;
            if (bothUp) {
                beds.reset();
            } else {
                boolean poll = !beds.indexing();
                if (!beds.update(now, belt.getCurrentPosition(),
                        poll && present(pollenL, pollenR, POLLEN_BED_MM),
                        poll && present(nectarL, nectarR, NECTAR_BED_MM))) {
                    control.fault("Conveyor index timed out");
                    applyMotorsAndGate(now);
                    beds.reset();
                    bothUp = true;
                }
            }
            positionBeds(bothUp);
            if (control.state() == IntakeController.State.CHECK_INTAKE) {
                telemetry.addData("Intake stopped", "%s. Release RB to reset.", control.faultReason());
            }
        }
        telemetry.addData("Intake", "%s  roller %.0f%%  belt %.0f%%", control.state(),
                100 * control.rollerPower(), 100 * control.beltPower());
        telemetry.addData("Inventory (estimated)", "Pollen %d  Nectar %d  Unknown %d  Total %d/%d",
                control.pollen(), control.nectar(), control.unknown(), control.total(), TOTAL_CAPACITY);
    }

    private void applyMotorsAndGate(long now) {
        roller.setPower(control.rollerPower());
        belt.setPower(control.beltPower());
        gate.setPosition(control.gateOpen(now) ? NECTAR_GATE : POLLEN_GATE);
    }

    private void positionBeds(boolean bothUp) {
        pollenBed.setPosition(bothUp || beds.pollenUp() ? POLLEN_UP : POLLEN_DOWN);
        nectarBed.setPosition(bothUp || beds.nectarUp() ? NECTAR_UP : NECTAR_DOWN);
    }

    private static double mm(RevColorSensorV3 sensor) {
        return sensor.getDistance(DistanceUnit.MM);
    }

    private static boolean present(RevColorSensorV3 a, RevColorSensorV3 b, double threshold) {
        double l = mm(a), r = mm(b);
        return (l >= 0 && l < threshold) || (r >= 0 && r < threshold);
    }

    private BallColor read(RevColorSensorV3 sensor, double distance) {
        if (!(distance >= 0 && distance < ENTER_MM)) return BallColor.UNKNOWN;
        int red = sensor.red(), green = sensor.green(), blue = sensor.blue();
        int max = Math.max(red, Math.max(green, blue));
        if (max == 0) return BallColor.UNKNOWN;
        Color.RGBToHSV(red * 255 / max, green * 255 / max, blue * 255 / max, hsv);
        return BallColor.classify(hsv[0], hsv[1]);
    }
}
