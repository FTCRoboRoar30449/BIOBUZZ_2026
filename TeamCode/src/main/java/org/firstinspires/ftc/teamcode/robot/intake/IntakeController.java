package org.firstinspires.ftc.teamcode.robot.intake;

import static org.firstinspires.ftc.teamcode.robot.intake.IntakeConstants.*;

/** One entrance pass at a time. All deadlines use the same monotonic clock. */
public final class IntakeController {
    public enum State { IDLE, COLLECT, SLOWING, ROUTING, GATE_OPEN, REJECT, WAIT_CLEAR,
        FINAL_ADVANCE, FULL, CHECK_INTAKE }

    private final BallColor allianceNectar;
    private State state = State.IDLE;
    private BallColor pending = BallColor.UNKNOWN;
    private int pollen, nectar, unknown;
    private String faultReason = "";
    private boolean near, inside;
    private long slowUntil, gateUntil, deadline;
    private double roller, belt;

    public IntakeController(boolean blue) {
        allianceNectar = blue ? BallColor.BLUE_NECTAR : BallColor.RED_NECTAR;
    }

    public State state() { return state; }
    public int pollen() { return pollen; }
    public int nectar() { return nectar; }
    public int unknown() { return unknown; }
    public int total() { return pollen + nectar + unknown; }
    public String faultReason() { return faultReason; }
    public double rollerPower() { return roller; }
    public double beltPower() { return belt; }
    public boolean fourthEntering() { return inside && total() == TOTAL_CAPACITY - 1; }
    public boolean gateOpen(long now) { return now < gateUntil; }

    /** Release overrides every timer. Inventory persists until the next OpMode init. */
    public void stop() {
        state = State.IDLE;
        pending = BallColor.UNKNOWN;
        near = inside = false;
        slowUntil = gateUntil = deadline = 0;
        roller = belt = 0;
    }

    public void fault(String reason) {
        stop();
        state = State.CHECK_INTAKE;
        faultReason = reason;
    }

    public void update(long now, boolean held, double leftMm, double rightMm, BallColor color) {
        if (!held) {
            stop();
            return;
        }
        if (state == State.CHECK_INTAKE) return;
        roller = belt = 0;
        if (total() >= TOTAL_CAPACITY) {
            if (state == State.FINAL_ADVANCE && now < deadline) {
                belt = CONVEYOR;
            } else {
                state = State.FULL;
            }
            return;
        }

        double distance = Math.min(leftMm, rightMm);
        if (Double.isNaN(distance) || distance < 0) {
            fault("Invalid entrance distance");
            return;
        }
        boolean clear = distance >= CLEAR_MM;
        if (state == State.REJECT) {
            if (now < deadline) {
                roller = -REJECT_POWER;
                return;
            }
            state = State.WAIT_CLEAR;
            deadline = now + CLEAR_TIMEOUT_MS;
        }
        if (state == State.WAIT_CLEAR && !clear) {
            if (now >= deadline) fault("Entrance blocked after reverse");
            return;
        }

        belt = CONVEYOR;
        // A second ball must not be pulled into a still-open Nectar route.
        if (!inside && gateOpen(now)) {
            state = State.GATE_OPEN;
            return;
        }
        if (!near && distance <= SLOW_MM) {
            near = true;
            slowUntil = now + SLOW_MS;
        }
        if (distance < ENTER_MM && !inside) {
            inside = true;
            deadline = now + CLEAR_TIMEOUT_MS;
        }
        if (inside && pending == BallColor.UNKNOWN) {
            if (color == BallColor.POLLEN) {
                pending = color;
            } else if (color == allianceNectar && nectar < NECTAR_CAPACITY) {
                pending = color;
                gateUntil = now + GATE_MS;
            } else if (color != BallColor.UNKNOWN || (!clear && now >= slowUntil)) {
                // Opponent, full Nectar lane, or unreadable ball still at the entrance.
                stop();
                state = State.REJECT;
                roller = -REJECT_POWER;
                deadline = now + REJECT_MS;
                return;
            }
        }
        if (clear) {
            near = false;
            if (inside) {
                // A fast pass can clear before RGB resolves. Reserve one slot without
                // guessing the color or latching a stop on a now-clear entrance.
                if (pending == BallColor.POLLEN) pollen++;
                else if (pending == allianceNectar) nectar++;
                else unknown++;
                inside = false;
                pending = BallColor.UNKNOWN;
                if (total() == TOTAL_CAPACITY) {
                    state = State.FINAL_ADVANCE;
                    deadline = now + FINAL_ADVANCE_MS;
                    return;
                }
                if (gateOpen(now)) {
                    state = State.GATE_OPEN;
                    return;
                }
            }
        } else if (inside && (now >= deadline || (pending == allianceNectar && !gateOpen(now)))) {
            fault(pending == allianceNectar ? "Nectar gate timed out" : "Entrance did not clear");
            return;
        }
        roller = now < slowUntil ? SLOW : CRUISE;
        state = inside ? State.ROUTING : now < slowUntil ? State.SLOWING : State.COLLECT;
    }
}
