package org.firstinspires.ftc.teamcode.robot;

/** A fresh idle bed arrival must prompt inspection without inventing inventory. */
public final class UnverifiedBedGuardTest {
    public static void main(String[] args) {
        IntakeController.UnverifiedBedGuard guard=new IntakeController.UnverifiedBedGuard();
        assert guard.sample(0,6,6,50,65)==0; // Static occupied bed is not a new ball.
        assert guard.sample(100,68,76,50,65)==0;
        assert guard.sample(600,68,76,50,65)==0;
        assert guard.sample(700,51,12,50,65)==0;
        assert guard.sample(800,7,6,50,65)==0;
        assert guard.sample(980,8,7,50,65)==1; // Fresh clear-to-pair motion, no entrance.
        assert guard.sample(1100,8,7,50,65)==0;
        guard.reset();
        assert guard.sample(1200,68,76,50,65)==0;
        assert guard.sample(1700,68,76,50,65)==0;
        assert guard.sample(1800,68,76,6,6)==0;
        assert guard.sample(1970,68,76,7,7)==2;
        System.out.println("Unverified bed arrival prompts inspection without counting PASS");
    }
}
