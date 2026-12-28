package org.firstinspires.ftc.teamcode.robot;

/** Focused replay of the missed colorless Pollen bed pair in session 1798410625595. */
public final class IntakeEdgeReplayTest {
    private static int sample(IntakeController c, long ms, double l, double r,
                              double pl, double pr, int color, int pollen) {
        c.distances(l, r, 50, 55);
        int edges = c.needsBed() ? c.bedEdges(pl, pr, 34, 66, 40) : 0;
        int result = c.update(ms, true, color, 2, 0, pollen, 0, edges, 0, 500);
        return result;
    }
    private static IntakeController beforeBed() {
        IntakeController c = new IntakeController();
        c.enablePractice(200, 175);
        sample(c, 115549, 75.22, 31.94, 67, 83, 0, 0);
        sample(c, 116073, 68.64, 31.84, 64.77, 83.48, 0, 0);
        sample(c, 116184, 64.25, 31.84, 69.85, 81.66, 0, 0);
        sample(c, 116290, 64.25, 31.45, 66.36, 79.10, 0, 0);
        return c;
    }
    public static void main(String[] args) {
        IntakeController c=beforeBed();
        assert sample(c, 116362, 68.64, 32.25, 8.20, 6.36, 0, 0)==0;
        assert sample(c, 116430, 72.42, 32.05, 6.36, 6.36, 0, 0)==1;
        assert c.practiceEvent.equals("POLLEN_LATCHED_BED_PAIR");
        assert sample(c, 116495, 73.10, 32.05, 6.36, 6.36, 0, 1)==0;
        assert sample(c, 116576, 73.10, 32.05, 17.51, 33.65, 0, 1)==0;

        // A pair that disappears before the entrance clears is not a stored ball.
        c=beforeBed();
        assert sample(c,116362,68.64,32.25,8.20,6.36,0,0)==0;
        assert sample(c,116430,72.42,32.05,66,79,0,0)==0;
        // A stale blocked pair outside the short edge window is not a new ball.
        c=beforeBed();
        assert sample(c,116362,68.64,32.25,8.20,6.36,0,0)==0;
        assert sample(c,116540,69,32.05,6.36,6.36,0,0)==0;
        assert sample(c,116600,73,32.05,6.36,6.36,0,0)==0;
        // A one-sided bed passage cannot be turned into a paired arrival.
        c=beforeBed();
        assert sample(c,116362,68.64,32.25,8.20,79,0,0)==0;
        assert sample(c,116430,72.42,32.05,6.36,79,0,0)==0;
        System.out.println("Colorless paired-bed edge and negative controls PASS");
    }
}
