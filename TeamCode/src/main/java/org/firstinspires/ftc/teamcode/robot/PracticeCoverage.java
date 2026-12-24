package org.firstinspires.ftc.teamcode.robot;

/** Suggestions only. No follower, power or aiming commands. */
final class PracticeCoverage {
    static String suggest(AdaptiveShotModel model,int lane) {
        double best=Double.POSITIVE_INFINITY;
        int bx=48,by=24,bh=90;
        for (int h:new int[]{90,85,95}) for (int y:new int[]{24,19,22,29}) {
            for (int x=48;x<=84;x+=6) {
                double cost=model.coverageCost(lane,x,y,h);
                if (cost<best) {
                    best=cost; bx=x; by=y; bh=h;
                }
            }
        }
        return bx+", "+by+" @ "+bh+" deg | "+model.suggestedLoad(lane)
                +(model.needsVoltageRange(lane)?" | narrow voltage range":" | low coverage");
    }
}
