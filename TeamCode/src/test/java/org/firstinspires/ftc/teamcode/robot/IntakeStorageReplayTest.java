package org.firstinspires.ftc.teamcode.robot;

/** Replays the two missed bed arrivals in session 1798413169012. */
public final class IntakeStorageReplayTest {
    private static int sample(IntakeController c,long ms,double l,double r,
                              double pl,double pr,int color,int pollen,int ticks) {
        c.distances(l,r,50,55);
        int edges=c.needsBed()?c.bedEdges(pl,pr,34,66,40):0;
        return c.update(ms,true,color,2,0,pollen,0,edges,ticks,500);
    }
    public static void main(String[] args) {
        IntakeController c=new IntakeController();c.enablePractice(200,175);
        assert sample(c,8676,68.05,32.67,14.70,6.65,0,2,-309)==0;
        assert sample(c,8862,29.81,31.84,15.06,6.68,1,2,-309)==0;
        double[][] third={{8940,72.42,27.76,18.58,6.69,-299},
                {8991,72.42,31.94,18.58,6.36,-235},
                {9051,73.79,31.94,6.36,6.36,-172},
                {9122,73.79,32.05,6.36,30.70,-110},
                {9222,71.11,31.94,41.09,6.36,26},
                {9297,71.76,31.74,6.36,45.33,179},
                {9354,73.10,31.74,66.92,45.33,273}};
        for(double[] row:third)
            assert sample(c,(long)row[0],row[1],row[2],row[3],row[4],0,2,(int)row[5])
                    ==(row[0]==9354?1:0) : row[0];
        assert c.practiceEvent.equals("POLLEN_OCCUPIED_BED_RETURN");
        assert sample(c,9434,70.47,32.05,66.92,83.48,0,3,393)==0;
        assert sample(c,9600,70.47,32.05,66.92,83.48,0,3,393)==0;
        assert c.storageTransaction() && c.belt<0;

        c=new IntakeController();c.enablePractice(200,175);
        assert sample(c,11996,72.42,32.05,66.92,82.56,0,3,561)==0;
        assert sample(c,12097,29.47,16.77,64.77,82.56,1,3,561)==0;
        assert sample(c,12169,68.05,23.55,64.77,11.31,0,3,567)==0;
        assert sample(c,12240,70.47,24.22,6.36,6.36,0,3,643)==1;
        assert c.practiceEvent.equals("POLLEN_BED_PAIR_NO_VOTE")
                || c.practiceEvent.equals("POLLEN_LATCHED_BED_PAIR");
        assert sample(c,12331,70.47,24.01,8.02,6.36,0,4,727)==0;
        assert sample(c,12522,71.11,24.60,67.48,79.94,0,4,800)==0;
        assert c.storageTransaction() && c.belt<0;
        System.out.println("Occupied Pollen passage and held-right-entrance pair PASS");
    }
}
