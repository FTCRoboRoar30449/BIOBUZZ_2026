package org.firstinspires.ftc.teamcode.robot;

public final class OccupiedBedArrivalTest {
    public static void main(String[] args) {
        for(int variant=0;variant<7;variant++) {
            OccupiedBedArrival b=new OccupiedBedArrival();
            b.arm(variant==6?30:6.35,6.35);
            b.observe(variant==1?6.35:variant==5?15:34,variant==2?6.35:variant==5?15:34);
            assert !b.ready(100);
            for(int ms=200;ms<=400;ms+=50) {
                b.observe(variant==3?Double.NaN:variant==4?24:10,10);
                boolean ready=b.ready(ms);
                assert ready==(variant==0 && ms>=350);
            }
            b.reset();b.observe(34,34);assert !b.ready(600);
        }
        OccupiedBedArrival b=new OccupiedBedArrival();b.arm(6,6);b.observe(34,34);b.ready(0);
        b.observe(10,10);assert !b.ready(50);
        assert !b.ready(300); // repeated evaluation cannot invent fresh readings
        b.observe(10,10);assert !b.ready(350); // long missing-feedback gap resets dwell
        b.observe(10,10);assert !b.ready(400);
        b.observe(10,10);assert !b.ready(450);
        b.observe(10,10);assert b.ready(500);
        // Fourth Pollen in session 1798400495529 had one returned poll
        // after a strong, repeated excursion of both occupied sensors.
        b=new OccupiedBedArrival();b.arm(11.60,7.27);
        double[][] trace={{134914,11.24,6.55},{134971,11.24,6.55},
                {135037,6.36,6.36},{135092,44.01,6.36},
                {135151,44.01,32.14},{135229,6.36,32.14}};
        for(double[] row:trace) {
            b.observe(row[1],row[2]);
            assert !b.ready((long)row[0],true);
        }
        b.observe(6.36,6.36);assert !b.ready(135302,true);
        b.observe(61.82,84.42);assert b.ready(135385,true);
        b=new OccupiedBedArrival();b.arm(11.60,7.27);
        b.observe(44.01,7.27);assert !b.ready(135092,true);
        b.observe(44.01,7.27);assert !b.ready(135151,true);
        b.observe(6.36,6.36);assert !b.ready(135302,true);
        b=new OccupiedBedArrival();b.arm(11.60,7.27);
        b.observe(44.01,32.14);assert !b.ready(135092,true);
        b.observe(44.01,32.14);assert !b.ready(135151,true);
        b.observe(6.36,6.36);assert !b.ready(135350,true);
        // Moderate paired motion followed by both-clear is the second
        // physically stored Pollen in session 1798404420684.
        b=new OccupiedBedArrival();b.arm(6.36,6.36);
        b.observe(24.17,18.78);assert !b.ready(100,true);
        b.observe(24.17,7.08);assert !b.ready(173,true);
        b.observe(6.36,14.37);assert !b.ready(281,true);
        b.observe(58.76,86.39);assert b.ready(373,true);
        for(int variant=0;variant<4;variant++) {
            b=new OccupiedBedArrival();b.arm(6.36,6.36);
            b.observe(24.17,variant==0?6.36:18.78);assert !b.ready(100,true);
            if(variant!=1) {
                b.observe(24.17,7.08);assert !b.ready(173,true);
                b.observe(6.36,14.37);assert !b.ready(281,true);
            }
            b.observe(58.76,variant==2?6.36:86.39);
            assert !b.ready(variant==3?500:373,true) : "moderate negative "+variant;
        }
        // Session 1798413169012 P3: an earlier stored ball covered both beds.
        // The next ball moved the two sensors at different sample times, then
        // left both clear without a blocked-return sample.
        b=new OccupiedBedArrival();b.arm(15.06,6.68);
        double[][] sequential={{8940,18.58,6.69},{8991,18.58,6.36},
                {9051,6.36,6.36},{9122,6.36,30.70},{9222,41.09,6.36},
                {9297,6.36,45.33},{9354,66.92,45.33}};
        for(double[] row:sequential) {
            b.observe(row[1],row[2]);
            assert b.ready((long)row[0],true)==(row[0]==9354);
        }
        b=new OccupiedBedArrival();b.arm(15.06,6.68);
        for(int ms=8940;ms<=9434;ms+=75) {
            b.observe(15.06,6.68);assert !b.ready(ms,true);
        }
        System.out.println("Occupied bed: paired excursion/return, static/one-sided/far/invalid/stale/reset rejection PASS");
    }
}
