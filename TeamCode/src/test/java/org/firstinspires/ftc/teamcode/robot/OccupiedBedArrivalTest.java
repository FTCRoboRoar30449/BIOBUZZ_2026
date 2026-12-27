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
        System.out.println("Occupied bed: paired excursion/return, static/one-sided/far/invalid/stale/reset rejection PASS");
    }
}
