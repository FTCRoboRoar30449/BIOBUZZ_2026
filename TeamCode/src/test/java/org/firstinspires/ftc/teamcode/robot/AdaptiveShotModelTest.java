package org.firstinspires.ftc.teamcode.robot;

/** Standalone desktop replay with java -ea. */
public final class AdaptiveShotModelTest {
    private static AdaptiveShotModel.Correction at(AdaptiveShotModel a) {
        return a.predict(0,48,24,90,12);
    }
    private static void learn(AdaptiveShotModel a,String... outcomes) {
        assert a.learn(0,48,24,90,12,outcomes,false,true,true,3000,3000);
    }
    private static void invalid(String text) {
        try {
            AdaptiveShotModel.fromJson(text);
            throw new AssertionError("Accepted corrupt model");
        } catch (IllegalArgumentException expected) { }
    }
    public static void main(String[] args) {
        AdaptiveShotModel a=new AdaptiveShotModel();
        assert a.copy().revision==0;
        AdaptiveShotModel probe=a.copy();
        assert probe.suggestedLoad(0).equals("1 pollen");
        learn(probe,"HIT");
        assert probe.suggestedLoad(0).equals("4 pollen");
        learn(probe,"HIT","HIT");
        assert probe.suggestedLoad(0).equals("2 pollen + 1 nectar");
        assert probe.learn(0,48,24,90,12,new String[]{"HIT"},false,true,true,3000,3000,true);
        assert AdaptiveShotModel.fromJson(probe.toJson()).suggestedLoad(0).equals("1 pollen");
        assert probe.needsVoltageRange(0);
        AdaptiveShotModel snapshot=probe.copy();
        learn(probe,"SHORT");
        assert at(snapshot).rpm==0 && at(probe).rpm==5;
        assert at(a).rpm==0 && at(a).turret==0 && at(a).recoveryMs==0;
        assert !a.learn(0,48,24,90,12,new String[]{"FAILED","UNKNOWN"},false,true,true,3000,3000);
        assert !a.learn(0,48,24,90,12,new String[]{"LEFT"},false,true,false,3000,3000);
        assert !a.learn(0,48,24,90,12,new String[]{"ERROR"},false,true,true,3000,3000);
        assert a.revision==0;
        String prior=PracticeCoverage.suggest(a,0);
        learn(a,"SHORT","SHORT","SHORT","SHORT");
        assert !PracticeCoverage.suggest(a,0).equals(prior);
        assert at(a).rpm==5 && a.predict(1,48,24,90,12).rpm==0;
        assert a.predict(0,48,24,450,12).rpm==5;
        assert a.predict(0,48,24,105,12).rpm<5 && a.predict(0,90,24,90,12).rpm==0;
        learn(a,"LONG");
        assert at(a).rpm==0;
        learn(a,"BOUNCE");
        assert at(a).rpm==-5;
        learn(a,"LEFT"); assert at(a).turret==.25;
        learn(a,"RIGHT"); assert at(a).turret==0;
        learn(a,"SHORT"); learn(a,"SHORT"); learn(a,"SHORT");
        assert at(a).rpm==10;
        learn(a,"SHORT"); assert at(a).hood==.25 && at(a).rpm==10;
        a=a.copy();
        learn(a,"SHORT"); assert at(a).hood==0;
        learn(a,"SHORT"); learn(a,"SHORT"); learn(a,"SHORT"); learn(a,"SHORT"); learn(a,"HIT");
        assert at(a).hood==.25;
        double before=at(a).rpm;
        String[] repeat={"HIT","SHORT"};
        assert a.learn(0,48,24,90,12,repeat,true,false,true,3000,3000);
        assert at(a).rpm==before && at(a).recoveryMs==0;
        assert a.learn(0,48,24,90,12,repeat,true,true,true,3000,3000);
        assert at(a).rpm==before && at(a).recoveryMs==25;
        for(int i=0;i<3;i++)learn(a,"HIT","HIT");
        assert at(a).recoveryMs==0;
        for(int i=0;i<30;i++) {
            assert a.learn(0,48,24,90,12,repeat,true,true,true,3000,3000);
            learn(a,"LEFT"); learn(a,"SHORT");
        }
        assert at(a).recoveryMs==250 && at(a).rpm==100 && at(a).turret==4;
        AdaptiveShotModel v=new AdaptiveShotModel();
        for(int i=0;i<20;i++) {
            assert v.predict(1,60,24,90,11).voltage==0;
            int sign=i%2==0?-1:1;
            assert v.learn(1,60,24,90,12+sign,new String[]{"HIT"},false,true,true,3100,3100+50*sign);
        }
        assert v.predict(1,60,24,90,11).voltage==30;
        assert v.predict(1,60,24,90,13).voltage==-30;
        assert v.predict(1,60,24,90,Double.NaN).voltage==0;
        assert v.predict(1,48,24,90,11).voltage==0;
        assert v.predict(0,60,24,90,11).voltage==0;
        for(int i=0;i<1000;i++) {
            assert v.learn(i%2,8+i%120,12+i%70,20+i%140,12,
                    new String[]{"HIT","SHORT"},false,true,true,3100,3100);
            if(i%50==0) v=AdaptiveShotModel.fromJson(v.toJson());
        }
        String text=v.toJson();
        assert v.revision==1020 && text.equals(v.copy().toJson());
        invalid(text.replace("1020","1021")); invalid(null); invalid("{}");
        invalid(text.substring(0,text.length()-1));
        System.out.println("Direction, rejection, recovery, hood trial, voltage holdout, 1000 updates and checkpoints passed");
    }
}
