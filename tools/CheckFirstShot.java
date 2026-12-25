import org.firstinspires.ftc.teamcode.pedro.FlywheelReadiness;
import org.firstinspires.ftc.teamcode.pedro.HiveAutoShot;
import org.firstinspires.ftc.teamcode.pedro.ShotTable;

/** Compile with javac -sourcepath TeamCode/src/main/java -d build tools/CheckFirstShot.java */
public class CheckFirstShot {
    private static void check(boolean condition) {
        if (!condition) throw new AssertionError();
    }

    public static void main(String[] args) {
        long ms = 1_000_000L;
        FlywheelReadiness rapid = new FlywheelReadiness();
        check(!rapid.rapidDriverFeed(true, true, 1440, 1440, 0, false));
        check(!rapid.rapidDriverFeed(true, true, 1440, 1440, 149*ms, false));
        check(rapid.rapidDriverFeed(true, true, 1440, 1440, 150*ms, false));
        check(rapid.rapidDriverFeed(true, true, 1440, 1440, 1200*ms, false));
        check(!rapid.rapidDriverFeed(true, true, 1440, 1200, 1210*ms, false));
        check(!rapid.rapidDriverFeed(true, true, 1440, 1340, 1250*ms, false));
        check(rapid.rapidDriverFeed(true, true, 1440, 1440, 1320*ms, false));
        check(!rapid.rapidDriverFeed(true, false, 1440, 1440, 1330*ms, false));
        check(!rapid.rapidDriverFeed(false, true, 1440, 1440, 1340*ms, false));
        check(!rapid.rapidDriverFeed(true, true, 1440, 1440, 1350*ms, false));
        check(rapid.rapidDriverFeed(true, true, 1440, 1440, 1500*ms, false));
        FlywheelReadiness r = new FlywheelReadiness();
        check(r.burstTarget(1440, 800) == 1420);
        check(!r.trialFeed(true, 1420, 800, 0, false));
        check(r.burstTarget(1440, 1420) == 1420);
        check(r.trialFeed(true, 1420, 1420, 100*ms, false));
        check(r.burstTarget(1440, 1400) == 1420);
        check(r.burstTarget(1500, 1420) == 1480);
        check(r.burstTarget(1440, Double.NaN) == 1420);
        check(r.burstTarget(1440, 1360) == 1440);
        check(r.trialFeed(true, 1440, 1360, 250*ms, false));
        check(r.trialCommand(1440, 1360, 250*ms) == 1440);
        check(r.trialFeed(true, 1440, 1300, 329*ms, false));
        check(r.trialCommand(1440, 1300, 329*ms) == 1440);
        // Use nominal speed for the 220 TPS interlock even while boosted.
        check(r.trialFeed(true, 1440, 1220, 330*ms, false));
        check(r.trialCommand(1440, 1220, 330*ms) == 1460);
        check(r.trialFeed(true, 1440, 1394, 400*ms, false));
        check(r.trialCommand(1440, 1394, 400*ms) == 1460);
        check(!r.trialFeed(true, 1440, 1300, 710*ms, false));
        check(r.trialCommand(1440, 1300, 710*ms) == 1440);
        check(r.burstTarget(1440, 1440) == 1440);
        check(r.trialFeed(true, 1440, 1440, 900*ms, false));
        check(r.burstTarget(1490, 1430) == 1490);
        r.trialFeed(false, 0, 0, 950*ms, false);
        r.resetFirstShot();
        check(r.burstTarget(1490, 1440) == 1470);
        check(r.burstTarget(0, 1000) == 0);

        HiveAutoShot auto = new HiveAutoShot();
        ShotTable.Solution s = ShotTable.HIVE_V1.trialShot(60, 0, 0, 8, false, 0);
        check(auto.burstTarget(1440, 1420) == 1420);
        check(!auto.feed(true,true,false,false,s,1420,1420,0,8));
        check(auto.feed(true,true,false,false,s,1420,1420,100*ms,8));
        check(auto.burstTarget(1440, 1340) == 1440);
        check(auto.feed(true,true,false,false,s,1440,1340,150*ms,8));
        check(auto.feed(true,true,false,false,s,1440,1320,230*ms,8));
        check(auto.command(1440,1320,230*ms) == 1460);
        check(auto.feed(true,true,false,false,s,1440,1395,240*ms,8));
        check(auto.command(1440,1395,240*ms) == 1440);
        check(auto.feed(true,true,false,false,s,1440,1340,250*ms,8));
        check(auto.command(1440,1340,250*ms) == 1440);
        check(auto.feed(true,true,false,false,s,1440,1320,340*ms,8));
        check(auto.command(1440,1320,340*ms) == 1460);
        check(!auto.feed(true,false,false,false,s,1440,1340,350*ms,8));
        check(auto.command(1440,1340,350*ms) == 1440);
        check(auto.burstTarget(1440, 1440) == 1440);
        auto.close(400*ms);
        check(auto.burstTarget(1440, 1440) == 1420);
        check(auto.command(1420,1200,410*ms) == 1420);
        System.out.println("First shot, sustained boost, recovery, interlocks and rearming passed");
    }
}
