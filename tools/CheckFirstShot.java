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
        check(!r.trialFeed(true, 1440, 1300, 710*ms, false));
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
        check(!auto.feed(true,false,false,false,s,1440,1340,250*ms,8));
        check(auto.burstTarget(1440, 1440) == 1440);
        auto.close(300*ms);
        check(auto.burstTarget(1440, 1440) == 1420);
        System.out.println("First-shot staging, rapid fire, interlocks and rearming passed");
    }
}
