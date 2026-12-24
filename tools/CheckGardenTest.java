import org.firstinspires.ftc.teamcode.pedro.GardenTestSequence;
import static org.firstinspires.ftc.teamcode.pedro.GardenTestSequence.Stage.*;

public class CheckGardenTest {
    static void require(boolean value) {
        if (!value) throw new AssertionError();
    }

    static void tick(GardenTestSequence s, long ms, double speed, boolean arrived) {
        s.update(ms * 1000000L, true, true, 1570, speed, arrived, arrived);
    }

    public static void main(String[] args) {
        require(GardenTestSequence.farTps(31.85, 46.5, 122) == 1413);
        require(GardenTestSequence.farTps(36, 46.5, 122) > GardenTestSequence.farTps(31.85, 46.5, 122));
        require(GardenTestSequence.farTps(Double.NaN, 46.5, 122) == 0);
        require(GardenTestSequence.farTps(68, 46.5, 122) == 0);
        for (int scenario = 0; scenario < 6; scenario++) {
            GardenTestSequence g = scenario == 1
                    ? new GardenTestSequence(0, false) : new GardenTestSequence(0);
            int t = 0;
            while (t < 4000 && g.stage() != GARDEN) {
                tick(g, t, 1570, false);
                t += 20;
            }
            require(g.stage() == GARDEN);
            tick(g, t, 0, true);
            for (int pass = 0; pass < 2; pass++) {
                for (int i = 0; i <= 720; i += 80) {
                    if (scenario == 4 && i >= 560) continue;
                    g.observe((t+i)*1000000L, scenario == 2 ? 3 : 1, scenario == 5 ? Double.NaN : 1,
                            scenario == 3 ? 0 : 1400, 1400);
                }
                tick(g, t+750, 0, false);
                if (scenario != 0 || pass == 1) {
                    require(g.stage() == CROSS);
                    break;
                }
                require(g.stage() == BACK_UP);
                tick(g, t+1300, 0, true);
                require(g.stage() == REENTER);
                t += 2000;
                tick(g, t, 0, true);
                require(g.stage() == COLLECT);
            }
        }
        System.out.println("Single retry, log-only, heavy load, stalled, stale and invalid readings passed");
        for (int step : new int[]{1, 20, 37}) {
            GardenTestSequence s = new GardenTestSequence(0);
            s.update(0, false, false, 1570, 0, false, false);
            require(s.stage() == WAIT_PINPOINT);
            int opens = 0, t = 0;
            for (; t < 4000 && s.stage() != GARDEN; t += step) {
                boolean previous = s.open();
                tick(s, t, t < 500 ? 1200 : s.pulses() == 2 && t < 1700 ? 1420 : 1570, false);
                if (!previous && s.open()) {
                    opens++;
                    require(t >= 580 && (opens < 3 || t >= 1780));
                }
            }
            require(s.stage() == GARDEN && opens == 4 && !s.open() && s.pulses() == 4);
            tick(s, t, 0, true);
            tick(s, t+749, 0, false);
            require(s.stage() == COLLECT);
            tick(s, t+750, 0, false);
            require(s.stage() == CROSS);
            tick(s, t+4000, 0, true);
            require(s.stage() == FAR_SHOT && !s.open() && s.pulses() == 0);
            s.update((t+4500)*1000000L, true, false, 1413, 1413, false, false);
            require(!s.open());
            int farOpens = 0;
            for (int dt = 0; dt < 4000; dt += step) {
                boolean previous = s.open();
                double wheel = s.pulses() == 2 && dt < 1800 ? 1250 : 1410;
                s.update((t+5000+dt)*1000000L, true, true, 1413, wheel, false, false);
                if (!previous && s.open()) {
                    farOpens++;
                    require(dt >= 600 && (farOpens < 3 || dt >= 1880));
                }
            }
            require(farOpens == 4 && s.pulses() == 4);
            require(s.stage() == STOPPED && !s.open() && s.reason().contains("complete"));
        }
        GardenTestSequence s = new GardenTestSequence(0);
        s.update(3100000000L, false, false, 1570, 0, false, false);
        require(s.stage() == STOPPED && !s.open());
        s = new GardenTestSequence(0);
        tick(s, 0, 0, false);
        tick(s, 8100, 0, false);
        require(s.stage() == STOPPED && !s.open());
        s = new GardenTestSequence(0);
        tick(s, 0, 0, false);
        tick(s, 200, 1570, false);
        tick(s, 300, 1570, false);
        require(s.open());
        s.update(320000000L, false, false, 1570, 1570, false, false);
        require(s.stage() == STOPPED && !s.open());
        System.out.println("Both four-pulse bursts, recovery, garden dwell, crossing, far aim, final stop and faults passed");
    }
}
