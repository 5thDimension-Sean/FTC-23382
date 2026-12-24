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
        // Replay the failed run. Four pulses must start the drive, but a real
        // obstruction must still stop it instead of launching the crossing path.
        GardenTestSequence stalled = new GardenTestSequence(0, true, 1400);
        int ms = 0;
        while (ms < 4000 && stalled.stage() != GARDEN) {
            stalled.update(ms * 1000000L, true, true, 1530, 1420, false, false);
            ms += 10;
        }
        require(stalled.stage() == GARDEN && stalled.pulses() == 4 && !stalled.open());
        tick(stalled, ms + 4989, 0, false);
        require(stalled.stage() == GARDEN);
        tick(stalled, ms + 4990, 0, false);
        require(stalled.stage() == STOPPED && stalled.reason().contains("path timeout"));
        GardenTestSequence fast = new GardenTestSequence(0, true, 1400);
        tick(fast, 0, 0, false);
        tick(fast, 450, 1399, false);
        require(!fast.open() && fast.status().equals("below feed speed"));
        tick(fast, 451, 1400, false);
        require(fast.open());
        tick(fast, 551, 1400, false);
        tick(fast, 671, 1400, false);
        tick(fast, 771, 1400, false);
        tick(fast, 970, 1570, false);
        require(!fast.open());
        tick(fast, 971, 1400, false);
        require(fast.open());
        tick(fast, 1071, 1400, false);
        require(!fast.open());
        GardenTestSequence slow = new GardenTestSequence(0, true, 1400);
        for (int t : new int[]{0, 451, 551, 671, 771}) tick(slow, t, 1400, false);
        tick(slow, 971, 1399, false);
        require(!slow.open());
        tick(slow, 972, 1400, false);
        require(slow.open());
        System.out.println("Red corner feed threshold and 200 ms pair pause passed");
        require(GardenTestSequence.farTps(31.85, 46.5, 122) == 1413);
        require(GardenTestSequence.farTps(36, 46.5, 122) > GardenTestSequence.farTps(31.85, 46.5, 122));
        require(GardenTestSequence.farTps(Double.NaN, 46.5, 122) == 0);
        require(GardenTestSequence.farTps(68, 46.5, 122) == 0);
        for (int scenario = 0; scenario < 6; scenario++) {
            GardenTestSequence g = scenario == 1
                    ? new GardenTestSequence(0, false, 1400) : new GardenTestSequence(0, GardenTestSequence.DEFAULT_RETRY_ENABLED, 1400);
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
        for (int scenario = 0; scenario < 4; scenario++) {
            GardenTestSequence flower = new GardenTestSequence(0, false, 1400);
            int t = 0;
            for (; t < 8000 && flower.stage() != FAR_CLEAR; t += 10) {
                tick(flower, t, 1450, true);
                require(!flower.loaderDown());
            }
            require(flower.stage() == FAR_CLEAR);
            tick(flower, t+240, 0, true);
            require(flower.stage() == FLOWER_LOWER && flower.loaderDown() && !flower.open());
            tick(flower, t+539, 0, scenario != 0);
            if (scenario != 0) {
                require(flower.stage() == FLOWER_LOWER);
                tick(flower, t+540, 0, true);
                require(flower.stage() == FLOWER_IN);
                if (scenario == 1) tick(flower, t+2540, 0, false);
                if (scenario == 2) flower.update((t+800)*1000000L, true, true, 0, 0, true, false);
                if (scenario == 3) {
                    tick(flower, t+1000, 0, true);
                    tick(flower, t+1200, 0, false);
                }
            }
            require(flower.stage() == STOPPED && flower.loaderDown() && !flower.open());
        }
        System.out.println("Flower deployment timing, approach drift, timeout, miss and pickup drift passed");
        for (int step : new int[]{1, 20, 37}) {
            GardenTestSequence s = new GardenTestSequence(0, GardenTestSequence.DEFAULT_RETRY_ENABLED, 1400);
            s.update(0, false, false, 1570, 0, false, false);
            require(s.stage() == WAIT_PINPOINT);
            int opens = 0, t = 0;
            for (; t < 4000 && s.stage() != GARDEN; t += step) {
                boolean previous = s.open();
                tick(s, t, t < 500 ? 1200 : s.pulses() == 2 && t < 1700 ? 1380 : 1400, false);
                if (!previous && s.open()) {
                    opens++;
                    require(t >= 500 && (opens < 3 || t >= 1700));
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
                s.update((t+5000+dt)*1000000L, true, true, 1413, wheel, false, true);
                if (!previous && s.open()) {
                    farOpens++;
                    require(dt >= 600 && (farOpens < 3 || dt >= 1800));
                }
            }
            require(farOpens == 4 && s.pulses() == 4);
            require(s.stage() == FLOWER_IN && s.loaderDown() && !s.open());
            tick(s, t+9000, 0, true);
            require(s.stage() == FLOWER_COLLECT && s.loaderDown());
            require(!s.open());
            tick(s, t+10499, 1420, true);
            require(s.stage() == FLOWER_COLLECT && !s.open());
            tick(s, t+10500, 1420, true);
            require(s.stage() == FLOWER_BACK && !s.open() && s.loaderDown());
            tick(s, t+11000, 1420, true);
            require(s.stage() == FLOWER_RETURN && !s.open() && s.loaderDown());
            tick(s, t+11500, 1420, true);
            require(s.stage() == FLOWER_FINISH && !s.open());
            tick(s, t+12749, 1420, true);
            require(s.stage() == FLOWER_FINISH && !s.open());
            tick(s, t+12750, 1420, true);
            require(s.stage() == FLOWER_SHOT && !s.open() && s.pulses() == 0);
            double flowerTps = GardenTestSequence.farTps(36.58, 46.5, 127);
            require(flowerTps >= 1400);
            int flowerOpens = 0, closedAt = 0;
            for (int dt = 0; dt < 4000; dt += step) {
                boolean previous = s.open();
                double measured = s.pulses() == 2 && dt < 1900 ? 1380 : 1420;
                s.update((t+12750+dt)*1000000L, true, dt >= 150, flowerTps, measured, false, true);
                require(s.loaderDown());
                if (previous && !s.open()) closedAt = dt;
                if (!previous && s.open()) {
                    flowerOpens++;
                    require(dt >= 750);
                    if (flowerOpens == 3) require(dt >= 1900 && dt-closedAt >= 200);
                    else if (flowerOpens > 1) require(dt-closedAt >= 120);
                }
            }
            require(flowerOpens == 4 && s.pulses() == 4);
            require(s.stage() == STOPPED && s.loaderDown() && !s.open() && s.reason().contains("complete"));
        }
        GardenTestSequence s = new GardenTestSequence(0, GardenTestSequence.DEFAULT_RETRY_ENABLED, 1400);
        s.update(3100000000L, false, false, 1570, 0, false, false);
        require(s.stage() == STOPPED && !s.open());
        s = new GardenTestSequence(0, GardenTestSequence.DEFAULT_RETRY_ENABLED, 1400);
        tick(s, 0, 0, false);
        tick(s, 8100, 0, false);
        require(s.stage() == STOPPED && !s.open());
        s = new GardenTestSequence(0, GardenTestSequence.DEFAULT_RETRY_ENABLED, 1400);
        tick(s, 0, 0, false);
        tick(s, 200, 1570, false);
        require(s.open());
        s.update(250000000L, false, false, 1570, 1570, false, false);
        require(s.stage() == STOPPED && !s.open());
        System.out.println("Three paired bursts, flower back-up and return, recovery, garden dwell, crossing, far aim, final stop and faults passed");
    }
}
