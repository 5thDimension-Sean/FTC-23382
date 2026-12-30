import org.firstinspires.ftc.teamcode.pedro.GardenTestSequence;
import org.firstinspires.ftc.teamcode.pedro.GardenTestSequence.Stage;
import org.firstinspires.ftc.teamcode.pedro.NectarControl;
import org.firstinspires.ftc.teamcode.pedro.NectarAim;
import static org.firstinspires.ftc.teamcode.pedro.GardenTestSequence.Stage.*;

/** Simulation of the rapid auto. No FTC hardware or Android runtime needed. */
public class CheckNectarRapid {
    private static final long MS = 1_000_000L;

    private static void check(boolean ok, String message) {
        if (!ok) throw new AssertionError(message);
    }

    private static void run(boolean lateLoad, boolean empty, boolean shortPush) {
        GardenTestSequence s = GardenTestSequence.rapidTwoTip(0, 1400);
        int preloadOpens = 0;
        int volleys = 0, started = 0, flowers = 0;
        boolean leftAggressiveChecked = false;
        for (int ms = 0; ms < 29500 && s.stage() != STOPPED; ms += 10) {
            long now = ms * MS;
            Stage before = s.stage();
            // Replay the 12:03 run that previously went straight to park.
            boolean lateExit = before == EXIT_FLOWER && !s.leftFlower() && !lateLoad && !shortPush;
            if (lateExit) {
                ms = 20530;
                now = ms * MS;
            }
            int elapsed = ms - started;
            boolean arrived = true, atGoal = true;
            check(before != COLLECT && before != BACK_UP && before != REENTER, "garden check");
            if (before == CROSS) {
                s.crossingPosition(63.5, 7, 120.25);
                check(!s.loaderDown(), "early loader deployment");
                s.crossingPosition(63.625, 7, 120.25);
                check(s.loaderDown(), "missed crossing midpoint");
            }
            if (before == LEFT_APPROACH) s.leftPosition(74);
            check(before != FLOWER_BACK && before != FLOWER_RETURN, "unexpected flower retry");
            if (before == FLOWER_IN) {
                check(s.loaderDown(), "loader up on entry");
                check(s.nearGoal(1.3, 0) && !s.nearGoal(1.51, 0) && !s.nearGoal(1.3, 5),
                        "flower contact window");
                double cap = s.flowerSpeed(now, 3.85, 0, 0);
                if (s.leftFlower() && !leftAggressiveChecked) {
                    check(s.flowerSpeed(now + 500 * MS, 1.0, 0, 0) == .60,
                            "second flower keeps aggressive contact speed");
                    check(s.flowerSpeed(now + 500 * MS, .5, 0, 0) == .60,
                            "second flower stays aggressive to the final quarter inch");
                    leftAggressiveChecked = true;
                }
                if (elapsed == 10) {
                    check(cap == .60, "push");
                    check(s.flowerSpeed(now, 3, .8, 0) == .20, "sideways push");
                }
                if (shortPush) {
                    atGoal = false;
                    arrived = s.shortContact(now, 3.85, 0, 0, 0, 0);
                    check(arrived == (elapsed >= 360), "short push recovery");
                }
            }
            if (before == FLOWER_COLLECT || before == FLOWER_FINISH) {
                check(s.loaderDown() && s.intakeRunning() && !s.open(), "collection outputs");
                if (shortPush) atGoal = s.nearGoal(3.85, 0);
                if (before == FLOWER_COLLECT && !s.leftFlower()) {
                    // 18:45 run: reached (44.35,127.34), then rolled back within 335 ms.
                    double x = elapsed < 330 ? 44.352 : 44.297;
                    double y = elapsed < 330 ? 127.342 : 125.441;
                    atGoal = s.nearGoalXY(44 - x, 128 - y, -.95);
                    check(atGoal, "top flower rollback canceled collection");
                    check(!s.nearGoalXY(.8, 2.56, 0) && !s.nearGoalXY(0, -2.56, 0)
                            && !s.nearGoalXY(0, 5.01, 0) && !s.nearGoalXY(0, 2.56, 4.1),
                            "sideways, forward, distance and heading limits");
                }
                if (elapsed % 60 == 0) {
                    if (empty || (lateLoad && elapsed < 420)) s.observe(now, .7, .8, 1900, 1920);
                    else s.observe(now, 1.25, 1.15, 1720, 1760);
                }
            }
            if (before == LEFT_SHOT_RETURN || before == PARK) check(!s.loaderDown(), "loader still down");
            boolean aligned = !s.rapidTransfer() || elapsed < 900 || elapsed >= 1100;
            boolean wasOpen = s.open();
            double target = 1420;
            if (before == FLOWER_SHOT && s.leftFlower()) {
                target = s.tableShotTps(56.55, 10.62, 121.5);
                check(target > 1400 && s.tableShotTps(34, 37, 120) == 0, "park range");
            } else if (before == FAR_SHOT || before == FLOWER_SHOT) {
                double x = before == FAR_SHOT || s.leftFlower() ? 37 : 44;
                double y = x == 37 ? 120.25 : 128;
                target = s.tableShotTps(34, x, y);
                double trim = before == FAR_SHOT ? -70 : -35;
                double boost = target - GardenTestSequence.farTps(34, x, y) - 20 - trim;
                check(boost > 0 && boost < 20, "partial boost at Nectar shot");
                check(s.tableShotTps(34, 12, 132) == GardenTestSequence.farTps(34, 12, 132) + 40 + trim,
                        "corner boost once");
                check(s.tableShotTps(41, 12, 132) == 0, "invalid range must stay disabled");
            }
            // Replay the three 18:29 shooting poses with quantized Hub speeds.
            boolean table = before == FAR_SHOT || before == FLOWER_SHOT;
            if (table) {
                if (before == FAR_SHOT) target = s.tableShotTps(34.67, 37.12, 120.16);
                else if (s.leftFlower()) target = s.tableShotTps(56.73, 10.56, 121.74);
                else target = s.tableShotTps(36.11, 44.04, 125.61);
                int expected = before == FAR_SHOT ? 1396 : s.leftFlower() ? 1482 : 1421;
                check(Math.round(target) == expected, "recorded pose " + before + " target=" + target);
            }
            double measured = elapsed == 750 ? 1100 : target - 20;
            if (table && elapsed != 750) {
                measured = 20 * Math.round((target - (elapsed < 750 ? 20 : 0)) / 20);
                if (elapsed == 1200) measured += 40;
            }
            s.update(now, true, aligned, target, measured, arrived, atGoal);
            if (table && elapsed == 1200) check(!s.open(), "recovery overspeed " + before);
            if (table && elapsed == 1210) check(s.open(), "nearest speed did not reopen " + before);
            if (before == PRELOAD && !wasOpen && s.open()) {
                check(GardenTestSequence.preloadTrimDeg(true, s.pulses()) == (preloadOpens == 0 ? 4.75 : 6),
                        "first pulse trim leaked to another ball");
                check(GardenTestSequence.preloadTrimDeg(false, s.pulses()) == 6, "paired route trim");
                preloadOpens++;
            }
            if (lateExit) check(s.stage() == LEFT_APPROACH, "skipped left flower at 20.53 s");
            if (s.open()) {
                check(s.shooting() && aligned && measured > 1100, "unsafe open");
                if (before == PRELOAD) check(!s.rapidTransfer() && s.pulses() < 4, "preload must be paired");
                else check(s.rapidTransfer() && s.pulses() == 0 && elapsed >= 150, "rapid feed");
            }
            if (before == PRELOAD) {
                check(s.feedMs() == 0, "paired preload counted as rapid feed");
            }
            if (before == s.stage()) continue;
            started = ms;
            if (s.stage() == FLOWER_IN) flowers++;
            if (before == FLOWER_COLLECT && s.leftFlower())
                check(s.stage() == EXIT_FLOWER && elapsed == 1550, "left pickup must exit after one dwell");
            if (s.stage() == CLEAR_SHOT || s.stage() == FAR_CLEAR || s.stage() == FLOWER_CLEAR) {
                if (s.stage() == CLEAR_SHOT) {
                    check(before == PRELOAD && !s.rapidTransfer() && preloadOpens == 4, "paired preload");
                    check(s.pulses() == 4 && s.feedMs() == 0, "incorrect preload accounting");
                } else check(s.feedMs() == (s.leftFlower() ? 1300 : 1600), "incorrect open time");
                check(!s.open(), "clear stage left blocker open");
                volleys++;
            }
        }
        check(s.reason().contains("complete"), "failed at " + s.stage() + " " + s.reason());
        check(flowers == 2, "flower entries " + flowers);
        check(leftAggressiveChecked, "second flower aggression not checked");
        check(volleys == 4, "pickup readings canceled a volley " + volleys);
    }

    private static void checkFlowerCounts(int held) {
        GardenTestSequence s = GardenTestSequence.rapidTwoTip(0, 1400);
        int top = 0, left = 0, volleys = 0;
        for (int ms = 0; ms < 29500 && s.stage() != STOPPED; ms += 10) {
            Stage before = s.stage();
            if (before == CROSS) s.crossingPosition(70, 7, 120.25);
            if (before == LEFT_APPROACH) {
                check(!s.canRollIntoLeft(-1.52, .30, .17), "roller approach before loader");
                s.leftPosition(74);
                check(s.canRollIntoLeft(-1.52, .30, .17), "19:07 approach should roll through");
                check(!s.canRollIntoLeft(-1.52, .85, .17) && !s.canRollIntoLeft(-1.52, .3, 5)
                        && !s.canRollIntoLeft(-3, .3, .17), "unaligned approach");
            }
            boolean retry = before == FLOWER_BACK || before == FLOWER_RETURN;
            if (retry) check(s.intakeRunning() && s.loaderDown() && !s.open(), "retry outputs");
            // Simulate both retry legs remaining busy against the flower.
            s.update(ms * MS, true, true, 1420, 1400, !retry, !retry, held);
            if (before == s.stage()) continue;
            if (s.stage() == FLOWER_BACK) {
                if (s.leftFlower()) left++;
                else top++;
            }
            if (s.stage() == FLOWER_CLEAR && s.feedMs() > 0) volleys++;
        }
        int expected = held >= 0 && held < 3 ? 1 : 0;
        check(top == expected && left == expected && volleys == 2 && s.reason().contains("complete"),
                "flower retries or missed shots for count " + held);
    }

    private static void checkPickupTime(int arrival, int expected) {
        GardenTestSequence s = GardenTestSequence.rapidTwoTip(0, 1400);
        for (int ms = 0; ms < arrival; ms += 10) {
            if (s.stage() == CROSS) s.crossingPosition(70, 7, 120.25);
            if (s.stage() == LEFT_APPROACH) s.leftPosition(74);
            if (s.stage() == FLOWER_IN && s.leftFlower()) break;
            s.update(ms * MS, true, true, 1420, 1400, true, true);
        }
        s.update(arrival * MS, true, true, 1420, 1400, true, true);
        for (int dt = 10; dt <= expected; dt += 10) {
            check(s.stage() == FLOWER_COLLECT && s.leftFlower() && s.intakeRunning()
                    && s.loaderDown() && !s.open(), "left dwell " + dt);
            s.update((arrival + dt) * MS, true, true, 1420, 1400, true, true);
        }
        check(s.stage() == EXIT_FLOWER, "late pickup held past " + expected);
    }

    private static void checkParkDip() {
        GardenTestSequence s = GardenTestSequence.rapidTwoTip(0, 1400);
        for (int ms = 0; ms < 29000; ms += 10) {
            if (s.stage() == CROSS) s.crossingPosition(70, 7, 120.25);
            boolean preload = s.stage() == PRELOAD;
            s.update(ms*MS, true, true, preload ? 1420 : 1491,
                    preload ? 1400 : s.stage() == FAR_SHOT ? 1460 : 1480, true, true);
            if (!s.leftFlower() || !s.open()) continue;
            s.update((ms+80)*MS, true, true, 1491, 1440, false, true);
            check(s.open(), "ordinary speed ripple");
            s.update((ms+100)*MS, true, true, 1491, 1480, false, true);
            check(!s.open() && s.feedMs() == 100, "first parked pulse");
            s.update((ms+200)*MS, true, true, 1491, 1380, false, true);
            check(!s.open() && s.wheelCommand(1491, 1380) > 1491, "park dip");
            s.update((ms+440)*MS, true, true, 1491, 1480, false, true);
            check(!s.open() && s.feedMs() == 100, "early feed during recovery");
            s.update((ms+500)*MS, true, true, 1491, 1460, false, true);
            check(!s.open(), "premature park feed");
            s.update((ms+900)*MS, true, true, 1491, 1480, false, true);
            check(s.open(), "no park recovery");
            return;
        }
        throw new AssertionError("no park shot");
    }

    private static void checkFinalPark() {
        for (boolean interrupted : new boolean[]{false, true}) {
            GardenTestSequence s = GardenTestSequence.rapidTwoTip(0, 1400);
            int firstOpen = -1, closed = -1;
            for (int ms = 0; ms < 29500 && s.stage() != STOPPED; ms += 10) {
                Stage before = s.stage();
                if (before == CROSS) s.crossingPosition(70, 7, 120.25);
                if (before == FLOWER_COLLECT) s.observe(ms * MS, 1.5, 1.5, 1600, 1600);
                if (before == LEFT_SHOT_RETURN) ms = interrupted ? 24500 : 28300;
                boolean aim = !interrupted || firstOpen < 0 || ms - firstOpen < 300;
                s.update(ms * MS, true, aim, 1460, 1440, true, true);
                if (s.leftFlower() && s.open() && firstOpen < 0) firstOpen = ms;
                if (!aim) check(!s.open(), "lost aim with blocker open");
                if (s.leftFlower() && s.stage() == FLOWER_CLEAR && closed < 0) {
                    closed = ms;
                    check(firstOpen >= 0 && (interrupted ? closed - firstOpen == 3400 : ms == 29250),
                            "final volley exceeded park budget");
                }
                check(s.stage() != PARK, "second drive after park");
                if (s.stage() == STOPPED) check(!s.open() && ms - closed == 100, "delayed finish");
            }
            check(closed > 0 && s.reason().contains("complete"), "no final park");
        }
    }

    private static void checkTip(Stage detect) {
        GardenTestSequence s = GardenTestSequence.rapidTwoTip(0, 1400);
        boolean parked = false, cleared = false;
        int frames = 0;
        for (int ms = 0; ms < 29500 && s.stage() != STOPPED; ms += 10) {
            Stage stage = s.stage();
            if (stage == CROSS) {
                check(s.preSpinTps() > 0, "cross spin delayed");
                s.crossingPosition(70, 7, 120.25);
            }
            if (stage == SQUARE_UP) check(s.nearGoal(.77, 0) && !s.nearGoal(1.1, 0), "staging");
            if (stage == detect && (detect == FLOWER_CLEAR || s.open() || frames > 0) && ms % 30 == 0) {
                s.observeTableTilt(ms*MS, ++frames, 62 + frames);
            }
            if (stage == EXIT_FLOWER) cleared = true;
            if (stage == PARK) {
                check(!s.loaderDown() && !s.open(), "unsafe park");
                parked = true;
            }
            s.update(ms*MS, true, true, 1420, 1400, true, true);
            check(!s.leftFlower(), "left after tilt");
            if (s.parkingForTip()) check(!s.open(), "feeding after tilt");
        }
        check(parked && s.reason().contains("complete") && cleared == (detect != FAR_SHOT), "tip branch " + detect);
    }

    private static void checkTiltEvidence() {
        GardenTestSequence s = GardenTestSequence.rapidTwoTip(0, 1400);
        for (int i = 0; i < 10; i++) s.observeTableTilt(i*20*MS, 1, 120);
        s.observeTableTilt(200*MS, 2, Double.NaN);
        s.observeTableTilt(230*MS, 3, 75);
        s.observeTableTilt(260*MS, 4, 75);
        s.observeTableTilt(290*MS, 5, 10);
        s.observeTableTilt(330*MS, 6, 100);
        s.observeTableTilt(500*MS, 7, 100);
        check(!s.parkingForTip(), "false tilt");
        checkTip(FAR_SHOT);
        checkTip(FLOWER_SHOT);
        checkTip(FLOWER_CLEAR);
    }

    private static void checkGardenSpeed() {
        GardenTestSequence s = GardenTestSequence.rapidTwoTip(0, 1400);
        int ms = 0;
        while (s.stage() != FAR_SHOT && ms < 10000) {
            if (s.stage() == CROSS) s.crossingPosition(70, 7, 120.25);
            boolean preload = s.stage() == PRELOAD;
            s.update(ms * MS, true, true, preload ? 1420 : 1465,
                    preload ? 1400 : 1440, true, true);
            ms += 10;
        }
        check(s.stage() == FAR_SHOT, "garden setup");
        for (int i = 0; i < 60; i++, ms += 10)
            s.update(ms * MS, true, true, 1465, 1400, false, true);
        s.update(ms * MS, true, true, 1465, 1440, false, true);
        check(s.open(), "first garden feed");
        s.update((ms+20)*MS, true, true, 1465, 1340, false, true);
        s.update((ms+120)*MS, true, true, 1465, 1300, false, true);
        check(s.wheelCommand(1465, 1300) >= 1465, "lost recovery command");
        s.update((ms+220)*MS, true, true, 1465, 1460, false, true);
        check(s.open() && s.wheelCommand(1465, 1460) <= 1472.5, "late boost");
        s.update((ms+230)*MS, true, true, 1465, 1471, false, true);
        check(s.open(), "6 TPS encoder variation interrupted garden feed");
        s.update((ms+240)*MS, true, true, 1465, 1500, false, true);
        check(!s.open() && s.wheelCommand(1465, 1500) <= 1465, "garden overspeed");
        s.update((ms+260)*MS, true, true, 1465, 1460, false, true);
        check(s.open(), "garden recovery");
        for (int dt = 270; dt <= 820; dt += 10) {
            s.update((ms+dt)*MS, true, true, 1465, 1460, false, true);
            check(s.open(), "late taper changed blocker threshold");
            double command = s.wheelCommand(1465, 1460);
            if (s.feedMs() < 500) check(command >= 1465, "early garden reduction");
            else check(command <= 1455, "late recovery command");
        }
        check(s.feedMs() >= 500, "late garden window not exercised");
    }

    private static void checkRecovery() {
        NectarControl c = new NectarControl();
        check(!c.waitForDrivePose(0, true, false, 30, 70, 0), "healthy drive");
        check(c.waitForDrivePose(20*MS, false, false, 0, 0, 0), "bad read");
        check(c.waitForDrivePose(40*MS, true, false, 0, 0, 0), "reset origin");
        check(c.waitForDrivePose(60*MS, true, false, 80, 90, 0), "pose jump");
        for (int i = 1; i <= 3; i++)
            check(c.waitForDrivePose((60+20*i)*MS, true, false, 30, 71+i, 0) == (i < 3), "moving recovery");
        check(c.waitForDrivePose(140*MS, false, false, 0, 0, 0), "second fault");
        for (int i = 0; i < 8; i++)
            check(c.waitForDrivePose((440+i*20)*MS, true, false, 30, 74, 0), "long fault needs rest");

        NectarAim a = new NectarAim();
        check(!a.canSampleRapid(true, true, 5, 0), "early aim");
        check(a.canSampleRapid(true, true, 5, 450*MS), "settling");
        for (int i = 1; i <= 3; i++) a.observe(i, 0, (450+i*20)*MS);
        check(a.settled(510*MS), "verified");
        check(!a.canSampleRapid(true, false, 5, 520*MS) && !a.settled(520*MS), "lost tag");
        check(a.canSampleRapid(true, true, 5, 540*MS), "unnecessary second servo dwell");
        for (int i = 1; i <= 3; i++) {
            a.observe(i+3, 0, (540+i*20)*MS);
            check(a.settled((540+i*20)*MS) == (i == 3), "need three new frames");
        }
        check(!a.canSampleRapid(true, true, 8, 620*MS), "turret moved");
        a.prepositioned(12, 630*MS);
        check(a.canSampleRapid(true, true, 12, 1200*MS) && !a.settled(1200*MS), "preaim bypassed vision");
        a.seedTop(-6, -1);
        check(a.trim() == -7 && !a.settled(1210*MS), "top offset and fresh images");
    }

    private static void checkBatteryCompensation() {
        NectarControl controller = new NectarControl();
        check(controller.feedforward(10) == 10, "no-sensor baseline");
        controller.sampleBattery(Double.NaN);
        check(controller.feedforward(10) == 10, "invalid first sample");

        NectarControl nominal = new NectarControl();
        nominal.sampleBattery(13);
        check(Math.abs(nominal.feedforward(10) - 10) < 1e-6, "13 V calibration point");
        NectarControl low = new NectarControl();
        low.sampleBattery(12);
        check(Math.abs(low.feedforward(10) - 10 * 13.0 / 12) < 1e-6, "12 V compensation");
        low.sampleBattery(Double.NaN);
        check(Math.abs(low.feedforward(10) - 10 * 13.0 / 12) < 1e-6, "hold last valid voltage");
        NectarControl high = new NectarControl();
        high.sampleBattery(14);
        check(Math.abs(high.feedforward(10) - 10 * 13.0 / 14) < 1e-6, "14 V compensation");
        NectarControl filtered = new NectarControl();
        filtered.sampleBattery(13);
        filtered.sampleBattery(12);
        check(Math.abs(filtered.feedforward(10) - 10 * 13.0 / 12.75) < 1e-6, "voltage smoothing");
    }

    public static void main(String[] args) {
        checkBatteryCompensation();
        checkTiltEvidence();
        checkGardenSpeed();
        checkRecovery();
        check(GardenTestSequence.parkShotTps(56.55, 10.62, 121.5) > 1400, "park speed");
        check(GardenTestSequence.parkShotTps(56.55, 37, 120) == 0, "wrong position");
        check(GardenTestSequence.parkShotTps(34, 10.62, 121.5) == 0, "wrong range");
        for (int count = -1; count <= 4; count++) checkFlowerCounts(count);
        checkPickupTime(19950, 1550);
        checkPickupTime(21250, 1000);
        checkPickupTime(22000, 780);
        checkParkDip();
        checkFinalPark();
        run(false, false, false);
        run(true, false, false);
        run(true, true, false);
        run(false, false, true);
        run(true, true, true); // Single intake pass stops short at both flowers.
        System.out.println("Paired preload, rapid table feeds, missed pickups, short contact, both flowers and park passed");
    }
}
