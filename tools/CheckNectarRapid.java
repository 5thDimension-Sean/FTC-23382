import org.firstinspires.ftc.teamcode.pedro.GardenTestSequence;
import org.firstinspires.ftc.teamcode.pedro.GardenTestSequence.Stage;
import static org.firstinspires.ftc.teamcode.pedro.GardenTestSequence.Stage.*;

/** Simulation of the rapid auto. No FTC hardware or Android runtime needed. */
public class CheckNectarRapid {
    private static final long MS = 1_000_000L;

    private static void check(boolean ok, String message) {
        if (!ok) throw new AssertionError(message);
    }

    private static void run(boolean retry, boolean empty, boolean shortPush) {
        GardenTestSequence s = GardenTestSequence.rapidTwoTip(0, 1400);
        int openings = 0, secondClosed = -1;
        int backs = 0, volleys = 0, started = 0, flowers = 0;
        for (int ms = 0; ms < 29500 && s.stage() != STOPPED; ms += 10) {
            long now = ms * MS;
            Stage before = s.stage();
            // Replay the 12:03 run that previously went straight to park.
            boolean lateExit = before == EXIT_FLOWER && !s.leftFlower() && !retry && !shortPush;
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
            if (before == FLOWER_IN || before == FLOWER_RETURN) {
                check(s.loaderDown(), "loader up on entry");
                double cap = s.flowerSpeed(now, 3.85, 0, 0);
                if (elapsed == 10) {
                    check(cap == (before == FLOWER_IN ? .60 : .50), "push");
                    check(s.flowerSpeed(now, 3, .8, 0) == .20, "sideways push");
                }
                if (shortPush && (before == FLOWER_IN || empty)) {
                    atGoal = false;
                    arrived = s.shortContact(now, 3.85, 0, 0, 0, 0);
                    check(arrived == (elapsed >= (before == FLOWER_IN ? 360 : 310)), "short push recovery");
                }
            }
            if (before == FLOWER_COLLECT || before == FLOWER_FINISH) {
                if (elapsed % 60 == 0) {
                    if (empty || (retry && before == FLOWER_COLLECT)) s.observe(now, .7, .8, 1900, 1920);
                    else s.observe(now, 1.25, 1.15, 1720, 1760);
                }
            }
            if (before == FLOWER_BACK) check(s.loaderDown(), "loader lost on retry");
            if (before == LEFT_SHOT_RETURN || before == PARK) check(!s.loaderDown(), "loader still down");
            boolean aligned = !s.rapidTransfer() || elapsed < 900 || elapsed >= 1100;
            boolean wasOpen = s.open();
            double measured = before == PRELOAD ? 1420 : elapsed == 750 ? 1100 : 1440;
            s.update(now, true, aligned, 1460, measured, arrived, atGoal);
            if (lateExit) check(s.stage() == LEFT_APPROACH, "skipped left flower at 20.53 s");
            if (s.open()) {
                check(s.shooting() && aligned && measured > 1100, "unsafe open");
                if (before == PRELOAD) {
                    check(!s.rapidTransfer(), "rapid preload");
                    if (!wasOpen && ++openings == 3)
                        check(secondClosed >= 0 && ms - secondClosed >= 300, "missing pair recovery");
                } else {
                    check(s.rapidTransfer() && s.pulses() == 0 && elapsed >= 150, "rapid table feed");
                }
            }
            if (before == PRELOAD && wasOpen && !s.open() && s.pulses() == 2) secondClosed = ms;
            if (before == s.stage()) continue;
            started = ms;
            if (s.stage() == FLOWER_IN) flowers++;
            if (s.stage() == FLOWER_BACK) backs++;
            if (s.stage() == CLEAR_SHOT || s.stage() == FAR_CLEAR || s.stage() == FLOWER_CLEAR) {
                if (s.stage() == CLEAR_SHOT) {
                    check(openings == 4 && s.pulses() == 4 && !s.open() && !s.rapidTransfer(), "paired preload");
                } else check(s.feedMs() == (s.leftFlower() ? 1300 : 1600) && !s.open(), "incorrect open time");
                volleys++;
            }
        }
        check(s.reason().contains("complete"), "failed at " + s.stage() + " " + s.reason());
        check(flowers == 2 && backs == (retry || shortPush ? 2 : 0), "flower retries " + backs);
        check(volleys == (empty ? 2 : 4), "volleys " + volleys);
    }

    private static void checkFinalPark() {
        for (boolean interrupted : new boolean[]{false, true}) {
            GardenTestSequence s = GardenTestSequence.rapidTwoTip(0, 1400);
            int firstOpen = -1, closed = -1;
            for (int ms = 0; ms < 29500 && s.stage() != STOPPED; ms += 10) {
                Stage before = s.stage();
                if (before == CROSS) s.crossingPosition(70, 7, 120.25);
                if (before == FLOWER_COLLECT) s.observe(ms * MS, 1.5, 1.5, 1600, 1600);
                if (before == LEFT_SHOT_RETURN) ms = interrupted ? 24500 : 26800;
                boolean aim = !interrupted || firstOpen < 0 || ms - firstOpen < 300;
                s.update(ms * MS, true, aim, 1460, before == PRELOAD ? 1420 : 1440, true, true);
                if (s.leftFlower() && s.open() && firstOpen < 0) firstOpen = ms;
                if (!aim) check(!s.open(), "lost aim with blocker open");
                if (s.leftFlower() && s.stage() == FLOWER_CLEAR && closed < 0) {
                    closed = ms;
                    check(firstOpen >= 0 && (interrupted ? closed - firstOpen == 1650 : ms == 27650),
                            "final volley exceeded park budget");
                }
                if (s.stage() == PARK) check(!s.open() && ms - closed == 100, "delayed park");
            }
            check(closed > 0 && s.reason().contains("complete"), "no final park");
        }
    }

    public static void main(String[] args) {
        checkFinalPark();
        run(false, false, false);
        run(true, false, false);
        run(true, true, false);
        run(false, false, true);
        run(true, true, true); // Both physical pushes stop short at both flowers.
        System.out.println("Paired preload, rapid feed, missed pickups, short contact, both flowers and park passed");
    }
}
