package org.firstinspires.ftc.teamcode.pedro;

import org.firstinspires.ftc.teamcode.pedro.subsystem.HiveTarget;
import org.firstinspires.ftc.teamcode.pedro.GardenTestSequence.Stage;

public final class CheckHiveDown {
    private static final long MS = 1_000_000L;

    private static void check(boolean ok) {
        if (!ok) throw new AssertionError();
    }

    private static GardenTestSequence approach() {
        GardenTestSequence pickup = GardenTestSequence.topPickup(0, 0, 1400);
        check(pickup.stage() == Stage.SQUARE_UP && pickup.loaderDown());
        pickup.update(0, true, false, 0, 0, true, true);
        check(pickup.stage() == Stage.FLOWER_IN);
        return pickup;
    }

    private static void checkPickup() {
        GardenTestSequence shortPush = approach();
        shortPush.flowerSpeed(MS, 3.85, 0, 0);
        check(!shortPush.shortContact(10*MS, 3.85, 0, 0, 0, 0));
        check(shortPush.shortContact(370*MS, 3.85, 0, 0, 0, 0));
        shortPush.update(370*MS, true, false, 0, 0, true, false);
        check(shortPush.stage() == Stage.FLOWER_FINISH && shortPush.nearGoalXY(0, 3.85, 0));
        shortPush.update(780*MS, true, false, 0, 0, true, true, -1);
        check(shortPush.stage() == Stage.FLOWER_SHOT);

        GardenTestSequence retry = approach();
        retry.update(500*MS, true, false, 0, 0, true, true);
        check(retry.stage() == Stage.FLOWER_COLLECT);
        retry.update(900*MS, true, false, 0, 0, true, true, 2);
        check(retry.stage() == Stage.FLOWER_FINISH);
        retry.update(1310*MS, true, false, 0, 0, true, true, 2);
        check(retry.stage() == Stage.FLOWER_BACK);
        retry.update(1520*MS, true, false, 0, 0, false, false, 2);
        check(retry.stage() == Stage.FLOWER_RETURN);
        retry.update(1880*MS, true, false, 0, 0, false, false, 2);
        check(retry.stage() == Stage.FLOWER_FINISH);
        retry.update(2300*MS, true, false, 0, 0, true, true, 2);
        check(retry.stage() == Stage.FLOWER_SHOT);
    }

    public static void main(String[] args) {
        checkPickup();
        check(HiveDownVolley.targetTps(42.02,58.36,131.91) == 1420);
        check(HiveDownVolley.targetTps(35,58.36,131.91) == 0);
        check(HiveDownVolley.targetTps(Double.NaN,58.36,131.91) == 0);
        check(HiveDownVolley.targetTps(42.02,Double.NaN,131.91) == 0);
        HiveTarget tags = new HiveTarget();
        tags.update(false, false, HiveTarget.Row.SCORING_TABLE, 1, 0);
        tags.update(false, false, HiveTarget.Row.SCORING_TABLE, 1, 50 * MS);
        check(!tags.confirmed());
        check(!tags.update(false, false, HiveTarget.Row.SCORING_TABLE, 2, 80 * MS) && tags.confirmed());
        tags.update(false, false, HiveTarget.Row.AMBIGUOUS, 3, 100 * MS);
        check(!tags.confirmed());

        for (int batch = 0; batch < 2; batch++) {
            HiveDownVolley v = new HiveDownVolley();
            int openings = 0;
            for (int ms = 0; ms <= 4000; ms += 10) {
                boolean before = v.open();
                v.update(ms >= 500, 1440, ms < 750 ? 1200 : ms < 850 ? 1500 : 1440, ms * MS);
                if (ms < 850) check(!v.open());
                if (v.open() && !before) openings++;
            }
            check(openings == 4 && v.attempts() == 4 && v.complete() && !v.open());
        }
        HiveDownVolley interrupted = new HiveDownVolley();
        interrupted.update(true, 1440, 1440, 0);
        interrupted.update(true, 1440, 1440, 160 * MS);
        check(interrupted.open());
        interrupted.update(false, 1440, 1440, 170 * MS);
        check(!interrupted.open() && interrupted.attempts() == 1);
        interrupted.update(true, 1440, 1440, 500 * MS);
        check(!interrupted.open());
        interrupted.update(true, 1440, 1440, 660 * MS);
        check(interrupted.open());
        System.out.println("Flower contact and retry, Hive row, two 4-pulse volleys, speed interlocks and interruption passed");
    }
}
