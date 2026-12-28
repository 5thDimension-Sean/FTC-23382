package org.firstinspires.ftc.teamcode.pedro;

import static org.firstinspires.ftc.teamcode.pedro.PollenCounter.Reading.*;

public final class CheckPollen {
    private static void check(boolean ok, String name) {
        if (!ok) throw new AssertionError(name);
    }

    private static void checkTeleOp() {
        PollenCounter counter = new PollenCounter();
        int pickup = PollenCounter.teleOpDirection(true, false, false, false);
        int idle = PollenCounter.teleOpDirection(false, false, false, false);
        int waiting = PollenCounter.teleOpDirection(true, false, false, true);
        int firing = PollenCounter.teleOpDirection(true, false, true, true);
        check(pickup == 1 && idle == 0 && waiting == 0, "pickup, RT toggle and spin-up");
        for (int i = 0; i < 4; i++) {
            int start = i * 400;
            counter.ramp(CLEAR, start, pickup);
            counter.ramp(CLEAR, start + 100, pickup);
            counter.ramp(BLOCKED, start + 120, pickup);
            counter.ramp(BLOCKED, start + 150, pickup);
            check(counter.estimate() == i + 1, "TeleOp pickup " + (i + 1));
        }
        counter.ramp(BLOCKED, 1400, idle);
        counter.ramp(CLEAR, 1500, waiting);
        check(counter.estimate() == 4, "preserve count while stopped or waiting to fire");
        counter.ramp(UNKNOWN, 1600, firing);
        check(counter.estimate() == 0, "first actual feed resets without a beam reading");
        counter.ramp(CLEAR, 1650, waiting);
        counter.ramp(CLEAR, 1750, waiting);
        counter.ramp(BLOCKED, 1770, waiting);
        counter.ramp(BLOCKED, 1790, waiting);
        check(counter.estimate() == 0, "ignore exiting balls between pulses");
        counter.ramp(UNKNOWN, 1800, firing);
        counter.ramp(CLEAR, 1900, pickup);
        counter.ramp(CLEAR, 2000, pickup);
        counter.ramp(BLOCKED, 2020, pickup);
        counter.ramp(BLOCKED, 2040, pickup);
        check(counter.estimate() == 1, "first pickup after shooting");
        counter.ramp(UNKNOWN, 2060, PollenCounter.teleOpDirection(false, true, true, false));
        check(counter.estimate() == 0, "LT outtake");
        check(PollenCounter.teleOpDirection(false, false, true, false) == 0, "open with rollers off");
        check(PollenCounter.teleOpDirection(true, false, true, false) == -1, "manual feed");
    }

    private static void checkFourthPickup(double amps, int speed, double fullAmps, int fullSpeed,
                                          int pauseMs) {
        PollenCounter p = new PollenCounter();
        IntakeCompression motor = new IntakeCompression();
        int recovery = 2700 + pauseMs;
        for (int ms = 0; ms <= recovery + 600; ms += 10) {
            boolean stable = ms < 2700 || ms >= recovery;
            boolean gap = ms < 1350 && ms % 600 < 150;
            // The stack can shift off the beam during the voltage dip.
            PollenCounter.Reading beam = gap || (ms >= recovery - 80 && ms < recovery - 40) ? CLEAR : BLOCKED;
            // One complete high-load window before the pause must not carry over.
            int tps = ms < 1350 ? 1300 : ms < 2430 ? speed : fullSpeed;
            double current = ms < 1350 ? 2.5 : ms < 2430 ? amps : fullAmps;
            motor.update(ms, true, 1400, tps, tps, current, 0, stable, p.estimate() == 3);
            p.ramp(beam, ms, 1);
            p.observeCompression(motor, beam);
            if (ms == 2400) check(Math.abs(p.referenceAmps() - amps) < 0.01, "three-ball reference");
            if (ms >= 1400 && ms < recovery + 300) check(p.estimate() == 3, "expected blue at " + ms);
            if (ms == recovery + 300 && pauseMs < 600)
                check(p.estimate() == 4 && p.fromLoad(), "two fresh windows after a brief sag");
        }
        if (pauseMs >= 600) check(p.estimate() == 3, "discard reference after prolonged sag");
        p.ramp(CLEAR, recovery + 610, -1);
        check(p.estimate() == 0 && Double.isNaN(p.referenceAmps()), "clear load on outtake");
    }

    public static void main(String[] args) {
        checkTeleOp();
        checkFourthPickup(3.4, 1270, 4.3, 1160, 320);
        checkFourthPickup(6.0, 1000, 7.8, 780, 320);
        checkFourthPickup(3.4, 1270, 4.3, 1160, 700);
        check(PollenCounter.candidate(4, 4, 24, 20), "round yellow");
        check(!PollenCounter.candidate(2, 4, 24, 20), "other ID");
        check(!PollenCounter.candidate(4, 4, 40, 10), "stripe");
        check(!PollenCounter.candidate(4, 4, 5, 5), "speck");
        PollenCounter p = new PollenCounter();
        p.ramp(BLOCKED, 0, 1);
        p.ramp(BLOCKED, 10, 1);
        check(p.arrivals() == 0, "start occupied");
        p.ramp(CLEAR, 20, 1);
        p.ramp(CLEAR, 110, 1);
        p.floor(2, 120);
        p.floor(0, 220);
        p.ramp(BLOCKED, 230, 1);
        p.ramp(UNKNOWN, 240, 1);
        check(p.arrivals() == 0, "glitch and camera alone");
        p.ramp(BLOCKED, 250, 1);
        p.ramp(BLOCKED, 260, 1);
        p.ramp(BLOCKED, 270, 1);
        p.ramp(CLEAR, 280, 1);
        p.ramp(CLEAR, 300, 1);
        p.ramp(BLOCKED, 310, 1);
        p.ramp(BLOCKED, 320, 1);
        check(p.arrivals() == 1 && p.withSightings() == 1, "held and bounce");
        p.ramp(CLEAR, 400, 1);
        p.ramp(CLEAR, 500, 1);
        p.ramp(BLOCKED, 2000, 1);
        p.ramp(BLOCKED, 2010, 1);
        check(p.arrivals() == 2 && p.withSightings() == 1, "expired sighting");
        check(!p.sustainedOccupancy(), "brief pass");
        for (int t = 2100; t <= 2600; t += 50) p.ramp(BLOCKED, t, 1);
        check(p.sustainedOccupancy() && p.arrivals() == 2, "held third pollen");
        p.ramp(CLEAR, 2650, 1);
        check(!p.sustainedOccupancy(), "unloaded");
        for (int t = 2700; t <= 3500; t += 50) p.ramp(UNKNOWN, t, 1);
        check(!p.sustainedOccupancy() && p.arrivals() == 2, "ignore failed reads");
        p.ramp(BLOCKED, 3550, 1);
        p.ramp(BLOCKED, 4200, 1);
        check(!p.sustainedOccupancy(), "sampling gap");
        for (int t = 4300; t <= 4900; t += 50) p.ramp(BLOCKED, t, 1);
        check(p.sustainedOccupancy(), "sustained laser");
        p.ramp(CLEAR, 4950, 1);
        check(!p.sustainedOccupancy(), "laser cleared");
        PollenCounter q = new PollenCounter();
        int t = 0;
        for (int direction : new int[]{0, 1, 1, 1, 1, 1, -1, -1, -1, -1, -1}) {
            int before = q.estimate();
            q.ramp(CLEAR, t, direction);
            q.ramp(CLEAR, t + 90, direction);
            q.ramp(BLOCKED, t + 100, direction);
            q.ramp(BLOCKED, t + 115, direction);
            q.ramp(BLOCKED, t + 125, 1);
            check(q.estimate() == (direction < 0 ? 0 : Math.min(4, before + direction)), "inventory");
            t += 150;
        }
        check(PollenCounter.loaded(1400, 1080, 1180, 4.1, 30), "loaded intake");
        check(!PollenCounter.loaded(1400, 1080, 1180, 4.1, 130), "stale amps");
        check(!PollenCounter.loaded(1400, 0, 0, 6, 10), "stall");
        check(PollenCounter.passing(1400, 1260, 1240, 3.16, 7), "brief loaded pass");
        check(!PollenCounter.passing(1400, 1260, 1240, 3.16, 90), "stale pass");
        PollenCounter fast = new PollenCounter();
        fast.ramp(CLEAR, 0, 1);
        fast.ramp(CLEAR, 90, 1);
        fast.ramp(BLOCKED, 110, 1);
        fast.ramp(BLOCKED, 125, 1);
        fast.ramp(CLEAR, 140, 1);
        fast.ramp(CLEAR, 155, 1);
        fast.ramp(BLOCKED, 170, 1, false, true);
        check(fast.estimate() == 1, "short bounce under load");
        fast.ramp(CLEAR, 190, 1);
        fast.ramp(CLEAR, 220, 1);
        fast.ramp(BLOCKED, 245, 1);
        fast.ramp(CLEAR, 260, 1);
        check(fast.estimate() == 1, "unsupported single reading");
        fast.ramp(CLEAR, 350, 1);
        fast.ramp(BLOCKED, 380, 1, false, true);
        check(fast.estimate() == 2, "single reading with motor evidence");
        fast.ramp(CLEAR, 400, 1);
        fast.ramp(CLEAR, 425, 1);
        fast.ramp(BLOCKED, 450, 1);
        fast.ramp(BLOCKED, 465, 1);
        check(fast.estimate() == 3, "two readings after fast gap");
        for (int test = 0; test < 6; test++) {
            PollenCounter stack = new PollenCounter();
            for (int i = 0; i < 3; i++) {
                int start = 200 * i;
                stack.ramp(CLEAR, start, 1);
                stack.ramp(CLEAR, start + 90, 1);
                stack.ramp(BLOCKED, start + 110, 1);
                stack.ramp(BLOCKED, start + 140, 1);
            }
            for (int ms = 560; ms <= 1300; ms += 20) stack.ramp(BLOCKED, ms, 1, true);
            check(stack.estimate() == 3, "sustained load alone");
            stack.ramp(CLEAR, 1320, 1, test != 5);
            if (test != 1) stack.ramp(CLEAR, test == 4 ? 1340 : 1360, 1, test < 4);
            stack.ramp(BLOCKED, 1390, 1, test != 2);
            stack.ramp(BLOCKED, 1420, test == 3 ? 0 : 1, true);
            check(stack.estimate() == (test == 0 || test == 4 ? 4 : 3), "fourth gap case " + test);
            stack.ramp(UNKNOWN, 1430, -1);
            check(stack.estimate() == 0 && stack.arrivals() == 0, "instant reverse reset");
            stack.ramp(BLOCKED, 1440, -1);
            stack.ramp(BLOCKED, 1450, 1);
            stack.ramp(BLOCKED, 1460, 1);
            check(stack.estimate() == 0, "ignore exiting ball");
            stack.ramp(CLEAR, 1500, 1);
            stack.ramp(CLEAR, 1600, 1);
            stack.ramp(BLOCKED, 1620, 1);
            stack.ramp(BLOCKED, 1640, 1);
            check(stack.estimate() == 1, "next pickup starts at one");
        }
        PollenCounter missed = new PollenCounter();
        IntakeCompression load = new IntakeCompression();
        for (int ms = 0; ms <= 1200; ms += 20) {
            missed.ramp(CLEAR, ms, 1);
            load.update(ms, true, 1400, 1310, 1330, 2.5, 0);
            missed.observeCompression(load, CLEAR);
        }
        check(missed.estimate() == 1 && missed.fromLoad(), "missed first beam");
        missed.ramp(BLOCKED, 1220, 1);
        missed.ramp(BLOCKED, 1240, 1);
        check(missed.estimate() == 1, "late crossing counted twice");
        for (int ms : new int[]{1800, 2100}) {
            missed.ramp(CLEAR, ms, 1);
            missed.ramp(CLEAR, ms + 100, 1);
            missed.ramp(BLOCKED, ms + 130, 1);
            missed.ramp(BLOCKED, ms + 160, 1);
        }
        for (int ms = 2280; ms < 6000; ms += 20) {
            boolean heavy = ms >= 4800 || (ms >= 3500 && ms < 3700);
            int speed = heavy ? 1040 : 1140;
            missed.ramp(BLOCKED, ms, 1);
            load.update(ms, true, 1400, speed, speed, heavy ? 4.9 : 4.1, 0, true, missed.estimate() == 3);
            missed.observeCompression(load, BLOCKED);
            if (ms < 5000) check(missed.estimate() == 3, "stack or brief pressure");
        }
        check(missed.estimate() == 4 && missed.fromLoad(), "fourth with blocked beam");
        missed.ramp(BLOCKED, 6000, -1);
        check(missed.estimate() == 0 && !missed.fromLoad(), "reset inferred count");
        for (boolean separate : new boolean[]{false, true}) {
            PollenCounter rolling = new PollenCounter();
            IntakeCompression motor = new IntakeCompression();
            for (int ms = 0; ms < 6000; ms += 20) {
                boolean gap = separate && ((ms >= 280 && ms < 420) || (ms >= 540 && ms < 680));
                boolean shifting = ms >= 2000 && ms % 500 < 180;
                PollenCounter.Reading beam = ms < 140 || gap || shifting ? CLEAR : BLOCKED;
                boolean fourth = ms >= 4800;
                int speed = fourth ? 1030 : 1130;
                rolling.ramp(beam, ms, 1, true, true);
                motor.update(ms, true, 1400, speed, speed, fourth ? 4.9 : 3.9, 0, true, rolling.estimate() == 3);
                rolling.observeCompression(motor, beam);
                if (ms >= 1800 && ms < 4800) check(rolling.estimate() == 3, "rolling stack");
            }
            check(rolling.arrivals() > 4, "repeated beam crossings");
            check(rolling.estimate() == 4 && rolling.fromLoad(), "fourth after rolling");
            rolling.ramp(CLEAR, 6100, -1);
            rolling.ramp(CLEAR, 6200, 1);
            rolling.ramp(CLEAR, 6300, 1);
            rolling.ramp(BLOCKED, 6320, 1);
            rolling.ramp(BLOCKED, 6340, 1);
            check(rolling.estimate() == 1, "outtake clears rolling stack");
        }
        System.out.println("Pollen checks passed");
    }
}
