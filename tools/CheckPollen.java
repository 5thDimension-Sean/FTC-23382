package org.firstinspires.ftc.teamcode.pedro;

import static org.firstinspires.ftc.teamcode.pedro.PollenCounter.Reading.*;

public final class CheckPollen {
    private static void check(boolean ok, String name) {
        if (!ok) throw new AssertionError(name);
    }

    private static void pickup(PollenCounter p, int start, boolean seenOnRamp, boolean seenAtIntake) {
        for (int t = 0; t < 400; t += 20) {
            p.sample(seenOnRamp && t >= 200 && t < 300 ? BLOCKED : CLEAR,
                    seenAtIntake && t >= 80 && t < 160 ? BLOCKED : CLEAR, start + t, 1, false);
        }
    }

    private static void checkTeleOp() {
        int pickup = PollenCounter.teleOpDirection(true, false, false, false);
        int idle = PollenCounter.teleOpDirection(false, false, false, false);
        int waiting = PollenCounter.teleOpDirection(true, false, false, true);
        int firing = PollenCounter.teleOpDirection(true, false, true, true);
        int reverse = PollenCounter.teleOpDirection(false, true, true, false);
        check(pickup == 1 && idle == 0 && waiting == 0, "pickup, RT toggle and spin-up");
        check(firing == -1 && reverse == -1, "shot feed and outtake reset");
        check(PollenCounter.teleOpDirection(false, false, true, false) == 0, "open with rollers off");
        check(PollenCounter.teleOpDirection(true, false, true, false) == -1, "manual feed");
        for (int reset : new int[]{firing, reverse}) {
            PollenCounter p = new PollenCounter();
            for (int i = 0; i < 3; i++) {
                pickup(p, i * 400, i != 1, true);
                check(p.estimate() == i + 1, "D2 recovers missed D0 without doubling " + i);
            }
            check(p.rampCount() == 2 && p.intakePasses() == 3, "independent counts");
            p.sample(CLEAR, BLOCKED, 1200, pickup, false);
            p.sample(CLEAR, CLEAR, 1220, pickup, false);
            p.sample(CLEAR, CLEAR, 1300, pickup, false);
            check(p.estimate() == 3, "ignore single D2 flicker");
            p.sample(CLEAR, BLOCKED, 1310, pickup, false);
            p.sample(CLEAR, BLOCKED, 1348, pickup, false);
            check(p.estimate() == 3, "debounce D2");
            p.sample(CLEAR, BLOCKED, 1360, pickup, false);
            check(p.estimate() == 4 && !p.fromLoad(), "fourth despite shifted ramp, no motor load");
            p.sample(CLEAR, CLEAR, 1380, pickup, false);
            p.sample(CLEAR, CLEAR, 1400, idle, false);
            p.sample(BLOCKED, BLOCKED, 1500, waiting, false);
            check(p.estimate() == 4, "hold through motion, intake toggle and spin-up");
            p.sample(UNKNOWN, UNKNOWN, 1600, reset, false);
            check(p.estimate() == 0 && p.intakePasses() == 0, "reset without a reading");
            for (int t = 1620; t < 2100; t += 20) {
                p.sample(BLOCKED, BLOCKED, t, t < 1750 ? waiting : pickup, false);
            }
            check(p.estimate() == 0, "ignore exiting balls until clear");
            pickup(p, 2100, true, true);
            check(p.estimate() == 1, "first pickup after reset");
        }
    }

    private static void checkIntakeBeam() {
        PollenCounter p = new PollenCounter();
        for (int t = 0; t < 600; t += 20) p.sample(BLOCKED, BLOCKED, t, 1, false);
        check(p.estimate() == 0, "stuck high on startup");
        pickup(p, 600, true, true);
        pickup(p, 1000, true, true);
        // The third ball briefly covers both beams as the ramp turns blue.
        for (int t = 1400; t <= 1500; t += 20) p.sample(BLOCKED, BLOCKED, t, 1, false);
        check(p.estimate() == 3, "third ball overlap");
        for (int t = 1520; t <= 1640; t += 20) p.sample(BLOCKED, CLEAR, t, 1, false);
        check(p.estimate() == 3 && p.intakePasses() == 3, "third cleared intake");
        p.sample(BLOCKED, BLOCKED, 1660, 1, false);
        p.sample(UNKNOWN, UNKNOWN, 1680, 1, false);
        p.sample(BLOCKED, BLOCKED, 1720, 1, false);
        check(p.estimate() == 3, "failed reads cannot confirm D2");
        p.sample(BLOCKED, CLEAR, 1740, 1, false);
        p.sample(BLOCKED, CLEAR, 1800, 1, false);
        p.sample(BLOCKED, BLOCKED, 1820, 1, false);
        p.sample(BLOCKED, BLOCKED, 2050, 1, false);
        check(p.estimate() == 3, "sample gap cannot confirm D2");
        p.sample(BLOCKED, CLEAR, 2070, 0, false);
        p.sample(BLOCKED, CLEAR, 2170, 0, false);
        for (int t = 2190; t <= 2500; t += 20) p.sample(BLOCKED, BLOCKED, t, 0, false);
        check(p.estimate() == 3, "no idle pickup");
        p.sample(CLEAR, CLEAR, 2520, 1, false);
        p.sample(CLEAR, CLEAR, 2580, 1, false);
        p.sample(CLEAR, BLOCKED, 2600, 1, false);
        p.sample(UNKNOWN, UNKNOWN, 2630, 1, false);
        p.sample(CLEAR, BLOCKED, 2660, 1, false);
        check(p.estimate() == 3, "recheck hold time after missing read");
        p.sample(CLEAR, BLOCKED, 2710, 1, false);
        check(p.estimate() == 4, "fourth still present after fresh readings");

        PollenCounter merged = new PollenCounter();
        pickup(merged, 0, true, true);
        for (int t = 400; t < 600; t += 20) {
            merged.sample(BLOCKED, BLOCKED, t, 1, false);
            check(merged.estimate() < 4, "brief overlap with missed passes");
        }
        merged.sample(BLOCKED, BLOCKED, 600, 1, false);
        check(merged.estimate() == 4, "held at both positions despite merged passes");

        PollenCounter bounce = new PollenCounter();
        for (int t = 0; t < 400; t += 10) {
            boolean covered = t >= 100 && t < 240 && t != 160 && t != 170;
            bounce.sample(CLEAR, covered ? BLOCKED : CLEAR, t, 1, false);
        }
        check(bounce.estimate() == 1 && bounce.intakePasses() == 1, "short clear is one pass");
    }

    private static void checkFirstTwo() {
        PollenCounter p = new PollenCounter();
        p.sample(CLEAR, CLEAR, 0, 1, false);
        p.sample(CLEAR, CLEAR, 100, 1, false);
        p.sample(CLEAR, BLOCKED, 120, 1, false);
        p.sample(CLEAR, BLOCKED, 200, 1, false);
        check(p.estimate() == 0, "held on D2 is not a completed first pass");
        p.sample(CLEAR, CLEAR, 210, 1, false);
        check(p.estimate() == 1, "first solid pass counts on release without D0");
        p.sample(CLEAR, BLOCKED, 230, 1, false);
        p.sample(BLOCKED, BLOCKED, 270, 1, false);
        p.sample(BLOCKED, BLOCKED, 310, 1, false);
        p.sample(CLEAR, CLEAR, 320, 1, false);
        p.sample(CLEAR, CLEAR, 400, 1, false);
        check(p.estimate() == 1 && p.intakePasses() == 1, "D2 bounce and late D0 are one ball");
        p.sample(CLEAR, BLOCKED, 440, 1, false);
        p.sample(CLEAR, BLOCKED, 520, 1, false);
        p.sample(CLEAR, CLEAR, 560, 1, false);
        check(p.estimate() == 2, "second solid pass counts on release without D0");
        p.sample(CLEAR, BLOCKED, 760, 1, false);
        p.sample(CLEAR, BLOCKED, 850, 1, false);
        p.sample(CLEAR, CLEAR, 880, 1, false);
        p.sample(CLEAR, CLEAR, 940, 1, false);
        check(p.estimate() == 2, "sample gap cannot re-count a consumed pass");

        // D2 was already covered at startup. D0 got ball one, D2 alone got ball two.
        PollenCounter split = new PollenCounter();
        split.sample(CLEAR, BLOCKED, 0, 0, false);
        split.sample(CLEAR, BLOCKED, 100, 1, false);
        split.sample(BLOCKED, CLEAR, 180, 1, false);
        split.sample(BLOCKED, CLEAR, 220, 1, false);
        split.sample(CLEAR, CLEAR, 260, 1, false);
        split.sample(CLEAR, CLEAR, 380, 1, false);
        check(split.estimate() == 1 && split.intakePasses() == 0, "D0 only first");
        split.sample(CLEAR, BLOCKED, 440, 1, false);
        split.sample(CLEAR, BLOCKED, 550, 1, false);
        split.sample(CLEAR, CLEAR, 580, 1, false);
        check(split.estimate() == 2 && split.rampCount() == 1 && split.intakePasses() == 1,
                "two independent pickups, one per sensor");
        split.sample(BLOCKED, CLEAR, 620, 1, false);
        split.sample(BLOCKED, CLEAR, 650, 1, false);
        check(split.estimate() == 2, "delayed confirmation of second stays orange");
        split.sample(UNKNOWN, UNKNOWN, 700, -1, false);
        check(split.estimate() == 0, "clear paired evidence on feed or outtake");

        // Replay the 53 ms gap from the driving log with and without D0 support.
        for (boolean crossing : new boolean[]{true, false}) {
            PollenCounter quick = new PollenCounter();
            quick.sample(CLEAR, CLEAR, 8600, 1, false);
            quick.sample(CLEAR, CLEAR, 8700, 1, false);
            quick.sample(CLEAR, BLOCKED, 8750, 1, false);
            quick.sample(CLEAR, BLOCKED, 8877, 1, false);
            quick.sample(CLEAR, CLEAR, 8884, 1, false);
            quick.sample(crossing ? BLOCKED : CLEAR, BLOCKED, 8937, 1, false);
            quick.sample(crossing ? BLOCKED : CLEAR, BLOCKED, 8951, 1, false);
            quick.sample(CLEAR, BLOCKED, 9051, 1, false);
            quick.sample(CLEAR, CLEAR, 9114, 1, false);
            quick.sample(CLEAR, CLEAR, 9160, 1, false);
            check(quick.estimate() == (crossing ? 2 : 1), "single clear gap needs D0 evidence");
        }
    }

    public static void main(String[] args) {
        checkTeleOp();
        checkIntakeBeam();
        checkFirstTwo();
        check(PollenCounter.candidate(4, 4, 24, 20), "round yellow");
        check(!PollenCounter.candidate(2, 4, 24, 20), "other ID");
        check(!PollenCounter.candidate(4, 4, 40, 10), "stripe");
        check(!PollenCounter.candidate(4, 4, 5, 5), "speck");
        PollenCounter p = new PollenCounter();
        p.sample(BLOCKED, CLEAR, 0, 1, false);
        p.sample(BLOCKED, CLEAR, 10, 1, false);
        check(p.arrivals() == 0, "start occupied");
        p.sample(CLEAR, CLEAR, 20, 1, false);
        p.sample(CLEAR, CLEAR, 110, 1, false);
        p.floor(2, 120);
        p.floor(0, 220);
        p.sample(BLOCKED, CLEAR, 230, 1, false);
        p.sample(UNKNOWN, CLEAR, 240, 1, false);
        check(p.arrivals() == 0, "glitch and camera alone");
        p.sample(BLOCKED, CLEAR, 250, 1, false);
        p.sample(BLOCKED, CLEAR, 260, 1, false);
        p.sample(BLOCKED, CLEAR, 270, 1, false);
        p.sample(CLEAR, CLEAR, 280, 1, false);
        p.sample(CLEAR, CLEAR, 300, 1, false);
        p.sample(BLOCKED, CLEAR, 310, 1, false);
        p.sample(BLOCKED, CLEAR, 320, 1, false);
        check(p.arrivals() == 1 && p.withSightings() == 1, "held and bounce");
        p.sample(CLEAR, CLEAR, 400, 1, false);
        p.sample(CLEAR, CLEAR, 500, 1, false);
        p.sample(BLOCKED, CLEAR, 2000, 1, false);
        p.sample(BLOCKED, CLEAR, 2010, 1, false);
        check(p.arrivals() == 2 && p.withSightings() == 1, "expired sighting");
        check(!p.sustainedOccupancy(), "brief pass");
        for (int t = 2100; t <= 2600; t += 50) p.sample(BLOCKED, CLEAR, t, 1, false);
        check(p.sustainedOccupancy() && p.arrivals() == 2, "held third pollen");
        p.sample(CLEAR, CLEAR, 2650, 1, false);
        check(!p.sustainedOccupancy(), "unloaded");
        for (int t = 2700; t <= 3500; t += 50) p.sample(UNKNOWN, CLEAR, t, 1, false);
        check(!p.sustainedOccupancy() && p.arrivals() == 2, "ignore failed reads");
        p.sample(BLOCKED, CLEAR, 3550, 1, false);
        p.sample(BLOCKED, CLEAR, 4200, 1, false);
        check(!p.sustainedOccupancy(), "sampling gap");
        for (int t = 4300; t <= 4900; t += 50) p.sample(BLOCKED, CLEAR, t, 1, false);
        check(p.sustainedOccupancy(), "sustained laser");
        p.sample(CLEAR, CLEAR, 4950, 1, false);
        check(!p.sustainedOccupancy(), "laser cleared");
        PollenCounter q = new PollenCounter();
        int t = 0;
        for (int direction : new int[]{0, 1, 1, 1, 1, 1, -1, -1, -1, -1, -1}) {
            int before = q.estimate();
            q.sample(CLEAR, CLEAR, t, direction, false);
            q.sample(CLEAR, CLEAR, t + 90, direction, false);
            q.sample(BLOCKED, CLEAR, t + 100, direction, false);
            q.sample(BLOCKED, CLEAR, t + 115, direction, false);
            q.sample(BLOCKED, CLEAR, t + 125, 1, false);
            check(q.estimate() == (direction < 0 ? 0 : Math.min(3, before + direction)), "inventory");
            t += 150;
        }
        check(PollenCounter.passing(1400, 1260, 1240, 3.16, 7), "brief loaded pass");
        check(!PollenCounter.passing(1400, 1260, 1240, 3.16, 90), "stale pass");
        PollenCounter fast = new PollenCounter();
        fast.sample(CLEAR, CLEAR, 0, 1, false);
        fast.sample(CLEAR, CLEAR, 90, 1, false);
        fast.sample(BLOCKED, CLEAR, 110, 1, false);
        fast.sample(BLOCKED, CLEAR, 125, 1, false);
        fast.sample(CLEAR, CLEAR, 140, 1, false);
        fast.sample(CLEAR, CLEAR, 155, 1, false);
        fast.sample(BLOCKED, CLEAR, 170, 1, true);
        check(fast.estimate() == 1, "short bounce under load");
        fast.sample(CLEAR, CLEAR, 190, 1, false);
        fast.sample(CLEAR, CLEAR, 220, 1, false);
        fast.sample(BLOCKED, CLEAR, 245, 1, false);
        fast.sample(CLEAR, CLEAR, 260, 1, false);
        check(fast.estimate() == 1, "unsupported single reading");
        fast.sample(CLEAR, CLEAR, 350, 1, false);
        fast.sample(BLOCKED, CLEAR, 380, 1, true);
        check(fast.estimate() == 2, "single reading with motor evidence");
        fast.sample(CLEAR, CLEAR, 400, 1, false);
        fast.sample(CLEAR, CLEAR, 425, 1, false);
        fast.sample(BLOCKED, CLEAR, 450, 1, false);
        fast.sample(BLOCKED, CLEAR, 465, 1, false);
        check(fast.estimate() == 3, "two readings after fast gap");
        PollenCounter missed = new PollenCounter();
        IntakeCompression load = new IntakeCompression();
        for (int ms = 0; ms <= 1200; ms += 20) {
            missed.sample(CLEAR, CLEAR, ms, 1, false);
            load.update(ms, true, 1400, 1310, 1330, 2.5, 0);
            missed.observeCompression(load, CLEAR);
        }
        check(missed.estimate() == 1 && missed.fromLoad(), "missed first beam");
        missed.sample(BLOCKED, CLEAR, 1220, 1, false);
        missed.sample(BLOCKED, CLEAR, 1240, 1, false);
        check(missed.estimate() == 1, "late crossing counted twice");
        for (int ms : new int[]{1800, 2100}) {
            missed.sample(CLEAR, CLEAR, ms, 1, false);
            missed.sample(CLEAR, CLEAR, ms + 100, 1, false);
            missed.sample(BLOCKED, CLEAR, ms + 130, 1, false);
            missed.sample(BLOCKED, CLEAR, ms + 160, 1, false);
        }
        for (int ms = 2280; ms < 6000; ms += 20) {
            boolean heavy = ms >= 4800 || (ms >= 3500 && ms < 3700);
            int speed = heavy ? 1040 : 1140;
            missed.sample(BLOCKED, CLEAR, ms, 1, false);
            load.update(ms, true, 1400, speed, speed, heavy ? 4.9 : 4.1, 0, true, missed.estimate() == 3);
            missed.observeCompression(load, BLOCKED);
            check(missed.estimate() == 3, "roller load alone cannot turn green");
        }
        check(missed.estimate() == 3, "no fourth without D2");
        missed.sample(BLOCKED, CLEAR, 6000, -1, false);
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
                rolling.sample(beam, CLEAR, ms, 1, true);
                motor.update(ms, true, 1400, speed, speed, fourth ? 4.9 : 3.9, 0, true, rolling.estimate() == 3);
                rolling.observeCompression(motor, beam);
                if (ms >= 1800 && ms < 4800) check(rolling.estimate() == 3, "rolling stack");
            }
            check(rolling.arrivals() > 4, "repeated beam crossings");
            check(rolling.estimate() == 3, "rolling stack plus extra load cannot turn green");
            rolling.sample(BLOCKED, BLOCKED, 6000, 1, false);
            rolling.sample(BLOCKED, BLOCKED, 6050, 1, false);
            check(rolling.estimate() == 4 && !rolling.fromLoad(), "D2 fourth after rolling");
            rolling.sample(CLEAR, CLEAR, 6100, -1, false);
            rolling.sample(CLEAR, CLEAR, 6200, 1, false);
            rolling.sample(CLEAR, CLEAR, 6300, 1, false);
            rolling.sample(BLOCKED, CLEAR, 6320, 1, false);
            rolling.sample(BLOCKED, CLEAR, 6340, 1, false);
            check(rolling.estimate() == 1, "outtake clears rolling stack");
        }
        System.out.println("Pollen checks passed");
    }
}
