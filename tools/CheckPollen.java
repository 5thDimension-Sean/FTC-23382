package org.firstinspires.ftc.teamcode.pedro;

import static org.firstinspires.ftc.teamcode.pedro.PollenCounter.Reading.*;

public final class CheckPollen {
    private static void check(boolean ok, String name) {
        if (!ok) throw new AssertionError(name);
    }

    public static void main(String[] args) {
        check(PollenCounter.candidate(4, 4, 24, 20), "round yellow");
        check(!PollenCounter.candidate(2, 4, 24, 20), "other ID");
        check(!PollenCounter.candidate(4, 4, 40, 10), "stripe");
        check(!PollenCounter.candidate(4, 4, 5, 5), "speck");
        check(PollenCounter.classify(3, .08, .07, .02) == YELLOW, "yellow");
        check(PollenCounter.classify(3, .08, .02, .01) == OTHER, "red");
        check(PollenCounter.classify(3, .02, .03, .08) == OTHER, "blue");
        check(PollenCounter.classify(3, .08, .08, .08) == OTHER, "white");
        check(PollenCounter.classify(8, .08, .07, .02) == CLEAR, "far");
        check(PollenCounter.classify(Double.NaN, .08, .07, .02) == UNKNOWN, "invalid");
        PollenCounter p = new PollenCounter();
        p.ramp(YELLOW, 0);
        p.ramp(YELLOW, 10);
        check(p.arrivals() == 0, "start occupied");
        p.ramp(CLEAR, 20);
        p.ramp(CLEAR, 110);
        p.floor(2, 120);
        p.floor(0, 220);
        p.ramp(YELLOW, 230);
        p.ramp(OTHER, 240);
        check(p.arrivals() == 0, "glitch and camera alone");
        p.ramp(YELLOW, 250);
        p.ramp(YELLOW, 260);
        p.ramp(YELLOW, 270);
        p.ramp(CLEAR, 280);
        p.ramp(CLEAR, 300);
        p.ramp(YELLOW, 310);
        p.ramp(YELLOW, 320);
        check(p.arrivals() == 1 && p.withSightings() == 1, "held and bounce");
        p.ramp(CLEAR, 400);
        p.ramp(CLEAR, 500);
        p.ramp(YELLOW, 2000);
        p.ramp(YELLOW, 2010);
        check(p.arrivals() == 2 && p.withSightings() == 1, "expired sighting");
        check(!p.sustainedOccupancy(), "brief pass");
        for (int t = 2100; t <= 2600; t += 50) p.ramp(YELLOW, t);
        check(p.sustainedOccupancy() && p.arrivals() == 2, "held third pollen");
        p.ramp(CLEAR, 2650);
        check(!p.sustainedOccupancy(), "unloaded");
        for (int t = 2700; t <= 3500; t += 50) p.ramp(OTHER, t);
        check(!p.sustainedOccupancy() && p.arrivals() == 2, "ignore sustained non-yellow");
        p.ramp(YELLOW, 3550);
        p.ramp(YELLOW, 4200);
        check(!p.sustainedOccupancy(), "sampling gap");
        check(PollenCounter.laser(0, 0, 3) == CLEAR, "low empty");
        check(PollenCounter.laser(3, 0, 3) == BLOCKED, "high blocked");
        check(PollenCounter.laser(0, 3, 0) == BLOCKED, "low blocked");
        check(PollenCounter.laser(1, 1, 1.02) == UNKNOWN, "weak separation");
        check(PollenCounter.laser(1, Double.NaN, 2) == UNKNOWN, "uncalibrated");
        check(PollenCounter.laser(1, 0, 2) == UNKNOWN, "ambiguous");
        for (int t = 4300; t <= 4900; t += 50) p.ramp(BLOCKED, t);
        check(p.sustainedOccupancy(), "sustained laser");
        p.ramp(CLEAR, 4950);
        check(!p.sustainedOccupancy(), "laser cleared");
        System.out.println("Pollen checks passed");
    }
}
