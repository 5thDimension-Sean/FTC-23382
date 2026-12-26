package org.firstinspires.ftc.teamcode.pedro;

/** Estimates inventory from distinct ramp obstructions and commanded roller direction. */
public final class PollenCounter {
    public enum Reading { UNKNOWN, CLEAR, BLOCKED }
    private static final long CLEAR_MS = 80;
    private static final long FOURTH_CLEAR_MS = 30;
    private boolean fourthGap, gapLoaded;
    private static final long MATCH_MS = 1500;
    private static final long OCCUPIED_MS = 500;
    private long occupiedSince = -1, lastSample = -1;
    private long clearSince = -1, firstOccupied = -1, lastSeen = -1;
    private boolean armed;
    private int arrivals, withSightings, estimate, firstDirection;

    public static boolean candidate(int id, int yellowId, int width, int height) {
        int small = Math.min(width, height);
        return id == yellowId && small >= 8 && Math.max(width, height) <= 1.5 * small;
    }

    public void floor(int visible, long ms) {
        if (visible > 0) lastSeen = ms;
    }

    public void ramp(Reading reading, long ms, int direction) {
        ramp(reading, ms, direction, false);
    }

    // Calibrated for the 1400 TPS intake test. Three balls can also load the
    // rollers, so load only corroborates a short gap, never a pickup by itself.
    public static boolean loaded(double target, double left, double right, double amps, long ageMs) {
        double speed = (left + right) / 2;
        return target == 1400 && ageMs >= 0 && ageMs <= 100 && amps >= 3.6
                && left > 0 && right > 0 && speed >= 800 && speed <= 1220;
    }

    public void ramp(Reading reading, long ms, int direction, boolean loaded) {
        // Outtake is an explicit inventory reset, even if no ball crosses D0.
        if (direction < 0) {
            estimate = arrivals = withSightings = 0;
            occupiedSince = lastSample = clearSince = firstOccupied = lastSeen = -1;
            armed = fourthGap = gapLoaded = false;
            return;
        }
        if (lastSample >= 0 && ms - lastSample > 150) {
            occupiedSince = clearSince = -1;
            fourthGap = false;
        }
        boolean eligible = estimate == 3 && direction > 0 && reading != Reading.UNKNOWN;
        if (!eligible) fourthGap = false;
        if (reading == Reading.CLEAR && clearSince < 0) {
            fourthGap = eligible && sustainedOccupancy();
            gapLoaded = false;
        }
        // Require load on both sides of a short gap, not every sample while
        // the stack shifts. A single clear sample cannot qualify.
        if (fourthGap && reading == Reading.CLEAR && loaded) gapLoaded = true;
        long previousSample = lastSample;
        lastSample = ms;
        boolean occupied = reading == Reading.BLOCKED;
        if (occupied) {
            if (occupiedSince < 0) occupiedSince = ms;
        } else {
            occupiedSince = -1;
        }
        if (reading == Reading.CLEAR) {
            if (clearSince < 0) clearSince = ms;
            if (ms - clearSince >= CLEAR_MS) armed = true;
        } else {
            if (clearSince >= 0 && (previousSample == clearSince || ms - clearSince < FOURTH_CLEAR_MS
                    || !gapLoaded)) fourthGap = false;
            clearSince = -1;
        }
        if ((!armed && !(fourthGap && loaded)) || !occupied) {
            firstOccupied = -1;
            return;
        }
        if (firstOccupied < 0 || ms - firstOccupied > 100) {
            firstOccupied = ms;
            firstDirection = direction;
            return;
        }
        // Consume each obstruction once, including idle events. A held ball
        // must not become a new pickup when the intake is switched on.
        if (direction > 0 && direction == firstDirection) {
            estimate = Math.min(4, estimate + 1);
        }
        arrivals++;
        if (lastSeen >= 0 && ms >= lastSeen && ms - lastSeen <= MATCH_MS) withSightings++;
        armed = false;
        fourthGap = false;
        firstOccupied = -1;
    }

    public boolean sustainedOccupancy() {
        return occupiedSince >= 0 && lastSample - occupiedSince >= OCCUPIED_MS;
    }

    public int estimate() { return estimate; }
    public boolean armed() { return armed; }
    public int arrivals() { return arrivals; }
    public int withSightings() { return withSightings; }
}
