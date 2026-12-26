package org.firstinspires.ftc.teamcode.pedro;

/** Tracks yellow events and sustained occupancy at the third ramp position. */
public final class PollenCounter {
    public enum Reading { UNKNOWN, CLEAR, OTHER, YELLOW, BLOCKED }
    private static final long CLEAR_MS = 80;
    private static final long MATCH_MS = 1500;
    private static final long OCCUPIED_MS = 500;
    private long occupiedSince = -1, lastSample = -1;
    private long clearSince = -1, firstOccupied = -1, lastSeen = -1;
    private boolean armed;
    private int arrivals, withSightings;

    public static boolean candidate(int id, int yellowId, int width, int height) {
        int small = Math.min(width, height);
        return id == yellowId && small >= 8 && Math.max(width, height) <= 1.5 * small;
    }

    /** Initial thresholds for normalized RGB and a REV distance reading in cm. */
    public static Reading classify(double cm, double r, double g, double b) {
        if (Double.isNaN(cm) || cm < 0) return Reading.UNKNOWN;
        if (cm > 5) return Reading.CLEAR;
        if (!(r + g + b > 0)) return Reading.UNKNOWN;
        return Math.min(r, g) > 1.6 * b && r >= 0.7 * g && r <= 1.8 * g
                ? Reading.YELLOW : Reading.OTHER;
    }

    // Either polarity is possible. Reject weak calibration and ambiguous midpoints.
    public static Reading laser(double volts, double empty, double blocked) {
        if (!Double.isFinite(volts) || !Double.isFinite(empty) || !Double.isFinite(blocked)
                || Math.abs(blocked - empty) < 0.1) return Reading.UNKNOWN;
        double fraction = (volts - empty) / (blocked - empty);
        return fraction >= 0.6 ? Reading.BLOCKED : fraction <= 0.4 ? Reading.CLEAR : Reading.UNKNOWN;
    }

    public void floor(int visible, long ms) {
        if (visible > 0) lastSeen = ms;
    }

    public void ramp(Reading reading, long ms) {
        if (lastSample >= 0 && ms - lastSample > 150) {
            occupiedSince = clearSince = -1;
        }
        lastSample = ms;
        boolean occupied = reading == Reading.YELLOW || reading == Reading.BLOCKED;
        if (occupied) {
            if (occupiedSince < 0) occupiedSince = ms;
        } else {
            occupiedSince = -1;
        }
        if (reading == Reading.CLEAR) {
            if (clearSince < 0) clearSince = ms;
            if (ms - clearSince >= CLEAR_MS) armed = true;
        } else {
            clearSince = -1;
        }
        if (!armed || !occupied) {
            firstOccupied = -1;
            return;
        }
        if (firstOccupied < 0 || ms - firstOccupied > 100) {
            firstOccupied = ms;
            return;
        }
        arrivals++;
        if (lastSeen >= 0 && ms >= lastSeen && ms - lastSeen <= MATCH_MS) withSightings++;
        armed = false;
        firstOccupied = -1;
    }

    public boolean sustainedOccupancy() {
        return occupiedSince >= 0 && lastSample - occupiedSince >= OCCUPIED_MS;
    }

    public boolean armed() { return armed; }
    public int arrivals() { return arrivals; }
    public int withSightings() { return withSightings; }
}
