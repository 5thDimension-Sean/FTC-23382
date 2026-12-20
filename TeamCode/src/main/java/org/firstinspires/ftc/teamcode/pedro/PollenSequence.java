package org.firstinspires.ftc.teamcode.pedro;

/** TeleOp estimate from shared-axle load. Used only to ease intake pressure while closed. */
public final class PollenSequence {
    private static final long HEAVY_NS = 150_000_000L;
    private static final long STACK_NS = 300_000_000L;
    private long loadedSince = -1, heavySince = -1;
    private boolean stacked;

    public boolean stacked() { return stacked; }

    public void observe(boolean enabled, double amps, long ageMs, long now) {
        if (!enabled) {
            stacked = false;
            loadedSince = heavySince = -1;
            return;
        }
        if (stacked) return;
        // Three sustained ~4.3 A. Two and spaced pollen only briefly crossed 4 A.
        boolean fresh = ageMs >= 0 && ageMs <= 100 && Double.isFinite(amps);
        if (!fresh || amps < 4.0) loadedSince = -1;
        else if (loadedSince == -1) loadedSince = now;
        if (!fresh || amps < 5.5) heavySince = -1;
        else if (heavySince == -1) heavySince = now;
        if ((loadedSince != -1 && now - loadedSince >= STACK_NS)
                || (heavySince != -1 && now - heavySince >= HEAVY_NS)) {
            stacked = true;
            loadedSince = heavySince = -1;
        }
    }
}
