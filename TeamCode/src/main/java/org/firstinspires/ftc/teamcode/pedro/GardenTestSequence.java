package org.firstinspires.ftc.teamcode.pedro;

/** First red 3-tip test. Counts completed servo pulses, not sensed balls. */
public final class GardenTestSequence {
    public enum Stage { WAIT_PINPOINT, PRELOAD, CLEAR_SHOT, GARDEN, COLLECT, BACK_UP, REENTER, CROSS, FAR_SHOT, FAR_CLEAR, STOPPED }
    private PairBlocker gate = new PairBlocker(PairBlocker.Mode.PAIRED);
    private Stage stage = Stage.WAIT_PINPOINT;
    private long since;
    private long readySince = -1;
    private boolean open;
    private int pulses;
    private String reason = "";

    private final boolean retryEnabled;
    private boolean retried;
    private long lightSince = -1, lastSample = -1;
    private int lightSamples;

    public static final boolean DEFAULT_RETRY_ENABLED = true;
    public GardenTestSequence(long now) { this(now, DEFAULT_RETRY_ENABLED); }
    public GardenTestSequence(long now, boolean retryEnabled) {
        since = now;
        this.retryEnabled = retryEnabled;
    }

    // Provisional light-load test, not a ball counter. Require both rollers spinning
    // and multiple distinct readings below the historic 4 A stack threshold.
    public void observe(long now, double left, double right, double leftTps, double rightTps) {
        if (stage != Stage.COLLECT || now <= lastSample) return;
        boolean light = left > 0 && right > 0 && left + right < 3.5
                && Double.isFinite(leftTps + rightTps) && leftTps > 500 && rightTps > 500;
        if (!light || now - lastSample > 160_000_000L) {
            lightSince = -1;
            lightSamples = 0;
        }
        lastSample = now;
        if (light) {
            if (lightSince < 0) lightSince = now;
            lightSamples++;
        }
    }

    public boolean lightLoad(long now) {
        return lightSamples >= 5 && now - lastSample <= 150_000_000L
                && lastSample - lightSince >= 350_000_000L;
    }
    public Stage stage() { return stage; }
    public boolean open() { return open; }
    public int pulses() { return pulses; }
    public String reason() { return reason; }

    // Only this stationary approach uses the close-range extension below 36 in.
    public static double farTps(double range, double x, double y) {
        if (!Double.isFinite(range) || range < 29 || range > 38 || !Double.isFinite(x + y)) return 0;
        return Math.round(ShotTable.TRIAL_UNALIGNED.extendedSpeed(range)
                + ShotTable.trialZoneAdjustment(true, x, y, false));
    }

    private void enter(Stage next, long now) {
        stage = next;
        since = now;
    }

    public void stop(String why) {
        if (stage == Stage.STOPPED) return;
        reason = stage + " - " + why;
        open = false;
        stage = Stage.STOPPED;
    }

    public void update(long now, boolean localized, boolean shotAligned, double target, double measured,
                       boolean pathDone, boolean atGoal) {
        double elapsed = (now - since) * 1e-9;
        if (stage == Stage.STOPPED) return;
        if (!localized && stage != Stage.WAIT_PINPOINT) {
            stop("lost localization");
            return;
        }
        switch (stage) {
            case WAIT_PINPOINT:
                if (localized && shotAligned) enter(Stage.PRELOAD, now);
                else if (elapsed >= 3) stop(localized ? "check start pose" : "Pinpoint not ready");
                break;
            case FAR_SHOT:
            case PRELOAD:
                if (elapsed >= 8) {
                    stop("aim, flywheel or recovery timeout");
                    return;
                }
                if (!shotAligned || !Double.isFinite(target) || target <= 0 || !Double.isFinite(measured) || measured < 100) {
                    readySince = -1;
                    if (open || pulses > 0) stop("lost shot alignment or wheel speed");
                    return;
                }
                if (pulses == 0 && !open) {
                    if (Math.abs(target - measured) > 20) {
                        readySince = -1;
                        return;
                    }
                    if (readySince < 0) readySince = now;
                    if (now - readySince < (stage == Stage.FAR_SHOT ? 600_000_000L : 80_000_000L)) return;
                }
                boolean next = gate.update(true, target, measured, now);
                if (open && !next && ++pulses == 4) {
                    enter(stage == Stage.FAR_SHOT ? Stage.FAR_CLEAR : Stage.CLEAR_SHOT, now);
                }
                open = next;
                break;
            case FAR_CLEAR:
                if (elapsed >= .25) stop("complete");
                break;
            case CLEAR_SHOT:
                if (elapsed >= .25) enter(Stage.GARDEN, now);
                break;
            case GARDEN:
            case BACK_UP:
            case REENTER:
            case CROSS:
                if (pathDone) {
                    if (!atGoal) stop("missed endpoint");
                    else if (stage == Stage.CROSS) {
                        gate = new PairBlocker(PairBlocker.Mode.PAIRED);
                        pulses = 0;
                        readySince = -1;
                        enter(Stage.FAR_SHOT, now);
                    }
                    else if (stage == Stage.BACK_UP) enter(Stage.REENTER, now);
                    else {
                        lightSamples = 0;
                        lightSince = lastSample = -1;
                        enter(Stage.COLLECT, now);
                    }
                } else if (elapsed >= (stage == Stage.GARDEN ? 5 : 10)) stop("path timeout");
                break;
            case COLLECT:
                if (elapsed >= .75) {
                    if (retryEnabled && !retried && lightLoad(now)) {
                        retried = true;
                        enter(Stage.BACK_UP, now);
                    } else enter(Stage.CROSS, now);
                }
                break;
        }
    }
}
