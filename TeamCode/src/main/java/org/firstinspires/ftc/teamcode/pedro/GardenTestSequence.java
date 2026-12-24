package org.firstinspires.ftc.teamcode.pedro;

/** First red 3-tip test. Counts completed servo pulses, not sensed balls. */
public final class GardenTestSequence {
    public enum Stage { WAIT_PINPOINT, PRELOAD, CLEAR_SHOT, GARDEN, COLLECT, BACK_UP, REENTER, CROSS, FAR_SHOT, FAR_CLEAR, FLOWER_IN, FLOWER_COLLECT,
        FLOWER_BACK, FLOWER_RETURN, FLOWER_FINISH, FLOWER_SHOT, FLOWER_CLEAR, STOPPED }
    private PairBlocker gate = PairBlocker.autonomous(PairBlocker.Mode.PAIRED);
    private Stage stage = Stage.WAIT_PINPOINT;
    private long since;
    private long readySince = -1;
    private long lostAt = -1;
    public boolean recoveringPose() { return lostAt >= 0; }
    private boolean open;
    private int pulses;
    private String reason = "";
    private String status = "Waiting for Pinpoint";
    private final double minimumTps;

    private final boolean retryEnabled;
    private boolean retried;
    private long lightSince = -1, lastSample = -1;
    private int lightSamples;

    public static final boolean DEFAULT_RETRY_ENABLED = true;
    public GardenTestSequence(long now, boolean retryEnabled, double minimumTps) {
        if (!Double.isFinite(minimumTps) || minimumTps <= 0) throw new IllegalArgumentException("Feed speed");
        this.minimumTps = minimumTps;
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
        return lightSamples >= 4 && now - lastSample <= 150_000_000L
                && lastSample - lightSince >= 200_000_000L;
    }
    public double feedFloor() {
        if (stage == Stage.PRELOAD || stage == Stage.CLEAR_SHOT) return minimumTps + 20;
        if (stage == Stage.FAR_SHOT || stage == Stage.FAR_CLEAR) return minimumTps + 40;
        return minimumTps;
    }

    public boolean intakeRunning() {
        return stage != Stage.WAIT_PINPOINT && stage != Stage.STOPPED && !recoveringPose();
    }

    // Deploy while approaching, independently of the tighter final pose tolerance.
    public void approachFlower(double remaining, double lateralError, double headingErrorDeg) {
        if (stage == Stage.FLOWER_IN && remaining >= 0 && remaining <= 2.25
                && Math.abs(lateralError) <= 1.25 && Math.abs(headingErrorDeg) <= 4) deployed = true;
    }

    public Stage stage() { return stage; }
    private boolean deployed;
    public boolean loaderDown() { return deployed; }
    public boolean open() { return open; }
    public int pulses() { return pulses; }
    public String reason() { return reason; }
    public String status() { return status; }

    // Only this stationary approach uses the close-range extension below 36 in.
    public static double farTps(double range, double x, double y) {
        if (!Double.isFinite(range) || range < 29 || range > 39 || !Double.isFinite(x + y)) return 0;
        return Math.round(ShotTable.TRIAL_UNALIGNED.extendedSpeed(range)
                + ShotTable.trialZoneAdjustment(true, x, y, false));
    }

    private void enter(Stage next, long now) {
        // Stay deployed until a future departure path clears the flower.
        if (next == Stage.FLOWER_COLLECT) deployed = true;
        if (next == Stage.FAR_SHOT || next == Stage.FLOWER_SHOT) {
            gate = PairBlocker.autonomous(PairBlocker.Mode.PAIRED);
            pulses = 0;
            readySince = -1;
        }
        stage = next;
        status = next.name();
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
        // A stationary, closed gate can wait out a transient Pinpoint fault.
        // Never continue a drive or an interrupted pulse on an uncertain pose.
        boolean table = stage == Stage.FAR_SHOT || stage == Stage.FLOWER_SHOT;
        if (!localized && stage != Stage.WAIT_PINPOINT) {
            if (!table || open || (pulses != 0 && pulses != 2)) {
                stop("lost localization");
                return;
            }
            if (lostAt < 0) lostAt = now;
        }
        // A dropped aim check between pulses should pause the closed gate, not end auto.
        if (table && localized && !open && pulses > 0 && !shotAligned && lostAt < 0) {
            lostAt = now;
            readySince = -1;
        }
        if (recoveringPose()) {
            if (now - lostAt >= 2_500_000_000L || elapsed >= 8) {
                stop("pose or table aim recovery timeout");
                return;
            }
            status = "reacquiring Pinpoint and table aim";
            if (!localized || !shotAligned || !atGoal) {
                readySince = -1;
                return;
            }
            if (readySince < 0) readySince = now;
            if (now - readySince < 600_000_000L) return;
            lostAt = -1;
        }
        switch (stage) {
            case WAIT_PINPOINT:
                if (localized && shotAligned) enter(Stage.PRELOAD, now);
                else if (elapsed >= 3) stop(localized ? "check start pose" : "Pinpoint not ready");
                break;
            case FLOWER_SHOT:
                if (!atGoal) {
                    stop("lost flower alignment");
                    return;
                }
                // Fall through to the same four-pulse gate as both earlier shots.
            case FAR_SHOT:
            case PRELOAD:
                if (elapsed >= 8) {
                    stop("timeout: " + status);
                    return;
                }
                if (!shotAligned || !Double.isFinite(target) || target <= 0) {
                    readySince = -1;
                    status = !shotAligned ? (stage == Stage.PRELOAD ? "start heading" : "table aim") : "invalid target";
                    if (open || pulses > 0) stop(status);
                    return;
                }
                if (readySince < 0) readySince = now;
                if (!Double.isFinite(measured) || measured < 100) {
                    status = "no flywheel speed";
                    if (open || pulses > 0) stop(status);
                    return;
                }
                if (stage != Stage.PRELOAD && pulses == 0 && !open && now - readySince < 600_000_000L) {
                    status = "table aim settling";
                    return;
                }
                // Check every preload and garden ball, but never extend an open pulse.
                double floor = feedFloor();
                if (!open && (stage != Stage.FLOWER_SHOT || pulses == 0) && measured < floor) {
                    status = pulses == 0 ? "below feed speed" : "recovery below feed speed";
                    return;
                }
                boolean next = gate.update(true, target, measured, now, floor);
                status = gate.phase();
                if (pulses == 2 && !next && measured < floor) status = "recovery below feed speed";
                if (open && !next && ++pulses == 4) {
                    enter(stage == Stage.FLOWER_SHOT ? Stage.FLOWER_CLEAR
                            : stage == Stage.FAR_SHOT ? Stage.FAR_CLEAR : Stage.CLEAR_SHOT, now);
                }
                open = next;
                break;
            case FAR_CLEAR:
                if (!atGoal) stop("lost flower approach");
                else if (elapsed >= .25) enter(Stage.FLOWER_IN, now);
                break;
            case FLOWER_IN:
                // atGoal is the same 1.25 inch / 4 degree window used at path completion.
                if (atGoal) deployed = true;
                // Fall through to the shared path checks.
            case FLOWER_BACK:
            case FLOWER_RETURN:
                if (pathDone && atGoal) {
                    enter(stage == Stage.FLOWER_IN ? Stage.FLOWER_COLLECT
                            : stage == Stage.FLOWER_BACK ? Stage.FLOWER_RETURN : Stage.FLOWER_FINISH, now);
                } else if (pathDone) stop("missed flower waypoint");
                else if (elapsed >= 2) stop("flower path timeout");
                break;
            case FLOWER_COLLECT:
            case FLOWER_FINISH:
                if (!atGoal) stop("lost flower alignment");
                else if (stage == Stage.FLOWER_COLLECT && elapsed >= 1.5) enter(Stage.FLOWER_BACK, now);
                else if (stage == Stage.FLOWER_FINISH && elapsed >= 1.25) enter(Stage.FLOWER_SHOT, now);
                break;
            case FLOWER_CLEAR:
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
                if (retryEnabled && !retried && elapsed >= .25 && lightLoad(now)) {
                    retried = true;
                    enter(Stage.BACK_UP, now);
                } else if (elapsed >= (retried ? .30 : .55)) enter(Stage.CROSS, now);
                break;
        }
    }
}
