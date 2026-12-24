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
    private long rapidLast, rapidOpenNs;
    private long settledSince = -1, lastSettleSample = -1, highSince = -1;

    // A short flower path can stay busy while the chassis rests against the flower.
    public boolean settledFlower(long now, double distance, double speed, double turnDeg) {
        if (!(stage == Stage.FLOWER_IN || stage == Stage.FLOWER_BACK || stage == Stage.FLOWER_RETURN)
                || !(distance <= .5 && speed < 2 && Math.abs(turnDeg) < 4)) {
            settledSince = -1;
            return false;
        }
        if (settledSince < 0 || now - lastSettleSample > 100_000_000L) settledSince = now;
        lastSettleSample = now;
        return now - settledSince >= 120_000_000L;
    }
    private int emptySamples;
    private long emptySince = -1, lastFlower = -1;
    private boolean firstPassEmpty;

    // Keep breakaway power, easing down before the rollers contact the garden.
    public static double gardenSpeed(double remaining) {
        if (!Double.isFinite(remaining)) return .30;
        double u = Math.max(0, Math.min(1, (remaining - 5) / 12));
        return .30 + .35 * u * u * (3 - 2 * u);
    }

    public double ceiling(double target) {
        if (stage == Stage.FAR_SHOT && !open) return target + 20;
        return stage == Stage.PRELOAD ? minimumTps + 40 : target + 30;
    }

    public double rapidSeconds() { return rapidOpenNs * 1e-9; }

    // A sustained unloaded signature on both passes is evidence of an empty pickup.
    // Unknown or stale readings are not evidence of an empty flower.
    public boolean likelyEmpty(long now) {
        return emptySamples >= 8 && now - lastFlower <= 150_000_000L
                && lastFlower - emptySince >= 600_000_000L;
    }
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
        if (stage == Stage.FLOWER_COLLECT || stage == Stage.FLOWER_FINISH) {
            if (now <= lastFlower) return;
            boolean unloaded = left > 0 && right > 0 && left + right < 2.0
                    && Double.isFinite(leftTps + rightTps) && leftTps >= 1850 && rightTps >= 1850;
            if (!unloaded || now - lastFlower > 160_000_000L) {
                emptySince = -1;
                emptySamples = 0;
            }
            lastFlower = now;
            if (unloaded) {
                if (emptySince < 0) emptySince = now;
                emptySamples++;
            }
            return;
        }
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
        if (stage == Stage.FAR_SHOT || stage == Stage.FAR_CLEAR) return minimumTps + 20;
        return minimumTps;
    }

    public boolean intakeRunning() {
        return stage != Stage.WAIT_PINPOINT && stage != Stage.STOPPED && !recoveringPose();
    }

    // Deploy while approaching, independently of the tighter final pose tolerance.
    public void approachFlower(double remaining, double lateralError, double headingErrorDeg) {
        if (stage == Stage.FLOWER_IN && remaining >= 0 && remaining <= 3.5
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
        if (!Double.isFinite(range) || range < 29 || range > 40 || !Double.isFinite(x + y)) return 0;
        return Math.round(ShotTable.TRIAL_UNALIGNED.extendedSpeed(range)
                + ShotTable.trialZoneAdjustment(true, x, y, false));
    }

    public static double gardenShotTps(double range, double x, double y) {
        double base = farTps(range, x, y);
        return base > 0 ? base + 20 : 0;
    }

    private long aimDwellNs() {
        // Reopening already requires fresh, settled red-tag observations in aimFar.
        return stage == Stage.FAR_SHOT && rapidOpenNs > 0 ? 150_000_000L : 600_000_000L;
    }

    private void enter(Stage next, long now) {
        // Stay deployed until a future departure path clears the flower.
        if (next == Stage.FLOWER_COLLECT) deployed = true;
        if (next == Stage.FLOWER_COLLECT || next == Stage.FLOWER_FINISH) {
            emptySince = lastFlower = -1;
            emptySamples = 0;
        }
        if (next == Stage.FAR_SHOT || next == Stage.FLOWER_SHOT) {
            gate = PairBlocker.autonomous(PairBlocker.Mode.PAIRED);
            pulses = 0;
            readySince = -1;
        }
        settledSince = highSince = -1;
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
        if (stage == Stage.FAR_SHOT) {
            if (open) rapidOpenNs += now - rapidLast;
            rapidLast = now;
            if (open && (!shotAligned || !localized || !atGoal)) {
                open = false;
                highSince = -1;
                lostAt = now;
                readySince = -1;
            }
        }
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
        // Keep the original acquisition deadline. Allow a started stream to finish
        // after interruptions, still subject to the pose and whole-auto deadlines.
        double shotLimit = stage == Stage.FAR_SHOT && rapidOpenNs > 0 ? 10 : 8;
        if (recoveringPose()) {
            if (now - lostAt >= 2_500_000_000L || elapsed >= shotLimit) {
                stop("pose or table aim recovery timeout");
                return;
            }
            status = "reacquiring Pinpoint and table aim";
            if (!localized || !shotAligned || !atGoal) {
                readySince = -1;
                return;
            }
            if (readySince < 0) readySince = now;
            if (now - readySince < aimDwellNs()) return;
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
                // Share the readiness checks before selecting the firing mode.
            case FAR_SHOT:
            case PRELOAD:
                if (elapsed >= shotLimit) {
                    stop("timeout: " + status);
                    return;
                }
                if (!shotAligned || (stage == Stage.FAR_SHOT && !atGoal) || !Double.isFinite(target) || target <= 0) {
                    readySince = -1;
                    status = !shotAligned ? (stage == Stage.PRELOAD ? "start heading" : "table aim") : "invalid target";
                    if (open || (pulses > 0 && stage != Stage.PRELOAD)) stop(status);
                    return;
                }
                if (readySince < 0) readySince = now;
                if (!Double.isFinite(measured) || measured < 100) {
                    status = "no flywheel speed";
                    if (open || pulses > 0) stop(status);
                    return;
                }
                if (stage != Stage.PRELOAD && pulses == 0 && !open && now - readySince < aimDwellNs()) {
                    status = "table aim settling";
                    return;
                }
                if (stage == Stage.FAR_SHOT) {
                    // Count only actual open time. There is no ball counter or pair pause.
                    if (rapidOpenNs >= 1_600_000_000L) {
                        open = false;
                        enter(Stage.FAR_CLEAR, now);
                    } else {
                        // Filter small speed spikes only during an active stream.
                        boolean above = measured > ceiling(target);
                        if (!above || !open) highSince = -1;
                        else if (highSince < 0) highSince = now;
                        boolean high = above && (!open || measured >= target + 60
                                || now - highSince >= 100_000_000L);
                        open = !high && measured >= (open ? feedFloor() - 60 : feedFloor());
                        status = high ? "rapid overspeed" : open ? "garden rapid fire" : "rapid spin-up";
                    }
                    return;
                }
                // Do not extend a pulse already in progress.
                if (!open && measured > ceiling(target)) {
                    status = "above feed speed";
                    return;
                }
                double floor = feedFloor();
                if (!open && (stage != Stage.FLOWER_SHOT || pulses == 0) && measured < floor) {
                    status = pulses == 0 ? "below feed speed" : "recovery below feed speed";
                    return;
                }
                boolean next = gate.update(true, target, measured, now, floor);
                status = gate.phase();
                if (pulses == 2 && !next && measured < floor) status = "recovery below feed speed";
                if (open && !next && ++pulses == 4) {
                    enter(stage == Stage.FLOWER_SHOT ? Stage.FLOWER_CLEAR : Stage.CLEAR_SHOT, now);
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
                else if (stage == Stage.FLOWER_COLLECT && elapsed >= 1.5) {
                    firstPassEmpty = likelyEmpty(now);
                    enter(Stage.FLOWER_BACK, now);
                } else if (stage == Stage.FLOWER_FINISH && elapsed >= 1.25) {
                    if (firstPassEmpty && likelyEmpty(now)) stop("likely empty after both flower passes");
                    else enter(Stage.FLOWER_SHOT, now);
                }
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
