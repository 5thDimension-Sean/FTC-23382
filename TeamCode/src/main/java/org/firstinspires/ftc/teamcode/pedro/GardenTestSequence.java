package org.firstinspires.ftc.teamcode.pedro;

/** First red 3-tip test. Counts completed servo pulses, not sensed balls. */
public final class GardenTestSequence {
    public enum Stage { WAIT_PINPOINT, PRELOAD, CLEAR_SHOT, GARDEN, COLLECT, BACK_UP, REENTER, CROSS, FAR_SHOT, FAR_CLEAR, FLOWER_IN, FLOWER_COLLECT,
        FLOWER_BACK, FLOWER_RETURN, FLOWER_FINISH, FLOWER_SHOT, FLOWER_CLEAR, EXIT_FLOWER, PARK, STOPPED }
    private PairBlocker gate = PairBlocker.autonomous(PairBlocker.Mode.PAIRED);
    private Stage stage = Stage.WAIT_PINPOINT;
    private long since;
    private final long started;
    private boolean briefAimLoss;
    public boolean reacquireTags(long now) {
        return recoveringPose() && (!briefAimLoss || now - lostAt >= 350_000_000L);
    }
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
    private long settledSince = -1, lastSettleSample = -1;

    public static final double ARRIVAL_IN = 1.25;

    private long correctingSince = -1;
    private long flowerPushStart = -1;

    // The flower sits along +Y. Give each inbound leg one short push near contact.
    // A stall or noisy distance reading must not restart the timer.
    public double flowerSpeed(long now, double forwardIn, double lateralIn, double headingDeg) {
        if ((stage != Stage.FLOWER_IN && stage != Stage.FLOWER_RETURN) || !deployed
                || !(forwardIn > .5 && forwardIn <= 3 && Math.abs(lateralIn) <= .75
                && Math.abs(headingDeg) <= 4)) return .20;
        if (flowerPushStart < 0) flowerPushStart = now;
        return now - flowerPushStart < 250_000_000L ? .30 : .20;
    }

    // The table volley uses the measured pivot and tag trim, not the nominal endpoint.
    // Use the same tolerance for arrival, shooting and clearance before the flower.
    public boolean nearGoal(double distance, double headingDeg) {
        boolean crossing = stage == Stage.CROSS || stage == Stage.FAR_SHOT || stage == Stage.FAR_CLEAR;
        // Flower contact varies with the loader. Keep the same window through
        // both pickup dwells and the final aim check, but not the reverse path.
        boolean flower = stage == Stage.FLOWER_IN || stage == Stage.FLOWER_COLLECT
                || stage == Stage.FLOWER_RETURN || stage == Stage.FLOWER_FINISH || stage == Stage.FLOWER_SHOT;
        double tolerance = flower ? 2.5 : crossing ? 2.0 : ARRIVAL_IN;
        return distance <= tolerance && Math.abs(headingDeg) <= 4;
    }

    public boolean correcting() { return correctingSince >= 0; }

    // Pedro hold can remain busy indefinitely. After a small miss, judge the
    // correction by measured position instead of waiting on a second busy flag.
    public boolean endpointDone(long now, boolean busy, double distance, double headingDeg) {
        if (busy && !correcting()) return false;
        if (nearGoal(distance, headingDeg)) return true;
        boolean canTrim = stage == Stage.CROSS || stage == Stage.GARDEN
                || stage == Stage.BACK_UP || stage == Stage.REENTER;
        if (!canTrim || !(distance <= 3 && Math.abs(headingDeg) <= 8)) return true;
        if (!correcting()) correctingSince = now;
        return now - correctingSince >= 650_000_000L;
    }

    // A short flower path can stay busy while the chassis rests against the flower.
    public boolean settledFlower(long now, double distance, double speed, double turnDeg) {
        if (!(stage == Stage.FLOWER_IN || stage == Stage.FLOWER_BACK || stage == Stage.FLOWER_RETURN)
                || !(distance <= (stage == Stage.FLOWER_BACK ? .5 : 2.0) && speed < 2 && Math.abs(turnDeg) < 4)) {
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
        if (!Double.isFinite(remaining)) return .22;
        double u = Math.max(0, Math.min(1, (remaining - 12) / 10));
        return .22 + .18 * u * u * (3 - 2 * u);
    }

    private boolean lastPair() {
        return pulses >= 2 && (stage == Stage.PRELOAD || stage == Stage.CLEAR_SHOT
                || stage == Stage.FAR_SHOT || stage == Stage.FAR_CLEAR);
    }

    // Aim for the bottom of the final pair's window once recovered. Keep the same
    // command during clearance so the last ball doesn't see a fresh spin-up.
    public double wheelCommand(double target, double speed) {
        if (!Double.isFinite(target) || target <= 0) return 0;
        if (lastPair() && (speed >= feedFloor() || open || pulses == 4)) return feedFloor();
        if (!open && speed > ceiling(target)
                && (stage == Stage.PRELOAD || stage == Stage.FAR_SHOT || stage == Stage.FLOWER_SHOT))
            return feedFloor();
        // Keep the range-based request inside the permitted band at either end of the route.
        if (stage == Stage.FAR_SHOT || stage == Stage.FLOWER_SHOT)
            return Math.max(feedFloor(), Math.min(target, ceiling(target)));
        return target;
    }

    public double ceiling(double target) {
        if (stage == Stage.FLOWER_SHOT) return minimumTps + 60;
        if (stage == Stage.FAR_SHOT || lastPair()) return feedFloor() + 20;
        if (stage == Stage.PRELOAD) return minimumTps + 40;
        return target + 30;
    }

    // A sustained unloaded signature on both passes is evidence of an empty pickup.
    // Unknown or stale readings are not evidence of an empty flower.
    public boolean likelyEmpty(long now) {
        return emptySamples >= 8 && now - lastFlower <= 150_000_000L
                && lastFlower - emptySince >= 600_000_000L;
    }
    private long lightSince = -1, lastSample = -1;
    private int lightSamples;
    private long partialSince = -1;
    private int partialSamples;

    // The 18:25 three-ball pickup settled near 4.6 A with both rollers above 1300 TPS.
    // Wait until the end of the dwell before committing to the one extra pass.
    public boolean possiblePartial(long now) {
        return partialSamples >= 4 && now - lastSample <= 150_000_000L
                && lastSample - partialSince >= 200_000_000L;
    }

    public static final boolean DEFAULT_RETRY_ENABLED = true;
    public GardenTestSequence(long now, boolean retryEnabled, double minimumTps) {
        if (!Double.isFinite(minimumTps) || minimumTps <= 0) throw new IllegalArgumentException("Feed speed");
        started = now;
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
        boolean partial = left > 0 && right > 0 && left + right < 4.9
                && Double.isFinite(leftTps + rightTps) && leftTps >= 1300 && rightTps >= 1300;
        if (!partial || now - lastSample > 160_000_000L) {
            partialSince = -1;
            partialSamples = 0;
        }
        if (partial) {
            if (partialSince < 0) partialSince = now;
            partialSamples++;
        }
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
    // Overlap spin-up with the last half of the crossing and the flower pickup.
    // Only the shot stages can open the blocker.
    public double preSpinTps() {
        switch (stage) {
            case CROSS: return deployed ? minimumTps : 0;
            case FLOWER_IN:
            case FLOWER_COLLECT:
            case FLOWER_BACK: return minimumTps - 100;
            case FLOWER_RETURN:
            case FLOWER_FINISH: return minimumTps + 40;
            default: return 0;
        }
    }

    private boolean lowBattery, reducedFloor;
    private long closedSince;

    public void flowerVoltage(double volts) {
        lowBattery = volts >= 8 && volts <= 11;
    }

    public double feedFloor() {
        if (stage == Stage.FLOWER_SHOT && reducedFloor) return minimumTps + 20;
        if (stage == Stage.FAR_SHOT || stage == Stage.FAR_CLEAR) return minimumTps + 20;
        if (stage == Stage.FLOWER_SHOT || stage == Stage.FLOWER_CLEAR) return minimumTps + 40;
        return minimumTps;
    }

    public boolean intakeRunning() {
        return stage != Stage.WAIT_PINPOINT && stage != Stage.STOPPED && stage != Stage.EXIT_FLOWER
                && stage != Stage.PARK && (!recoveringPose() || briefAimLoss);
    }

    // The crossing travels monotonically toward +Y. Latch once, even if odometry jitters.
    public void crossingPosition(double y, double gardenY, double shotY) {
        if (stage == Stage.CROSS && Double.isFinite(y) && shotY > gardenY
                && y >= (gardenY + shotY) / 2 && y < shotY) deployed = true;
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

    public static double flowerShotTps(double range, double x, double y) {
        double base = farTps(range, x, y);
        return base > 0 ? base + 20 : 0;
    }

    private long aimDwellNs() {
        // Reopening already requires fresh, settled red-tag observations in aimFar.
        return stage == Stage.FAR_SHOT && pulses > 0 ? 150_000_000L : 600_000_000L;
    }

    private void enter(Stage next, long now) {
        lostAt = -1;
        briefAimLoss = false;
        if (next == Stage.PARK) deployed = false;
        if (next == Stage.FLOWER_COLLECT || next == Stage.FLOWER_FINISH) {
            emptySince = lastFlower = -1;
            emptySamples = 0;
        }
        if (next == Stage.FAR_SHOT || next == Stage.FLOWER_SHOT) {
            gate = PairBlocker.autonomous(PairBlocker.Mode.PAIRED);
            pulses = 0;
            closedSince = now;
            readySince = -1;
        }
        flowerPushStart = correctingSince = settledSince = -1;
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
        // At 10.55 V the flower wheel stalled one encoder step below the usual window.
        // Wait for full recovery first. Never lower the requested speed or raise the ceiling.
        reducedFloor = stage == Stage.FLOWER_SHOT && lowBattery && !open
                && now - closedSince >= 1_000_000_000L;
        // A stationary, closed gate can wait out a transient Pinpoint fault.
        // Never continue a drive or an interrupted pulse on an uncertain pose.
        boolean table = stage == Stage.FAR_SHOT || stage == Stage.FLOWER_SHOT;
        if (!localized && stage != Stage.WAIT_PINPOINT) {
            if (!table || open || (pulses != 0 && pulses != 2)) {
                stop("lost localization");
                return;
            }
            briefAimLoss = false;
            if (lostAt < 0) lostAt = now;
        }
        // Reserve the final three seconds for clearing the loader and parking.
        if (stage == Stage.FLOWER_SHOT && localized && atGoal && !open
                && now - started >= 26_500_000_000L) {
            enter(Stage.FLOWER_CLEAR, now);
            return;
        }
        // On a flower aim dropout, close immediately. Count the attempted pulse
        // once, since we cannot tell whether the ball has already passed.
        if (stage == Stage.FLOWER_SHOT && open && !shotAligned && localized && atGoal
                && Double.isFinite(target) && target > 0 && Double.isFinite(measured) && measured >= 100) {
            gate.closeActivePulse(now);
            closedSince = now;
            open = false;
            if (++pulses == 4) {
                enter(Stage.FLOWER_CLEAR, now);
                return;
            }
        }
        // A dropped aim check between pulses should pause the closed gate, not end auto.
        if (table && localized && !open && pulses > 0 && !shotAligned && lostAt < 0) {
            briefAimLoss = stage == Stage.FAR_SHOT && atGoal;
            lostAt = now;
            readySince = -1;
        }
        // Keep the original acquisition deadline. Allow a started pair sequence to finish
        // after interruptions, still subject to the pose and whole-auto deadlines.
        double shotLimit = stage == Stage.FAR_SHOT && pulses > 0 ? 10 : 8;
        if (recoveringPose()) {
            if (!atGoal || reacquireTags(now)) briefAimLoss = false;
            if (now - lostAt >= 2_500_000_000L || elapsed >= shotLimit) {
                if (stage == Stage.FLOWER_SHOT && localized && atGoal) enter(Stage.FLOWER_CLEAR, now);
                else stop("pose or table aim recovery timeout");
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
                // All three volleys use the autonomous pair gate.
            case FAR_SHOT:
            case PRELOAD:
                if (elapsed >= shotLimit) {
                    if (stage == Stage.FLOWER_SHOT && !open) enter(Stage.FLOWER_CLEAR, now);
                    else stop("timeout: " + status);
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
                // Do not extend a pulse already in progress.
                if (!open && measured > ceiling(target)) {
                    status = "above feed speed";
                    return;
                }
                double floor = feedFloor();
                if (!open && measured < floor) {
                    status = pulses == 0 ? "below feed speed" : "recovery below feed speed";
                    return;
                }
                boolean next = gate.update(true, target, measured, now, floor);
                status = gate.phase();
                if (pulses == 2 && !next && measured < floor) status = "recovery below feed speed";
                if (open && !next) closedSince = now;
                if (open && !next && ++pulses == 4) {
                    enter(stage == Stage.FLOWER_SHOT ? Stage.FLOWER_CLEAR
                            : stage == Stage.FAR_SHOT ? Stage.FAR_CLEAR : Stage.CLEAR_SHOT, now);
                }
                open = next;
                break;
            case FAR_CLEAR:
                if (!atGoal) stop("lost flower approach");
                else if (elapsed >= .18) enter(Stage.FLOWER_IN, now);
                break;
            case FLOWER_IN:
            case FLOWER_BACK:
            case FLOWER_RETURN:
                if (!pathDone && elapsed < 2) break;
                if (!atGoal) {
                    stop(pathDone ? "missed flower waypoint" : "flower timeout outside pickup window");
                    break;
                }
                // A busy follower at the deadline must not cancel the intake cycle.
                // After two seconds of intaking on approach, start the retry directly.
                if (stage == Stage.FLOWER_IN) {
                    enter(pathDone ? Stage.FLOWER_COLLECT : Stage.FLOWER_BACK, now);
                } else {
                    enter(stage == Stage.FLOWER_BACK ? Stage.FLOWER_RETURN : Stage.FLOWER_FINISH, now);
                }
                break;
            case FLOWER_COLLECT:
            case FLOWER_FINISH:
                if (!atGoal) stop("lost flower alignment");
                else if (stage == Stage.FLOWER_COLLECT && elapsed >= 1.5) {
                    firstPassEmpty = likelyEmpty(now);
                    enter(Stage.FLOWER_BACK, now);
                } else if (stage == Stage.FLOWER_FINISH && elapsed >= 1.25) {
                    if (firstPassEmpty && likelyEmpty(now)) enter(Stage.EXIT_FLOWER, now);
                    else enter(Stage.FLOWER_SHOT, now);
                }
                break;
            case FLOWER_CLEAR:
                if (elapsed >= .18) enter(Stage.EXIT_FLOWER, now);
                break;
            case EXIT_FLOWER:
                if (atGoal) enter(Stage.PARK, now);
                else if (pathDone || elapsed >= 1.5) stop("loader not clear of flower");
                break;
            case PARK:
                if (atGoal) stop("complete: red loading zone");
                else if (pathDone || elapsed >= 4) stop("park endpoint missed");
                break;
            case CLEAR_SHOT:
                if (elapsed >= .18) enter(Stage.GARDEN, now);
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
                        lightSamples = partialSamples = 0;
                        lightSince = partialSince = lastSample = -1;
                        enter(Stage.COLLECT, now);
                    }
                } else if (elapsed >= (stage == Stage.GARDEN ? 5 : 10)) stop("path timeout");
                break;
            case COLLECT:
                if (retryEnabled && !retried && ((elapsed >= .25 && lightLoad(now))
                        || (elapsed >= .55 && possiblePartial(now)))) {
                    retried = true;
                    enter(Stage.BACK_UP, now);
                } else if (elapsed >= (retried ? .30 : .55)) enter(Stage.CROSS, now);
                break;
        }
    }
}
