package org.firstinspires.ftc.teamcode.pedro;

/** Red Nectar autonomous. Paired shots count pulses. Rapid shots track blocker-open time. */
public final class GardenTestSequence {
    public enum Stage { WAIT_PINPOINT, PRELOAD, CLEAR_SHOT, GARDEN, COLLECT, BACK_UP, REENTER, CROSS, FAR_SHOT, FAR_CLEAR, SQUARE_UP, LEFT_APPROACH, LEFT_SHOT_RETURN, FLOWER_IN, FLOWER_COLLECT,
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
    private final boolean twoTip;
    private final boolean rapid;
    private boolean parkForTip;
    private int tiltFrames;
    private long tiltStart, lastTilt;
    private double tiltFrame;

    public boolean parkingForTip() { return parkForTip; }

    // The normal inverted-tag test starts above 100 degrees. Look for sustained
    // rotation earlier, while the scoring row is still in view. Never infer a tip
    // from occlusion by a ball, the opposite row alone, or a repeated image.
    public void observeTableTilt(long now, double frame, double roll) {
        if (!rapid || left || parkForTip) return;
        parkForTip = confirmedTilt(now, frame, roll >= 60 && roll <= 180);
    }

    private boolean confirmedTilt(long now, double frame, boolean tilted) {
        if (!(frame > 0 && Double.isFinite(frame) && tilted)) {
            tiltFrames = 0;
            return false;
        }
        if (frame <= tiltFrame) return false;
        tiltFrame = frame;
        if (tiltFrames == 0 || now - lastTilt > 100_000_000L || now < lastTilt) {
            tiltStart = now;
            tiltFrames = 0;
        }
        lastTilt = now;
        return ++tiltFrames >= 3 && now - tiltStart >= 60_000_000L;
    }
    // The first wheel command runs on the same loop that enters PRELOAD.
    private FlywheelReadiness readiness = new FlywheelReadiness();
    private long feedNs, lastFeedUpdate;
    private double rapidCommand, rapidTarget;
    private boolean overspeedLock;
    // Initial four-ball transfer window. Count only time the blocker actually stayed open.
    static final long RAPID_FEED_NS = 1_600_000_000L;
    public long feedMs() { return feedNs / 1_000_000L; }
    private static boolean shooting(Stage phase) {
        return phase == Stage.PRELOAD || phase == Stage.FAR_SHOT || phase == Stage.FLOWER_SHOT;
    }

    public boolean rapidTransfer() {
        return rapid && ((stage == Stage.FAR_SHOT || stage == Stage.FLOWER_SHOT)
                || stage == Stage.FAR_CLEAR || stage == Stage.FLOWER_CLEAR);
    }

    public boolean shooting() {
        return shooting(stage);
    }
    private boolean left;
    public boolean leftFlower() { return left; }
    // Only the fully paired auto skips the left trip to reserve parking time.
    private static final long LEFT_START_LIMIT_NS = 20_500_000_000L;
    // The last volley already has the loader retracted. Leave 0.18 s to close
    // and over 1.6 s for the 26-inch park before the 29.5 s hard stop.
    private static final long LEFT_FEED_LIMIT_NS = 27_650_000_000L;
    // Rapid finishes in place. Reserve time only for closing the blocker.
    private static final long PARKED_FEED_LIMIT_NS = 29_250_000_000L;
    private long settledSince = -1, lastSettleSample = -1;

    public static final double ARRIVAL_IN = 1.25;

    private boolean correcting;
    private long flowerPushStart = -1;
    public static final double FLOWER_PULLBACK_IN = 4.0;
    public static final double FLOWER_BACK_SPEED = .35;

    // Distances are in the intake frame. Give each inbound leg one short push near contact.
    // A stall or noisy distance reading must not restart the timer.
    public double flowerSpeed(long now, double forwardIn, double lateralIn, double headingDeg) {
        boolean retry = stage == Stage.FLOWER_RETURN;
        double contactMargin = rapid && left ? .25 : .5;
        if ((!retry && stage != Stage.FLOWER_IN) || !deployed
                || !(Double.isFinite(forwardIn) && forwardIn > contactMargin
                && Math.abs(lateralIn) <= .75 && Math.abs(headingDeg) <= 4)) return .20;
        // Start the first push earlier, keeping the same physical contact target.
        if (forwardIn > (retry ? 4 : 4.5)) {
            if (flowerPushStart >= 0) return .20;
            return retry ? .30 : .35;
        }
        if (flowerPushStart < 0) flowerPushStart = now;
        long duration = retry ? 300_000_000L : 350_000_000L;
        // The first retry reached the endpoint window, then the 20% cap let
        // Pedro settle short of it. Keep the fast approach until contact range.
        if (rapid && left && forwardIn > .25) return .60;
        if (now - flowerPushStart >= duration) return .20;
        if (rapid) return .60;
        return retry ? .40 : .50;
    }

    // The table volley uses the measured pivot and tag trim, not the nominal endpoint.
    public boolean nearGoal(double distance, double headingDeg) {
        if (rapid && stage == Stage.FLOWER_IN)
            return distance <= 1.5 && Math.abs(headingDeg) <= 4;
        // The aggressive retry aims 0.5 in farther into the top flower
        // (0.75 in for the left flower). Keep a little margin for the short
        // contact push so a near-arrival doesn't route straight to EXIT_FLOWER.
        if (rapid && stage == Stage.FLOWER_RETURN)
            return distance <= 2.0 && Math.abs(headingDeg) <= 4;
        // The top flower must always get a shot attempt after its intake passes.
        // The intake path may finish short, so accept the full contact-push range
        // while the turret still aims from the measured robot pose.
        if (rapid && !left && (stage == Stage.FLOWER_FINISH || stage == Stage.FLOWER_SHOT))
            return distance <= 5.0 && Math.abs(headingDeg) <= 4;
        if (rapid && left && (stage == Stage.LEFT_SHOT_RETURN || stage == Stage.FLOWER_SHOT))
            return distance <= ARRIVAL_IN && Math.abs(headingDeg) <= 4;
        boolean crossing = stage == Stage.LEFT_SHOT_RETURN || (left && stage == Stage.FLOWER_SHOT) || stage == Stage.CROSS || stage == Stage.FAR_SHOT || stage == Stage.FAR_CLEAR;
        // Flower contact varies with the loader. Keep the same window through
        // both pickup dwells and the final aim check, but not the reverse path.
        boolean flower = stage == Stage.FLOWER_IN || stage == Stage.FLOWER_COLLECT
                || stage == Stage.FLOWER_RETURN || stage == Stage.FLOWER_FINISH || stage == Stage.FLOWER_SHOT;
        // Staging is followed by a separate lateral check before contact.
        if (rapid && (stage == Stage.SQUARE_UP || stage == Stage.LEFT_APPROACH))
            return distance <= 1.0 && Math.abs(headingDeg) <= 4;
        double tolerance = (stage == Stage.SQUARE_UP || stage == Stage.LEFT_APPROACH) ? .75
                : crossing ? 2.0 : flower ? 2.5 : ARRIVAL_IN;
        return distance <= tolerance && Math.abs(headingDeg) <= 4;
    }

    public boolean correcting() { return correcting; }

    // Pedro hold can remain busy indefinitely. After a miss, judge the
    // correction by measured position instead of waiting on a second busy flag.
    public boolean endpointDone(boolean busy, boolean atGoal) {
        if (busy && !correcting) return false;
        if (atGoal) return true;
        correcting = true;
        return false;
    }

    private boolean preloadRestart;

    // The robot is stationary here. Close an interrupted pulse exactly once.
    public void pausePreload(long now) {
        if (stage != Stage.PRELOAD) return;
        readySince = -1;
        status = "waiting for Pinpoint at start";
        preloadRestart = true;
        if (open) {
            // A paired pulse may already have released its ball. Never replay it.
            gate.closeActivePulse(now);
            open = false;
            if (++pulses == 4) enter(Stage.CLEAR_SHOT, now);
        }
    }

    public void resumeAfterBrake(long pausedNs) {
        shortSince = settledSince = -1;
        if (stage == Stage.PRELOAD || stage == Stage.CLEAR_SHOT || stage == Stage.COLLECT
                || stage == Stage.FLOWER_COLLECT || stage == Stage.FLOWER_FINISH)
            since += pausedNs; // Exclude braked time, never extend the whole-auto deadline.
    }

    // A prior run stopped 3.85 inches short. Require a completed push and
    // sustained stillness before backing away. A second miss clears the flower.
    private long shortSince = -1;
    public boolean shortContact(long now, double forward, double lateral, double turn,
                                double speed, double yawRate) {
        boolean retry = stage == Stage.FLOWER_RETURN;
        if (!rapid || (!retry && stage != Stage.FLOWER_IN) || flowerPushStart < 0
                || !(forward > .5 && forward <= (retry ? 4 : 4.5) && Math.abs(lateral) <= .75
                && Math.abs(turn) <= 4 && speed < 2 && Math.abs(yawRate) < 4)) {
            shortSince = -1;
            return false;
        }
        if (shortSince < 0) shortSince = now;
        return shortPushComplete(now);
    }

    private boolean shortPushComplete(long now) {
        return shortSince >= 0 && now - shortSince >= 200_000_000L
                && now - flowerPushStart >= (stage == Stage.FLOWER_RETURN ? 300_000_000L : 350_000_000L);
    }

    // A short flower path can stay busy while the chassis rests against the flower.
    public boolean settledFlower(long now, double distance, double speed, double turnDeg) {
        if (!(stage == Stage.FLOWER_IN || stage == Stage.FLOWER_BACK || stage == Stage.FLOWER_RETURN)
                || !(distance <= (stage == Stage.FLOWER_BACK ? .5 : rapid ? 2.5 : 2.0) && speed < 2 && Math.abs(turnDeg) < 4)) {
            settledSince = -1;
            return false;
        }
        if (settledSince < 0 || now - lastSettleSample > 100_000_000L) settledSince = now;
        lastSettleSample = now;
        return now - settledSince >= (rapid ? 70_000_000L : 120_000_000L);
    }
    // Diagnostic only. A sustained roller load can still be a partial pickup.
    private int loadedSamples;
    private long loadedSince = -1;
    public boolean flowerLoaded(long now) {
        return loadedSamples >= 4 && now - lastFlower <= 150_000_000L
                && lastFlower - loadedSince >= 200_000_000L;
    }

    private int emptySamples;
    private long emptySince = -1, lastFlower = -1;
    private boolean firstPassEmpty, leftEmpty;

    // Keep breakaway power, easing down before the rollers contact the garden.
    public static double gardenSpeed(double remaining) {
        if (!Double.isFinite(remaining)) return .22;
        double u = Math.max(0, Math.min(1, (remaining - 12) / 10));
        return .22 + .78 * u * u * (3 - 2 * u);
    }

    private boolean lastPair() {
        return pulses >= 2 && (stage == Stage.PRELOAD || stage == Stage.CLEAR_SHOT
                || stage == Stage.FAR_SHOT || stage == Stage.FAR_CLEAR);
    }

    // Keep the normal paired shots on the same bounded command used by TeleOp.
    // Rapid volleys retain their auto-specific command and recovery corrections.
    public double wheelCommand(double target, double speed) {
        return wheelCommand(target, speed, System.nanoTime());
    }

    public double wheelCommand(double target, double speed, long now) {
        if (rapidTransfer()) return rapidCommand;
        if (!Double.isFinite(target) || target <= 0) return 0;
        return readiness.driverCommand(target, speed, now);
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
        // Both short dwells must independently show unloaded rollers to skip a volley.
        return emptySamples >= (rapid ? 4 : 8) && now - lastFlower <= 150_000_000L
                && lastFlower - emptySince >= (rapid ? 180_000_000L : 600_000_000L);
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
        this(now, retryEnabled, minimumTps, false);
    }

    public GardenTestSequence(long now, boolean retryEnabled, double minimumTps, boolean twoTip) {
        this(now, retryEnabled, minimumTps, twoTip, false);
    }

    public static GardenTestSequence rapidTwoTip(long now, double minimumTps) {
        return new GardenTestSequence(now, false, minimumTps, true, true);
    }

    private GardenTestSequence(long now, boolean retryEnabled, double minimumTps, boolean twoTip, boolean rapid) {
        this.rapid = rapid;
        this.twoTip = twoTip;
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
            boolean loaded = left > 0 && right > 0 && Double.isFinite(left + right)
                    && left + right >= 2 && leftTps > 0 && rightTps > 0
                    && Double.isFinite(leftTps + rightTps) && Math.min(leftTps, rightTps) < 1850;
            if (!loaded || now - lastFlower > 160_000_000L) {
                loadedSince = -1;
                loadedSamples = 0;
            }
            if (loaded) {
                if (loadedSince < 0) loadedSince = now;
                loadedSamples++;
            }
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
            case LEFT_SHOT_RETURN: return minimumTps + 40;
            case CROSS: return rapid || deployed ? minimumTps : 0;
            case SQUARE_UP: return rapid ? minimumTps : 0;
            case FLOWER_IN:
            case FLOWER_BACK: return rapid && !left ? minimumTps + 40 : minimumTps - 100;
            case FLOWER_COLLECT: return rapid && !left ? minimumTps + 40 : minimumTps - 100;
            case FLOWER_RETURN:
            case FLOWER_FINISH: return minimumTps + 40;
            default: return 0;
        }
    }

    private static final long FLOWER_SPEED_WAIT_NS = 1_000_000_000L;
    private boolean reducedFloor;
    private long closedSince;

    public double feedFloor() {
        if (rapid && shooting() && rapidTarget > 0) return FlywheelReadiness.minimum(rapidTarget);
        if (stage == Stage.FLOWER_SHOT && reducedFloor) return minimumTps;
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

    // Lower only after leaving the top flower and turning into the left lane.
    public void leftPosition(double y) {
        if (stage == Stage.LEFT_APPROACH && Double.isFinite(y) && y <= 75) deployed = true;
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

    static final double PARK_X = 10.62, PARK_Y = 121.5;

    public static double parkShotTps(double range, double x, double y) {
        if (!(range >= 52 && range <= 60 && Math.hypot(x - PARK_X, y - PARK_Y) <= ARRIVAL_IN)) return 0;
        return Math.round(ShotTable.TRIAL_UNALIGNED.ticksPerSecond(range)
                + ShotTable.trialZoneAdjustment(true, x, y, false)) + 40;
    }

    // Apply the same transfer correction as TeleOp before the first-ball
    // reduction. An unsupported table range must keep its zero target.
    public double tableShotTps(double range, double x, double y) {
        double base = rapid && left && stage == Stage.FLOWER_SHOT ? parkShotTps(range, x, y)
                : stage == Stage.FAR_SHOT ? gardenShotTps(range, x, y) : flowerShotTps(range, x, y);
        if (!rapid || (stage != Stage.FAR_SHOT && stage != Stage.FLOWER_SHOT) || base <= 0) return base;
        double transferBoost = ShotTable.rapidFeedBoost(range, true, x, y);
        // The garden volley still flew long after the earlier reduction. Keep
        // the measured tag correction and lower only its wheel target further.
        if (stage == Stage.FAR_SHOT) return base + transferBoost - 50;
        // The first flower is the top flower, before the left flower trip.
        return base + transferBoost - (stage == Stage.FLOWER_SHOT && !left ? 10 : 0);
    }

    // The final safety volley is time-limited even if recovery interrupts it.
    private static final long FINAL_BURST_NS = 1_300_000_000L;
    private static final long FINAL_WINDOW_NS = 2_500_000_000L;
    private long firstFeedAt = -1;

    private long aimDwellNs() {
        // Rapid mode already requires a stationary turret and fresh tag samples.
        if (rapid) return 150_000_000L;
        // Reopening already requires fresh, settled red-tag observations in aimFar.
        return stage == Stage.FAR_SHOT && pulses > 0 ? 150_000_000L : 600_000_000L;
    }

    private void enter(Stage next, long now) {
        lostAt = -1;
        briefAimLoss = false;
        if (next == Stage.PARK || next == Stage.LEFT_SHOT_RETURN || next == Stage.LEFT_APPROACH) deployed = false;
        if (next == Stage.LEFT_APPROACH) left = true;
        if (next == Stage.SQUARE_UP || (left && next == Stage.FLOWER_IN)) deployed = true;
        if (next == Stage.FLOWER_COLLECT || next == Stage.FLOWER_FINISH) {
            loadedSince = -1;
            loadedSamples = 0;
            emptySince = lastFlower = -1;
            emptySamples = 0;
        }
        // Both firing modes must qualify again after each trip across the field.
        if (next == Stage.FAR_SHOT || next == Stage.FLOWER_SHOT) {
            readiness = new FlywheelReadiness();
        }
        if (rapid && (next == Stage.FAR_SHOT || next == Stage.FLOWER_SHOT)) {
            if (next == Stage.FAR_SHOT) {
                // Audience-side observations cannot confirm a scoring-table tip.
                tiltFrames = 0;
                tiltFrame = 0;
            }
            overspeedLock = false;
            pulses = 0;
            feedNs = 0;
            firstFeedAt = -1;
            lastFeedUpdate = now;
            // Carry pre-spin across the transition until the next measured target.
            rapidCommand = preSpinTps();
            rapidTarget = 0;
            readySince = -1;
        } else if (next == Stage.FAR_SHOT || next == Stage.FLOWER_SHOT) {
            gate = PairBlocker.autonomous(PairBlocker.Mode.PAIRED);
            pulses = 0;
            closedSince = now;
            readySince = -1;
        }
        correcting = false;
        shortSince = flowerPushStart = settledSince = -1;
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

    // At the diagonal garden shot the wheel recovered to 1500 on a 1465
    // request. Remove accumulated recovery boost as it returns to speed.
    private static double taperedCommand(double target, double measured, double command) {
        if (!(target > 0) || !Double.isFinite(target + measured + command)) return 0;
        double headroom = Math.max(0, 1.5 * (target - measured));
        return Math.min(command, target + headroom);
    }

    private void accountRapidFeed(long now) {
        if (open) feedNs += now - lastFeedUpdate;
        lastFeedUpdate = now;
    }

    private void rapidShot(long now, boolean localized, boolean aligned, boolean atGoal,
                           double target, double measured) {
        accountRapidFeed(now);
        boolean reservePark = stage == Stage.FLOWER_SHOT
                && now - started >= (left ? PARKED_FEED_LIMIT_NS : 26_500_000_000L);
        boolean finalVolley = left && stage == Stage.FLOWER_SHOT;
        boolean finished = finalVolley
                ? feedNs >= FINAL_BURST_NS || (firstFeedAt >= 0 && now - firstFeedAt >= FINAL_WINDOW_NS)
                : feedNs >= RAPID_FEED_NS;
        if (finished || reservePark || parkForTip) {
            open = false;
            if (!localized || !atGoal) return;
            enter(stage == Stage.FAR_SHOT ? Stage.FAR_CLEAR : Stage.FLOWER_CLEAR, now);
            return;
        }

        // Use the same first-ball reduction, transfer settling, dip recovery and
        // flywheel compensation as rapid TeleOp. Recheck pose and aim every loop.
        boolean valid = localized && aligned && atGoal && target > 0 && Double.isFinite(target);
        if (!valid) readySince = -1;
        else if (readySince < 0) readySince = now;
        boolean permitted = valid && (feedNs > 0 || now - readySince >= aimDwellNs());
        rapidTarget = readiness.burstTarget(target, measured);
        // Preload and garden use the same recovery rules at their own targets.
        boolean limitRecovery = stage == Stage.FAR_SHOT;
        if (limitRecovery) {
            if (measured > rapidTarget + 5) overspeedLock = true;
            else if (measured <= rapidTarget - 5) overspeedLock = false;
        }
        // The longer parked shot fell short when the next ball followed
        // through a deep load dip. Requalify speed before feeding again.
        boolean wheelDip = open && rapidTarget - measured >= (finalVolley ? 50 : 70);
        permitted &= !overspeedLock && !wheelDip;
        open = readiness.rapidDriverFeed(true, permitted, rapidTarget, measured, now, false);
        if (open && firstFeedAt < 0) firstFeedAt = now;
        rapidCommand = readiness.driverCommand(rapidTarget, measured, now);
        if (limitRecovery) rapidCommand = taperedCommand(rapidTarget, measured, rapidCommand);
        // Both flower shots took over a second to recover. Taper this
        // closed-blocker boost before reaching the feed window.
        if (stage == Stage.FLOWER_SHOT && !open && rapidTarget > 0 && measured > 0) {
            double extra = Math.min(45, Math.max(0, rapidTarget - measured - 20));
            if (extra > 0) rapidCommand = Math.max(rapidCommand, rapidTarget + extra);
        }
        status = !valid ? "waiting for pose and aim" : overspeedLock ? "speed settling"
                : wheelDip ? "wheel dip recovery" : !permitted ? "settling aim"
                : readiness.transferSettling(now) ? "slowing transfer" : open ? "rapid feed" : "wheel recovery";
    }

    public void update(long now, boolean localized, boolean shotAligned, double target, double measured,
                       boolean pathDone, boolean atGoal) {
        double elapsed = (now - since) * 1e-9;
        if (stage == Stage.STOPPED) return;
        if (!localized && stage == Stage.PRELOAD) {
            pausePreload(now);
            return;
        }
        if (rapid && (stage == Stage.FAR_SHOT || stage == Stage.FLOWER_SHOT)) {
            rapidShot(now, localized, shotAligned, atGoal, target, measured);
            return;
        }
        // Give each flower ball one second at the normal threshold, then accept
        // the standard feed minimum regardless of battery voltage.
        reducedFloor = stage == Stage.FLOWER_SHOT && !open && now - closedSince >= FLOWER_SPEED_WAIT_NS;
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
        // Only the top flower still needs a reverse clearance leg.
        if (stage == Stage.FLOWER_SHOT && localized && atGoal && !open
                && now - started >= (left ? LEFT_FEED_LIMIT_NS : 26_500_000_000L)) {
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
                if (localized && shotAligned) {
                    enter(Stage.PRELOAD, now);
                } else status = localized ? "check start pose" : "Pinpoint not ready";
                break;
            case FLOWER_SHOT:
                if (!atGoal) {
                    stop("lost flower alignment");
                    return;
                }
                // Fall through to the same pair gate as the preload.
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
                    readiness.driverFeed(false, target, measured, now, false);
                    gate.update(false, target, measured, now);
                    if (open || (pulses > 0 && stage != Stage.PRELOAD)) stop(status);
                    return;
                }
                if (readySince < 0) readySince = now;
                if (!Double.isFinite(measured) || measured < 100) {
                    status = "no flywheel speed";
                    readiness.driverFeed(false, target, measured, now, false);
                    gate.update(false, target, measured, now);
                    if (open || (pulses > 0 && !(stage == Stage.PRELOAD && preloadRestart))) stop(status);
                    return;
                }
                preloadRestart = false;
                if (stage != Stage.PRELOAD && pulses == 0 && !open && now - readySince < aimDwellNs()) {
                    status = "table aim settling";
                    return;
                }
                // Match TeleOp's paired sequence. The wheel must qualify against
                // its shot target, and each pair waits for the same recovery band.
                boolean ready = readiness.driverFeed(true, target, measured, now, false);
                boolean next = gate.update(ready, target, measured, now);
                status = ready ? gate.phase() : "waiting for TeleOp flywheel speed";
                if (open && !next) closedSince = now;
                if (open && !next && ++pulses == 4) {
                    enter(stage == Stage.FLOWER_SHOT ? Stage.FLOWER_CLEAR
                            : stage == Stage.FAR_SHOT ? Stage.FAR_CLEAR : Stage.CLEAR_SHOT, now);
                }
                open = next;
                break;
            case FAR_CLEAR:
                if (!atGoal) stop("lost flower approach");
                else if (elapsed >= .18) enter(parkForTip ? Stage.PARK
                        : twoTip ? Stage.SQUARE_UP : Stage.FLOWER_IN, now);
                break;
            case SQUARE_UP:
            case LEFT_APPROACH:
            case LEFT_SHOT_RETURN:
                if (!pathDone) break;
                if (!atGoal) stop("missed flower staging point");
                else if (stage == Stage.LEFT_SHOT_RETURN && rapid) {
                    if (leftEmpty || now - started + aimDwellNs() >= PARKED_FEED_LIMIT_NS)
                        stop("complete: red loading zone");
                    else enter(Stage.FLOWER_SHOT, now);
                } else if (stage == Stage.LEFT_SHOT_RETURN)
                    enter(leftEmpty || now - started + aimDwellNs() >= LEFT_FEED_LIMIT_NS ? Stage.PARK : Stage.FLOWER_SHOT, now);
                else enter(Stage.FLOWER_IN, now);
                break;
            case FLOWER_IN:
            case FLOWER_BACK:
            case FLOWER_RETURN:
                if (!pathDone) break;
                if (rapid && !left && !atGoal) {
                    // The top flower gets its shot attempt even when an intake
                    // leg ends outside the contact window. Keep the retry legs,
                    // then continue to FLOWER_FINISH instead of exiting early.
                    if (stage == Stage.FLOWER_IN) {
                        firstPassEmpty = true;
                        enter(Stage.FLOWER_BACK, now);
                    } else if (stage == Stage.FLOWER_BACK) {
                        enter(Stage.FLOWER_RETURN, now);
                    } else {
                        enter(Stage.FLOWER_FINISH, now);
                    }
                } else if (rapid && !atGoal && shortPushComplete(now)) {
                    if (stage == Stage.FLOWER_IN) {
                        firstPassEmpty = true;
                        enter(Stage.FLOWER_BACK, now);
                    } else {
                        if (left) leftEmpty = true;
                        enter(Stage.EXIT_FLOWER, now);
                    }
                } else if (!atGoal) stop("missed flower waypoint");
                else if (stage == Stage.FLOWER_IN) enter(Stage.FLOWER_COLLECT, now);
                else enter(stage == Stage.FLOWER_BACK ? Stage.FLOWER_RETURN : Stage.FLOWER_FINISH, now);
                break;
            case FLOWER_COLLECT:
            case FLOWER_FINISH:
                if (!atGoal) stop("lost flower alignment");
                else if (stage == Stage.FLOWER_COLLECT && elapsed >= (rapid ? .38 : .85)) {
                    // Always reseat the loader once on both rapid pickups.
                    if (!rapid && left) {
                        enter(Stage.EXIT_FLOWER, now);
                        break;
                    }
                    firstPassEmpty = likelyEmpty(now);
                    enter(Stage.FLOWER_BACK, now);
                } else if (stage == Stage.FLOWER_FINISH && elapsed >= (rapid ? .40 : .90)) {
                    boolean empty = firstPassEmpty && likelyEmpty(now);
                    if (left) {
                        leftEmpty = empty;
                        enter(Stage.EXIT_FLOWER, now);
                    } else if (parkForTip) {
                        enter(Stage.EXIT_FLOWER, now);
                    } else {
                        // Always attempt the top flower volley, even when the
                        // intake current did not confirm a ball load.
                        enter(Stage.FLOWER_SHOT, now);
                    }
                }
                break;
            case FLOWER_CLEAR:
                if (rapid && left) {
                    if (elapsed >= .10) stop("complete: red loading zone");
                } else if (elapsed >= .18) enter(left ? Stage.PARK : Stage.EXIT_FLOWER, now);
                break;
            case EXIT_FLOWER:
                if (atGoal) {
                    if (left) enter(Stage.LEFT_SHOT_RETURN, now);
                    else if (parkForTip) enter(Stage.PARK, now);
                    else if (twoTip && (rapid || now - started <= LEFT_START_LIMIT_NS)) enter(Stage.LEFT_APPROACH, now);
                    else enter(Stage.PARK, now);
                }
                else if (pathDone) stop("loader not clear of flower");
                break;
            case PARK:
                if (atGoal) stop("complete: red loading zone");
                else if (pathDone) stop("park endpoint missed");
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
                    else if (rapid && stage == Stage.GARDEN) enter(Stage.CROSS, now);
                    else if (stage == Stage.BACK_UP) enter(Stage.REENTER, now);
                    else {
                        lightSamples = partialSamples = 0;
                        lightSince = partialSince = lastSample = -1;
                        enter(Stage.COLLECT, now);
                    }
                }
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
