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
    private final boolean audienceReturn;
    private long deployedAt;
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
    private static final long AUDIENCE_FEED_LIMIT_NS = 25_900_000_000L;
    // Reserve 3.5 s to park, 1 s to aim and at least 2.5 s for the volley.
    private static final long LEFT_EXTENSION_END_NS = 22_250_000_000L;
    private static final long RETAKE_NS = 800_000_000L;
    private static final long RAPID_GARDEN_DWELL_NS = 450_000_000L;
    private boolean flowerRetried;
    private boolean hiveDownPickup;
    private boolean leftLoaderReady;
    private long gardenArrivedAt = -1;

    // Goal minus pose. Continue through the staging point when the loader is
    // down and the chassis is already pointing down the left intake lane.
    public boolean canRollIntoLeft(double dx, double dy, double headingDeg) {
        return rapid && stage == Stage.LEFT_APPROACH && leftLoaderReady && !correcting
                && dx >= -2 && dx <= .5 && Math.abs(dy) <= .65 && Math.abs(headingDeg) <= 3;
    }

    double flowerFinishSeconds(int held) {
        if (hiveDownPickup) return held >= 4 ? 1.10 : 2.25;
        return rapid ? .40 : .90;
    }

    private boolean needsRetake(int held, long now) {
        if (!rapid || flowerRetried || parkForTip || held < 0) return false;
        // One-tip goes directly back to shoot, leaving more time for the fourth ball.
        if (hiveDownPickup) return held < 4 && now - started <= 18_000_000_000L;
        if (held >= 3) return false;
        return now - started <= (left ? LEFT_EXTENSION_END_NS - RETAKE_NS : 14_000_000_000L);
    }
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
        double lateralLimit = hiveDownPickup ? 4.5 : .75;
        if ((!retry && stage != Stage.FLOWER_IN) || !deployed
                || !(Double.isFinite(forwardIn) && forwardIn > contactMargin
                && Math.abs(lateralIn) <= lateralLimit && Math.abs(headingDeg) <= 4)) return .20;
        if (rapid && retry) return hiveDownPickup ? .75 : .35;
        // Start the first push earlier, keeping the same physical contact target.
        if (forwardIn > (retry ? 4 : 4.5)) {
            if (flowerPushStart >= 0) return .20;
        if (hiveDownPickup && !retry) return .95;
            return retry ? .30 : .35;
        }
        if (flowerPushStart < 0) flowerPushStart = now;
        long duration = hiveDownPickup ? (retry ? 700_000_000L : 800_000_000L)
                : retry ? 300_000_000L : 350_000_000L;
        // Keep the left approach fast until the final quarter inch.
        if (rapid && left && forwardIn > .25) return .60;
        if (now - flowerPushStart >= duration) return .20;
        if (rapid) return hiveDownPickup ? .80 : .60;
        return retry ? .40 : .50;
    }

    private static final double FLOWER_SETTLE_IN = 5.0;

    /** Signed field error is goal minus measured pose, in inches. */
    public boolean nearGoalXY(double dx, double dy, double headingDeg) {
        double distance = Math.hypot(dx, dy);
        // At the top flower the chassis can roll back along -Y after drive.stop().
        // Allow the finish window early only while still in the approach lane.
        if (rapid && !left && stage == Stage.FLOWER_COLLECT && dy > 0 && Math.abs(dx) <= .75)
            return distance <= FLOWER_SETTLE_IN && Math.abs(headingDeg) <= 4;
        return nearGoal(distance, headingDeg);
    }

    // The table volley uses the measured pivot and tag trim, not the nominal endpoint.
    public boolean nearGoal(double distance, double headingDeg) {
        if (rapid && (stage == Stage.FLOWER_BACK || stage == Stage.FLOWER_RETURN))
            return distance <= .4 && Math.abs(headingDeg) <= 4;
        if (rapid && stage == Stage.FLOWER_IN)
            return distance <= 1.5 && Math.abs(headingDeg) <= 4;
        // A settled push can finish short. Keep the intake running there,
        // with the top shot aimed from the measured pose.
        if (rapid && (left ? stage == Stage.FLOWER_COLLECT
                : stage == Stage.FLOWER_FINISH || stage == Stage.FLOWER_SHOT))
            return distance <= FLOWER_SETTLE_IN && Math.abs(headingDeg) <= 4;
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

    // Pre-aim the first ball slightly right, then restore the normal trim in the gap.
    public static double preloadTrimDeg(boolean rapid, int completedPulses) {
        return rapid && completedPulses == 0 ? 4.75 : 6.0;
    }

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
    // sustained stillness before switching to stationary collection.
    private long shortSince = -1;
    public boolean shortContact(long now, double forward, double lateral, double turn,
                                double speed, double yawRate) {
        if (!rapid || stage != Stage.FLOWER_IN || flowerPushStart < 0
                || !(forward > .5 && forward <= 4.5 && Math.abs(lateral) <= .75
                && Math.abs(turn) <= 4 && speed < 2 && Math.abs(yawRate) < 4)) {
            shortSince = -1;
            return false;
        }
        if (shortSince < 0) shortSince = now;
        return shortPushComplete(now);
    }

    private boolean shortPushComplete(long now) {
        return shortSince >= 0 && now - shortSince >= 200_000_000L
                && now - flowerPushStart >= 350_000_000L;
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

    // Keep breakaway power, easing down slightly earlier for the last garden balls.
    public static double gardenSpeed(double remaining) {
        if (!Double.isFinite(remaining)) return .20;
        double u = Math.max(0, Math.min(1, (remaining - 14) / 10));
        return .20 + .80 * u * u * (3 - 2 * u);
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

    // Diagnostic only. Low current cannot establish how many balls were picked up.
    public boolean likelyEmpty(long now) {
        boolean shortDwell = rapid && !left;
        return emptySamples >= (shortDwell ? 4 : 8) && now - lastFlower <= 150_000_000L
                && lastFlower - emptySince >= (shortDwell ? 180_000_000L : 600_000_000L);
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

    static GardenTestSequence rapidAudienceReturn(long now, double minimumTps) {
        return new GardenTestSequence(now, false, minimumTps, true, true, true);
    }

    // The one-tip route joins the rapid sequence at the top staging point
    // and takes over again before FLOWER_SHOT to back away and re-aim.
    static GardenTestSequence topPickup(long started, long now, double minimumTps) {
        GardenTestSequence pickup = rapidTwoTip(started, minimumTps);
        pickup.hiveDownPickup = true;
        pickup.enter(Stage.SQUARE_UP, now);
        return pickup;
    }

    private GardenTestSequence(long now, boolean retryEnabled, double minimumTps, boolean twoTip, boolean rapid) {
        this(now, retryEnabled, minimumTps, twoTip, rapid, false);
    }

    private GardenTestSequence(long now, boolean retryEnabled, double minimumTps, boolean twoTip, boolean rapid,
                               boolean audienceReturn) {
        this.rapid = rapid;
        this.audienceReturn = audienceReturn;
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
            case FLOWER_BACK:
            case FLOWER_COLLECT: return rapid && !left ? minimumTps : minimumTps - 100;
            case FLOWER_RETURN:
            case FLOWER_FINISH: return rapid && !left ? minimumTps : minimumTps + 40;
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
                && stage != Stage.PARK;
    }

    // The crossing travels monotonically toward +Y. Latch once, even if odometry jitters.
    public void crossingPosition(double y, double gardenY, double shotY) {
        if (!audienceReturn && stage == Stage.CROSS && Double.isFinite(y) && shotY > gardenY
                && y >= (gardenY + shotY) / 2 && y < shotY) deployed = true;
    }

    // Lower only after leaving the top flower and turning into the left lane.
    public void leftPosition(double y) {
        if (!audienceReturn && stage == Stage.LEFT_APPROACH && Double.isFinite(y) && y <= 75) {
            deployed = true;
            leftLoaderReady = true;
        }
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
        boolean audienceShot = audienceReturn && left && stage == Stage.FLOWER_SHOT;
        boolean gardenReturn = audienceReturn && stage == Stage.FAR_SHOT;
        double base = audienceShot || gardenReturn
                ? returnShotTps(range, x, y)
                : rapid && left && stage == Stage.FLOWER_SHOT ? parkShotTps(range, x, y)
                : stage == Stage.FAR_SHOT ? gardenShotTps(range, x, y) : flowerShotTps(range, x, y);
        if (!rapid || (stage != Stage.FAR_SHOT && stage != Stage.FLOWER_SHOT) || base <= 0) return base;
        double transferBoost = ShotTable.rapidFeedBoost(range, true, x, y);
        // The audience return uses different shot locations from the park route.
        double reduction = 35;
        if (stage == Stage.FAR_SHOT) reduction = audienceReturn ? 75 : 65;
        else if (left && !audienceReturn) reduction = 55;
        return base + transferBoost - reduction;
    }

    private static double returnShotTps(double range, double x, double y) {
        if (!(range >= 36 && range <= 60 && Double.isFinite(x + y))) return 0;
        return Math.round(ShotTable.TRIAL_UNALIGNED.ticksPerSecond(range)
                + ShotTable.trialZoneAdjustment(true, x, y, false)) + 20;
    }

    // The final safety volley is time-limited even if recovery interrupts it.
    private static final long FINAL_BURST_NS = 1_300_000_000L;
    private static final long FINAL_WINDOW_NS = 3_400_000_000L;
    private static final long PARK_FIRST_PULSE_NS = 100_000_000L;
    private static final long PARK_RECOVERY_NS = 350_000_000L;
    private long parkClosedAt = -1;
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
        if (next != Stage.GARDEN) gardenArrivedAt = -1;
        boolean parkingAfterLeftFlower = left && stage == Stage.FLOWER_CLEAR
                && next == Stage.PARK;
        if ((next == Stage.PARK && !parkingAfterLeftFlower) || next == Stage.LEFT_SHOT_RETURN
                || (next == Stage.LEFT_APPROACH && !rapid)) deployed = false;
        if (next == Stage.LEFT_APPROACH) leftLoaderReady = false;
        if (next == Stage.LEFT_APPROACH) left = true;
        if (next == Stage.FLOWER_IN) flowerRetried = false;
        if (next == Stage.FLOWER_BACK) flowerRetried = true;
        if (!audienceReturn && (next == Stage.SQUARE_UP || (left && next == Stage.FLOWER_IN))) deployed = true;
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
            parkClosedAt = -1;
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
        if (audienceReturn) {
            long cutoff = stage == Stage.FAR_SHOT ? 10_800_000_000L
                    : left ? AUDIENCE_FEED_LIMIT_NS : 17_800_000_000L;
            reservePark = now - started >= cutoff;
        }
        boolean finalVolley = left && stage == Stage.FLOWER_SHOT;
        boolean finished = finalVolley
                ? feedNs >= FINAL_BURST_NS || (firstFeedAt >= 0 && now - firstFeedAt >= FINAL_WINDOW_NS)
                : feedNs >= RAPID_FEED_NS;
        if (finished || reservePark || parkForTip) {
            open = false;
            if (!localized || !atGoal) {
                if (audienceReturn && reservePark) stop("lost shooting pose at deadline");
                return;
            }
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
        // The parked wheel dipped to 1360 TPS after the first opening. Close
        // before the next ball can follow it, then requalify at full speed.
        if (finalVolley && firstFeedAt >= 0 && parkClosedAt < 0
                && now - firstFeedAt >= PARK_FIRST_PULSE_NS) parkClosedAt = now;
        boolean parkRecovery = parkClosedAt >= 0 && now - parkClosedAt < PARK_RECOVERY_NS;
        if (parkClosedAt >= 0 && rapidTarget > 0) rapidTarget = target;
        // Requalify on the nearest 20 TPS encoder reading after a speed spike.
        // The top flower rebounded to 1460 after a dip to 1280 on a 1436 request.
        if (measured > rapidTarget + (stage == Stage.FAR_SHOT ? 10 : 15)) overspeedLock = true;
        else if (measured <= rapidTarget + 10) overspeedLock = false;
        // The longer parked shot fell short when the next ball followed
        // through a deep load dip. Requalify speed before feeding again.
        boolean wheelDip = open && rapidTarget - measured >= (finalVolley ? 50 : 70);
        permitted &= !parkRecovery && !overspeedLock && !wheelDip;
        open = readiness.rapidDriverFeed(true, permitted, rapidTarget, measured, now, false);
        if (open && firstFeedAt < 0) firstFeedAt = now;
        rapidCommand = readiness.driverCommand(rapidTarget, measured, now);
        // Both flower shots took over a second to recover. Taper this
        // closed-blocker boost before reaching the feed window.
        if (stage == Stage.FLOWER_SHOT && !open && rapidTarget > 0 && measured > 0) {
            double extra = Math.min(45, Math.max(0, rapidTarget - measured - 20));
            if (extra > 0) rapidCommand = Math.max(rapidCommand, rapidTarget + extra);
        }
        // The garden wheel climbed to 1440 on a 1394 target after 571 ms of
        // open time. Ease the late recovery command without moving feed thresholds.
        boolean lateGarden = stage == Stage.FAR_SHOT && feedNs >= 500_000_000L;
        rapidCommand = taperedCommand(rapidTarget - (lateGarden ? 10 : 0), measured, rapidCommand);
        status = !valid ? "waiting for pose and aim" : parkRecovery ? "park first shot recovery"
                : overspeedLock ? "speed settling"
                : wheelDip ? "wheel dip recovery" : !permitted ? "settling aim"
                : readiness.transferSettling(now) ? "slowing transfer" : open ? "rapid feed" : "wheel recovery";
    }

    public void update(long now, boolean localized, boolean shotAligned, double target, double measured,
                       boolean pathDone, boolean atGoal) {
        update(now, localized, shotAligned, target, measured, pathDone, atGoal, -1);
    }

    public void update(long now, boolean localized, boolean shotAligned, double target, double measured,
                       boolean pathDone, boolean atGoal, int held) {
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
                // Give the last preload ball more time to clear the blocker.
                boolean next = stage == Stage.PRELOAD && pulses == 3
                        ? gate.update(ready, target, measured, now, 0,
                                200_000_000L, PairBlocker.AUTO_RECOVERY_MS * 1_000_000L)
                        : gate.update(ready, target, measured, now);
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
                    if (audienceReturn && now - started + aimDwellNs() >= AUDIENCE_FEED_LIMIT_NS)
                        enter(Stage.PARK, now);
                    else if (now - started + aimDwellNs() >= PARKED_FEED_LIMIT_NS)
                        stop("complete: red loading zone");
                    else enter(Stage.FLOWER_SHOT, now);
                } else if (stage == Stage.LEFT_SHOT_RETURN)
                    enter(now - started + aimDwellNs() >= LEFT_FEED_LIMIT_NS ? Stage.PARK : Stage.FLOWER_SHOT, now);
                else if (audienceReturn && !deployed) {
                    deployed = true;
                    deployedAt = now;
                } else if (audienceReturn && now - deployedAt < 200_000_000L) break;
                else enter(Stage.FLOWER_IN, now);
                break;
            case FLOWER_IN:
                if (!pathDone) break;
                if (rapid && !left && !atGoal) enter(Stage.FLOWER_FINISH, now);
                else if (atGoal || (rapid && shortPushComplete(now))) enter(Stage.FLOWER_COLLECT, now);
                else stop("missed flower waypoint");
                break;
            case FLOWER_BACK:
            case FLOWER_RETURN:
                if (rapid) {
                    // Bound both movements even if Pedro stays busy against a flower.
                    if (stage == Stage.FLOWER_BACK) {
                        if (atGoal || elapsed >= .20) enter(Stage.FLOWER_RETURN, now);
                    } else if (pathDone || elapsed >= .35) {
                        enter(left ? Stage.FLOWER_COLLECT : Stage.FLOWER_FINISH, now);
                    }
                    break;
                }
                if (!pathDone) break;
                if (!atGoal) stop("missed flower waypoint");
                else enter(stage == Stage.FLOWER_BACK ? Stage.FLOWER_RETURN : Stage.FLOWER_FINISH, now);
                break;
            case FLOWER_COLLECT:
                if (!atGoal) stop("lost flower alignment");
                else if (left) {
                    if (!rapid) {
                        if (elapsed >= .85) enter(Stage.EXIT_FLOWER, now);
                    } else if (flowerRetried) {
                        if (elapsed >= .55 || now - started >= LEFT_EXTENSION_END_NS) enter(Stage.EXIT_FLOWER, now);
                    } else if (elapsed >= .45 && needsRetake(held, now)) {
                        enter(Stage.FLOWER_BACK, now);
                    } else if (elapsed >= .78) {
                        long remaining = LEFT_EXTENSION_END_NS - (now - started);
                        if (needsRetake(held, now) && (elapsed >= .95 || remaining <= RETAKE_NS + 100_000_000L))
                            enter(Stage.FLOWER_BACK, now);
                        else if (elapsed >= 1.10) enter(Stage.EXIT_FLOWER, now);
                    }
                } else if (elapsed >= (hiveDownPickup ? .85 : rapid ? (held >= 3 ? .38 : .68) : .85)) {
                    enter(rapid ? Stage.FLOWER_FINISH : Stage.FLOWER_BACK, now);
                }
                break;
            case FLOWER_FINISH:
                // The bounded retry return can finish early while still short.
                // Hive Down keeps feeding while the robot completes the last
                // inches instead of terminating the entire autonomous.
                if (!atGoal && !hiveDownPickup) stop("lost flower alignment");
                else if (atGoal && elapsed >= flowerFinishSeconds(held)) {
                    if (needsRetake(held, now)) enter(Stage.FLOWER_BACK, now);
                    else enter(parkForTip ? Stage.EXIT_FLOWER : Stage.FLOWER_SHOT, now);
                }
                break;
            case FLOWER_CLEAR:
                if (rapid && left) {
                    if (elapsed >= .10) {
                        if (audienceReturn) enter(Stage.PARK, now);
                        else stop("complete: red loading zone");
                    }
                } else if (elapsed >= .18) enter(left ? Stage.PARK : Stage.EXIT_FLOWER, now);
                break;
            case EXIT_FLOWER:
                if (atGoal) {
                    if (left) enter(audienceReturn && now - started >= LEFT_EXTENSION_END_NS
                            ? Stage.PARK : Stage.LEFT_SHOT_RETURN, now);
                    else if (parkForTip) enter(Stage.PARK, now);
                    else if (audienceReturn && now - started >= 18_750_000_000L) enter(Stage.PARK, now);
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
                    } else if (rapid && stage == Stage.GARDEN) {
                        if (held >= 4) enter(Stage.CROSS, now);
                        else if (gardenArrivedAt < 0) {
                            gardenArrivedAt = now;
                            status = "garden intake settle";
                        } else if (now - gardenArrivedAt >= RAPID_GARDEN_DWELL_NS) enter(Stage.CROSS, now);
                    }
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
