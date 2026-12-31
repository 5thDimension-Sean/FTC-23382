package org.firstinspires.ftc.teamcode.pedro;

/** TeleOp feed control based on the final requested flywheel speed. */
public final class FlywheelReadiness {
    private boolean feeding;
    private boolean wasPrecision;
    private double previousTarget;
    private boolean wasReady;
    private long readySince;
    private static final long PRECISION_STABLE_NS = 80_000_000L;
    private double trim;
    private long lastCommandTime;
    private double lastTarget;

    public static final double MOVING_ENTRY_TPS = 45;
    public static final double FAST_MOTION_IPS = 25;
    private static final double FAST_LOAD_BOOST_TPS = 30;
    private static final long BURST_DIP_NS = 450_000_000L;
    private static final double MAX_DIP_TPS = 220;
    private long dipSince = -1;
    private double lastReadyTarget;
    private int trackedCell = -1;
    private long trackedAt;
    private double trackedTps;
    private static final double FIRST_SHOT_REDUCTION = 20;
    private static final double LOAD_BOOST_TPS = 20;
    private static final long LOAD_BOOST_DELAY_NS = 80_000_000L;
    private boolean firstLoaded;
    private double feedPeak;

    public void resetFirstShot() {
        firstLoaded = false;
        feedPeak = 0;
    }

    // Call before trialFeed. Only count a measured drop after automatic feed
    // opened, never spin-up error or a rising moving-shot target by itself.
    public double burstTarget(double nominal, double measured) {
        return burstTarget(nominal, measured, false);
    }

    public double burstTarget(double nominal, double measured, boolean fastMoving) {
        if (!Double.isFinite(nominal) || nominal <= 0) return 0;
        double reduced = Math.max(0, nominal - FIRST_SHOT_REDUCTION);
        if (!feeding) {
            feedPeak = 0;
        } else if (!firstLoaded && Double.isFinite(measured) && measured > 0) {
            feedPeak = Math.max(feedPeak, measured);
            if (reduced - measured >= 60 && feedPeak - measured >= 40) {
                firstLoaded = true;
                trim = 0;
            }
        }
        return firstLoaded || fastMoving ? nominal : reduced;
    }

    // Wheel only. A missing intercept still closes the automatic blocker immediately.
    // Hold across brief range dropouts, then ease back to the no-solution preset.
    public double trackingTarget(boolean active, int cell, boolean valid, double base, long now) {
        if (!active || !Double.isFinite(base) || base <= 0) {
            trackedCell = -1;
            return base;
        }
        if (valid) {
            trackedAt = now;
            trackedCell = cell;
            trackedTps = base;
            return base;
        }
        if (cell != trackedCell || now < trackedAt || now - trackedAt >= 900_000_000L) {
            trackedCell = -1;
            return base;
        }
        double remaining = Math.min(1, (900_000_000L - (now - trackedAt)) / 500_000_000.0);
        return base + Math.max(0, trackedTps - base) * remaining;
    }

    // Qualify once per burst. The Hub trace shows ball-load dips lasting up to
    // ~400 ms. A new, higher shot demand must not be mistaken for a ball load.
    public boolean trialFeed(boolean requested, double target, double measured, long now, boolean moving) {
        return trialFeed(requested, target, measured, now, moving, false);
    }

    private boolean trialFeed(boolean requested, double target, double measured, long now,
                              boolean moving, boolean fastMoving) {
        if (!requested || !(target > 0) || !Double.isFinite(target)
                || !Double.isFinite(measured) || measured <= 0) {
            dipSince = -1;
            return update(false, target, measured, now);
        }
        double deficit = target - measured;
        if (!feeding) {
            dipSince = -1;
            if (moving) {
                wasReady = wasPrecision = false;
                feeding = Math.abs(deficit) <= MOVING_ENTRY_TPS;
            } else {
                update(true, target, measured, now);
            }
            if (feeding) {
                lastReadyTarget = target;
                feedPeak = measured;
            }
            return feeding;
        }

        if (deficit >= (fastMoving ? 60 : 80) && dipSince < 0) dipSince = now;
        if (deficit <= MOVING_ENTRY_TPS) {
            dipSince = -1;
            lastReadyTarget = target;
        }
        boolean expired = dipSince >= 0 && now - dipSince >= BURST_DIP_NS;
        if (expired || deficit > MAX_DIP_TPS || deficit < (moving ? -60 : -40)
                || target - lastReadyTarget >= 80) {
            dipSince = -1;
            return update(false, target, measured, now);
        }
        return true;
    }

    // Command only: keep readiness, timeout and overspeed checks referenced to
    // the unboosted shot. trialFeed starts the dip at -80 TPS and clears at -45.
    public double trialCommand(double target, double measured, long now) {
        if (!Double.isFinite(target) || target <= 0) return command(0, measured, now);
        boolean boost = feeding && firstLoaded && dipSince >= 0
                && now - dipSince >= LOAD_BOOST_DELAY_NS && now - dipSince < BURST_DIP_NS
                && measured > 0 && target - measured > MOVING_ENTRY_TPS;
        return command(boost ? target + LOAD_BOOST_TPS : target, measured, now);
    }

    // Keep the desired speed separate from the Hub command. Only subtract speed
    // for sustained excess. Release the correction when a ball loads the wheel.
    public double command(double target, double measured, long now) {
        double dt = Math.min(0.05, Math.max(0, (now - lastCommandTime) / 1e9));
        lastCommandTime = now;
        if (target <= 0 || !Double.isFinite(measured) || Math.abs(target - lastTarget) > 60
                || measured < target - 40) {
            trim = 0;
        } else {
            double error = measured - target;
            if (Math.abs(error) > 5) {
                trim = Math.max(0, Math.min(60, trim + 6 * dt * error));
            }
        }
        lastTarget = target;
        return Math.max(0, target - trim);
    }

    private static final long TRANSFER_SETTLE_NS = 100_000_000L;
    private long transferSince;
    private boolean slowingTransfer;

    // Start slowing on the driver's request so the delay overlaps spin-up and aiming.
    // Keep the transfer slow during a speed recovery, but recheck all feed interlocks.
    public boolean rapidDriverFeed(boolean requested, boolean permitted, double target,
                                   double measured, long now, boolean moving) {
        return rapidDriverFeed(requested, permitted, target, measured, now, moving, false);
    }

    public boolean rapidDriverFeed(boolean requested, boolean permitted, double target,
                                   double measured, long now, boolean moving, boolean fastMoving) {
        if (requested && !slowingTransfer) transferSince = now;
        slowingTransfer = requested;
        return trialFeed(requested && !transferSettling(now) && permitted, target, measured, now,
                moving, fastMoving);
    }

    public boolean transferSettling(long now) {
        return slowingTransfer && now - transferSince < TRANSFER_SETTLE_NS;
    }

    // Qualify only the first ball in paired TeleOp. The wheel can regain speed
    // under load between timed pulses.
    public boolean driverFeed(boolean requested, double target, double measured, long now, boolean moving) {
        return driverFeed(requested, target, measured, now, moving, false);
    }

    public boolean driverFeed(boolean requested, double target, double measured, long now,
                              boolean moving, boolean fastMoving) {
        slowingTransfer = false;
        if (!requested || !Double.isFinite(target) || target <= 0
                || !Double.isFinite(measured) || measured < 100) {
            return trialFeed(false, target, measured, now, moving, fastMoving);
        }
        if (!feeding) return trialFeed(true, target, measured, now, moving, fastMoving);
        if (target - measured >= (fastMoving ? 60 : 80) && dipSince < 0) dipSince = now;
        if (target - measured <= MOVING_ENTRY_TPS) dipSince = -1;
        return true;
    }

    // Bounded slow correction for persistent under-speed. Never learn from
    // spin-up, a ball strike, a changing shot or a missing encoder.
    private double compensation;
    private double stableTarget;
    private long stableSince;
    private long driverAt;

    public double driverCommand(double target, double measured, long now) {
        return driverCommand(target, measured, now, false);
    }

    public double driverCommand(double target, double measured, long now, boolean fastMoving) {
        long elapsed = now - driverAt;
        driverAt = now;
        double error = target - measured;
        if (target <= 0 || !Double.isFinite(error) || measured <= 0
                || Math.abs(target - stableTarget) > 20 || elapsed > 200_000_000L) {
            stableTarget = target;
            stableSince = now;
            compensation = 0;
        } else if (feeding || Math.abs(error) > 70) {
            stableSince = now;
        } else if (now - stableSince >= 250_000_000L && Math.abs(error) > 10) {
            compensation = Math.max(0, Math.min(30, compensation + error * Math.min(0.05, elapsed / 1e9)));
        }
        double boost = feeding && dipSince >= 0 && now - dipSince >= LOAD_BOOST_DELAY_NS
                && now - dipSince < BURST_DIP_NS && error > MOVING_ENTRY_TPS ? LOAD_BOOST_TPS : 0;
        double fastBoost = fastMoving && feeding && error > MOVING_ENTRY_TPS
                ? FAST_LOAD_BOOST_TPS : 0;
        return command(target + Math.max(compensation, boost + fastBoost), measured, now);
    }

    public static boolean precision(double target) {
        return target > 1550;
    }

    public static double minimum(double target) {
        return target - Math.min(20, target * 0.015);
    }

    public boolean update(boolean requested, double target, double measured, long now) {
        boolean precision = precision(target);
        if (!requested || !Double.isFinite(target) || target <= 0) {
            feeding = false;
            wasReady = false;
        } else {
            boolean ready = Double.isFinite(measured) && measured >= minimum(target)
                    && measured <= target + 20;
            // Once spun up, keep feeding through load dips. A higher precision
            // setpoint still needs spin-up if the wheel is outside its hold band.
            if (!Double.isFinite(measured) || measured > target + 40
                    || (precision && (!wasPrecision || (target > previousTarget + 40 && measured < target - 40)))) {
                feeding = false;
            }
            if (ready && !feeding) {
                if (!wasReady || !wasPrecision) readySince = now;
                if (!precision || now - readySince >= PRECISION_STABLE_NS) {
                    feeding = true;
                }
            }
            wasReady = ready;
        }
        previousTarget = target;
        wasPrecision = precision;
        return feeding;
    }
}
