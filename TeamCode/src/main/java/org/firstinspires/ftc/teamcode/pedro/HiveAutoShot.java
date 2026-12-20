package org.firstinspires.ftc.teamcode.pedro;

/** Automatic shot authorization. Only live intercepts qualify, never a pre-spin prediction. */
public final class HiveAutoShot {
    private final FlywheelReadiness ready = new FlywheelReadiness();
    private long stableSince = -1;
    private long lastUpright;
    private boolean burst;

    public void close(long now) {
        ready.resetFirstShot();
        suspend(now);
    }

    public double burstTarget(double nominal, double measured) {
        return ready.burstTarget(nominal, measured);
    }

    private void suspend(long now) {
        stableSince = -1;
        burst = false;
        ready.trialFeed(false, 0, 0, now, false);
    }

    public boolean feed(boolean window, boolean upright, boolean missing, boolean reversing,
                        ShotTable.Solution intercept, double target, double measured,
                        long now, double pivotSpeed) {
        // Bridge a brief camera dropout only during an already authorized burst.
        // A contrary observation, invalid intercept or closed window always wins.
        if (upright) lastUpright = now;
        boolean grace = burst && missing && now - lastUpright <= 150_000_000L;
        if (!window || (!upright && !grace) || reversing || intercept == null || !Double.isFinite(pivotSpeed)) {
            // A temporary interlock within this shot window is not a new burst.
            suspend(now);
            return false;
        }
        if (stableSince < 0) stableSince = now;
        burst = ready.trialFeed(now-stableSince >= 100_000_000L,
                target, measured, now, pivotSpeed > 5);
        return burst;
    }

    public double command(double target, double measured, long now) {
        return ready.trialCommand(target, measured, now);
    }

    public static boolean onFinalApproach(double dx, double dy, double headingError,
                                          double vx, double vy, double omega) {
        return Math.hypot(dx, dy) <= 8 && dx*vx + dy*vy > 0
                && Math.hypot(vx, vy) <= 12
                && Math.abs(Math.IEEEremainder(headingError, 2*Math.PI)) <= Math.toRadians(4)
                && Math.abs(omega) < Math.toRadians(8);
    }
}
