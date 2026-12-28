package org.firstinspires.ftc.teamcode.pedro;

/** Sensor policies for Red Auto 2 Tip Nectar. Times are monotonic nanoseconds. */
public final class NectarControl {
    private static final double SHOOTER_REFERENCE_VOLTS = 13.0;
    private double filtered = Double.NaN;
    private boolean paused;
    private long stable = -1, last = -1;
    private int samples;

    public void sampleBattery(double volts) {
        if (!(volts >= 8 && volts <= 16)) return;
        else filtered = Double.isFinite(filtered) ? filtered + .25 * (volts - filtered) : volts;
    }

    public double feedforward(double nominal) {
        if (!Double.isFinite(filtered)) return nominal;
        return nominal * SHOOTER_REFERENCE_VOLTS / filtered;
    }

    public boolean paused() { return paused; }

    private long faultAt, previousAt = -1;
    private double previousX, previousY, previousHeading;

    // A brief bus dropout need not force a full stop. Check three consecutive
    // readings against the last good pose, including any distance coasted.
    public boolean waitForDrivePose(long now, boolean ready, boolean still, double x, double y, double heading) {
        ready &= x > 0 && y > 0 && x < 144 && y < 144 && Double.isFinite(heading);
        if (!paused && !ready) faultAt = now;
        if (paused && ready && previousAt >= 0) {
            double dt = Math.min(.25, (now - previousAt) * 1e-9);
            if (Math.hypot(x - previousX, y - previousY) > 1 + 85 * dt
                    || Math.abs(Math.IEEEremainder(heading - previousHeading, 2 * Math.PI)) > .05 + 7 * dt)
                ready = false;
        }
        if (!ready || !paused || previousAt < 0 || now - faultAt > 250_000_000L) {
            if (ready) remember(now, x, y, heading);
            return waitForPose(now, ready, still);
        }
        if (now <= previousAt) return true;
        if (now - previousAt > 80_000_000L) samples = 0;
        remember(now, x, y, heading);
        if (++samples < 3) return true;
        samples = 0;
        paused = false;
        return false;
    }

    private void remember(long now, double x, double y, double heading) {
        previousAt = now;
        previousX = x;
        previousY = y;
        previousHeading = heading;
    }

    // Braked until several consecutive quiet readings agree that the drive has stopped.
    public boolean waitForPose(long now, boolean ready, boolean still) {
        if (!paused() && ready) return false;
        paused = true;
        if (!ready || !still || now - last > 100_000_000L) {
            stable = -1;
            samples = 0;
        }
        last = now;
        if (!ready || !still) return true;
        if (stable < 0) stable = now;
        if (++samples < 3 || now - stable < 100_000_000L) return true;
        paused = false;
        stable = -1;
        samples = 0;
        return false;
    }
}
