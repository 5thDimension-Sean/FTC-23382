package org.firstinspires.ftc.teamcode.pedro;

/** Sensor policies for Red 3 tip Nectar. Times are monotonic nanoseconds. */
public final class NectarControl {
    private double filtered = Double.NaN;
    private long fault = -1, stable = -1, last = -1;
    private int samples;

    public void sampleBattery(double volts) {
        if (!(volts >= 8 && volts <= 16)) filtered = Double.NaN;
        else filtered = Double.isFinite(filtered) ? filtered + .25 * (volts - filtered) : volts;
    }

    public double feedforward(double nominal) {
        if (!Double.isFinite(filtered)) return nominal;
        return nominal * Math.max(.92, Math.min(1.08, 12.0 / filtered));
    }

    public boolean paused() { return fault >= 0; }
    public boolean expired(long now) { return paused() && now - fault >= 900_000_000L; }

    // Braked until several consecutive quiet readings agree that the drive has stopped.
    public boolean waitForPose(long now, boolean ready, boolean still) {
        if (!paused() && ready) return false;
        if (!paused()) fault = now;
        if (expired(now)) return true;
        if (!ready || !still || now - last > 100_000_000L) {
            stable = -1;
            samples = 0;
        }
        last = now;
        if (!ready || !still) return true;
        if (stable < 0) stable = now;
        if (++samples < 3 || now - stable < 100_000_000L) return true;
        fault = stable = -1;
        samples = 0;
        return false;
    }
}
