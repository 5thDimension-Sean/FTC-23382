package org.firstinspires.ftc.teamcode.pedro;

/** One bounded camera correction per stationary red table shot. */
public final class NectarAim {
    private long stableSince = -1, changedAt = -1;
    private double command, lastFrame, dx, dy, trim;
    private int samples;

    public void reset() {
        stableSince = changedAt = -1;
        samples = 0;
        trim = 0;
    }

    public boolean canSample(boolean valid, double angle, long now) {
        if (changedAt >= 0) return false;
        if (!valid || !Double.isFinite(angle) || stableSince < 0 || Math.abs(command - angle) > 1) {
            stableSince = valid && Double.isFinite(angle) ? now : -1;
            command = angle;
            samples = 0;
            return false;
        }
        return now - stableSince >= 450_000_000L;
    }

    // Transfer observed row displacement to the opening, preserving their field offset.
    // Keep odometry if observations disagree or imply a large change.
    public void observe(double frame, double x, double y, double goalX, double goalY, long now) {
        if (changedAt >= 0 || !Double.isFinite(frame) || !Double.isFinite(x + y + goalX + goalY)
                || Math.hypot(x, y) > 5 || Math.hypot(goalX, goalY) < 20) return;
        if (samples > 0 && frame <= lastFrame) return;
        lastFrame = frame;
        if (samples > 0 && Math.hypot(x - dx, y - dy) > 1) samples = 0;
        samples++;
        dx += (x - dx) / samples;
        dy += (y - dy) / samples;
        if (samples < 3) return;
        double error = Math.atan2(goalY + dy, goalX + dx) - Math.atan2(goalY, goalX);
        trim = Math.max(-4, Math.min(4, Math.toDegrees(Math.IEEEremainder(error, 2 * Math.PI))));
        changedAt = now;
    }

    public double trim() { return trim; }
    public boolean settled(long now) { return changedAt < 0 || now - changedAt >= 150_000_000L; }
}
