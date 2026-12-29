package org.firstinspires.ftc.teamcode.pedro;

/** Stationary red table shots. Positive angles turn left. */
public final class NectarAim {
    private long stableSince = -1, verifiedAt = -1, sampledAt = -1;
    private double command, lastFrame, mean, trim, residual = Double.NaN;
    private int samples;
    private double offsetDeg;
    private long flowerLockAt = -1;
    private double flowerCommand;

    public void reset() { reset(0); }

    public void reset(double offsetDeg) {
        this.offsetDeg = offsetDeg;
        flowerLockAt = -1;
        stableSince = verifiedAt = sampledAt = -1;
        samples = 0;
        trim = 0;
        residual = Double.NaN;
    }

    // The servo can settle en route. The first stationary sample still
    // checks for a changed command and starts with zero verified frames.
    public void prepositioned(double angle, long now) {
        if (!Double.isFinite(angle)) return;
        command = angle;
        stableSince = now;
        samples = 0;
        verifiedAt = -1;
    }

    // Carry only a starting servo correction between nearby shots. All
    // image evidence is discarded and must be collected again at rest.
    public void seedTop(double correction, double topOffsetDeg) {
        reset(topOffsetDeg);
        if (Double.isFinite(correction)) trim = Math.max(-8, Math.min(8, correction));
    }

    // Only bridge missing observations from pulse two through the final pair.
    // A conflicting row, a tipped cell or motion cancels the saved command.
    public boolean flowerAim(long now, boolean live, boolean missing, boolean onTarget,
                             double angle, int completed, boolean open) {
        if (!onTarget || !Double.isFinite(angle) || (!live && !missing)) {
            flowerLockAt = -1;
            return false;
        }
        if (live) {
            flowerLockAt = now;
            flowerCommand = angle;
            return true;
        }
        if (Math.abs(angle - flowerCommand) > 1) flowerLockAt = -1;
        return (completed >= 2 || (completed == 1 && open)) && flowerLockAt >= 0
                && now >= flowerLockAt && now - flowerLockAt <= 1_500_000_000L;
    }

    // Camera sees the tag relative to the turret. Subtract the expected tag
    // offset from the opening, so even an outer tag can guide a centered shot.
    public static double error(double tagX, double tagY, double goalX, double goalY,
                               double forward, double left) {
        if (!Double.isFinite(tagX + tagY + goalX + goalY + forward + left)
                || forward < 10 || Math.hypot(goalX, goalY) < 20) return Double.NaN;
        double offset = Math.atan2(tagY, tagX) - Math.atan2(goalY, goalX);
        return Math.toDegrees(Math.IEEEremainder(Math.atan2(left, forward) - offset, 2*Math.PI));
    }

    // Losing a tag invalidates image evidence. Only motion restarts servo settling.
    public boolean canSampleRapid(boolean still, boolean upright, double angle, long now) {
        boolean settled = canSample(still, angle, now);
        if (!upright) {
            samples = 0;
            verifiedAt = -1;
        }
        return upright && settled;
    }

    public boolean canSample(boolean valid, double angle, long now) {
        if (!valid || !Double.isFinite(angle) || stableSince < 0 || Math.abs(command - angle) > 1) {
            stableSince = valid && Double.isFinite(angle) ? now : -1;
            command = angle;
            samples = 0;
            verifiedAt = -1;
            return false;
        }
        return now - stableSince >= 450_000_000L;
    }

    public void observe(double frame, double error, long now) {
        if (!Double.isFinite(frame) || (sampledAt >= 0 && frame <= lastFrame)) return;
        lastFrame = frame;
        // A turret-mounted camera sees the center displaced by the opposite
        // angle when the shooter is correctly aimed at the requested offset.
        error += offsetDeg;
        residual = error;
        if (!Double.isFinite(error) || Math.abs(error) > 35) {
            verifiedAt = -1;
            samples = 0;
            return;
        }
        if (now - sampledAt > 250_000_000L || Math.abs(error - mean) > 1.5) samples = 0;
        sampledAt = now;
        if (Math.abs(error) > 2) verifiedAt = -1;
        mean += (error - mean) / ++samples;
        if (samples < 3) return;
        samples = 0;
        if (Math.abs(mean) <= 2 && Math.abs(error) <= 2) {
            verifiedAt = now;
            return;
        }
        // Move in small steps, then require new frames after physical settling.
        trim = Math.max(-30, Math.min(30, trim + Math.max(-8, Math.min(8, mean))));
        stableSince = verifiedAt = -1;
    }

    public double trim() { return trim + offsetDeg; }
    public double residual() { return residual; }
    public boolean settled(long now) { return verifiedAt >= 0 && now - verifiedAt <= 300_000_000L; }
}
