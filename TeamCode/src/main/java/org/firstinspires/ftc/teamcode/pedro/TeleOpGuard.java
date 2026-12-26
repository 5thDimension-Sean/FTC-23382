package org.firstinspires.ftc.teamcode.pedro;

/** TeleOp-only filters. No hardware reads here so recorded traces can be replayed. */
public final class TeleOpGuard {
    private long resumeAt;
    private long settleUntil;
    private boolean settling;
    private boolean fault;
    private int faults;
    private int rejected;
    private boolean anchored;
    private long stableSince = -1;
    private double stableAngle;
    private boolean refreshed;

    // Only gate camera corrections. The feed can use an existing tracked point immediately.
    // A missing tag discards pending camera samples, not elapsed still time.
    public boolean settled(double angle, long now) {
        if (stableSince < 0 || Math.abs(angle - stableAngle) > 1) {
            stableAngle = angle;
            stableSince = now;
        }
        return now - stableSince >= 450_000_000L;
    }

    private boolean reacquiring;
    private long resetAt;

    // Motion restarts the settling interval, but cannot restore the discarded lock.
    public void requestTrackingReset(long now) {
        resetStop();
        rowHeading = Double.NaN;
        reacquiring = true;
        resetAt = now;
    }

    public boolean reacquiring() { return reacquiring; }

    // Give the current camera view time to lock before returning to forward search.
    public boolean keepCameraAngle(long now, boolean confirmed) {
        return reacquiring && (confirmed || now - resetAt < 2_000_000_000L);
    }

    public void referenceUpdated() {
        refreshed = true;
        reacquiring = false;
    }

    public boolean refreshed() { return refreshed; }
    private int pendingCount;
    private double pendingX, pendingY;

    public void breakSequence() {
        pendingCount = headingFrames = 0;
    }
    private double correctionX, correctionY;
    private boolean burstLocked;
    private int headingFrames;
    private double headingCandidate;
    private double rowHeading = Double.NaN;

    // The fmap orders the audience row along +field X and the scoring row
    // along -field X. Level the baseline before projecting it into local XY.
    public static double fieldRight(double cameraHeading, boolean audience, double span,
                                    double right, double down, double depth, double pitch) {
        double forward = depth * Math.cos(pitch) + down * Math.sin(pitch);
        double vertical = depth * Math.sin(pitch) - down * Math.cos(pitch);
        double length = Math.hypot(forward, right);
        if (span < 9 || length < span * .85 || length > span * 1.15
                || Math.abs(vertical) > 1.5 || right < span * .25) return Double.NaN;
        return Math.IEEEremainder(cameraHeading + Math.atan2(-right, forward)
                + (audience ? 0 : Math.PI), 2 * Math.PI);
    }

    public void observeHeading(double angle) {
        if (!Double.isFinite(angle)) {
            headingFrames = 0;
            return;
        }
        double delta = Math.IEEEremainder(angle - headingCandidate, 2 * Math.PI);
        if (headingFrames == 0 || Math.abs(delta) > Math.toRadians(5)) {
            headingCandidate = angle;
            headingFrames = 1;
            return;
        }
        headingCandidate += delta / ++headingFrames;
        // Keep a fixed field axis while the turret turns. Manual heading wins.
        if (headingFrames >= 3 && !Double.isFinite(rowHeading)) rowHeading = headingCandidate;
    }

    public double zoneHeading(double manual) {
        return Double.isFinite(manual) ? manual : rowHeading;
    }

    public boolean poseReady(boolean valid, long now) {
        if (!valid) {
            if (!fault) faults++;
            resumeAt = now + 150_000_000L;
        }
        fault = !valid;
        return valid && (faults == 0 || now >= resumeAt);
    }

    public int faults() { return faults; }
    public int rejected() { return rejected; }

    public void resetStop() {
        breakSequence();
        stableSince = -1;
        refreshed = false;
        anchored = false;
        correctionX = correctionY = 0;
        burstLocked = false;
    }

    public boolean freeze(boolean armed, boolean feeding) {
        burstLocked = armed && (burstLocked || feeding);
        return burstLocked;
    }

    // Count cumulative translation since the first fix at this stop. Comparing
    // only consecutive frames lets the rotating camera walk its own reference.
    public boolean accept(double dx, double dy) {
        double distance = Math.hypot(dx, dy);
        if (!Double.isFinite(distance) || distance > 24
                || (anchored && Math.hypot(correctionX + dx, correctionY + dy) > 1.0)) {
            pendingCount = 0;
            rejected++;
            return false;
        }
        // Only the first fix after motion can use the larger window. Each
        // candidate already averages two distinct frames. Compare to the
        // first candidate, not the previous one, to reject creeping drift.
        if (!anchored && distance > 12) {
            if (pendingCount == 0 || Math.hypot(dx - pendingX, dy - pendingY) > 1.5) {
                pendingX = dx;
                pendingY = dy;
                pendingCount = 0;
            }
            if (++pendingCount < 4) {
                rejected++;
                return false;
            }
        }
        pendingCount = 0;
        if (anchored) {
            correctionX += dx;
            correctionY += dy;
        }
        anchored = true;
        return true;
    }

    // Physical servo travel is not circular. A rear wrap is a full sweep.
    public boolean turretReady(double previous, double next, boolean still, long now) {
        double step = Math.abs(next - previous);
        if (!Double.isFinite(step)) return false;
        if (step > 180 || (still && step > 3)) {
            long delay = step > 180 ? 750_000_000L : 150_000_000L;
            settleUntil = settling ? Math.max(settleUntil, now + delay) : now + delay;
            settling = true;
        }
        if (now >= settleUntil) settling = false;
        return !settling;
    }

    public static double aim(double requested, double previous, boolean still) {
        return still && Math.abs(requested - previous) <= 0.5 ? previous : requested;
    }

    public static double restart(double requested, double measured) {
        return Double.isFinite(measured) ? Math.max(0, Math.min(requested, measured)) : 0;
    }
}
