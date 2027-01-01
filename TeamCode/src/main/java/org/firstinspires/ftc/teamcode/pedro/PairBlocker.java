package org.firstinspires.ftc.teamcode.pedro;

/** TeleOp and autonomous. Each timed pulse assumes one ball passes the blocker. */
public final class PairBlocker {
    public enum Mode { AUTO, RAPID, PAIRED }
    private static final double RAPID_IN = 80;
    private static final double PAIRED_IN = 85;
    private Mode mode;
    private boolean paired;
    private static final long PULSE_NS = 100_000_000L;
    private static final long GAP_NS = 120_000_000L;
    private final long recoveryNs;
    public static final long AUTO_RECOVERY_MS = 300;
    private static final long STABLE_NS = 80_000_000L;
    private static final double TOLERANCE_TPS = 20;

    private enum Phase { WAITING, FIRST, GAP, SECOND, RECOVERY }
    private Phase phase = Phase.WAITING;
    private long changedAt;
    private long stableSince;
    private boolean stable;

    public PairBlocker() { this(Mode.AUTO); }

    public PairBlocker(Mode mode) { this(mode, 400_000_000L); }

    public static PairBlocker autonomous(Mode mode) {
        return new PairBlocker(mode, AUTO_RECOVERY_MS * 1_000_000L);
    }

    static PairBlocker autonomous(Mode mode, long recoveryMs) {
        return new PairBlocker(mode, recoveryMs * 1_000_000L);
    }

    private PairBlocker(Mode mode, long recoveryNs) {
        this.recoveryNs = recoveryNs;
        this.mode = mode;
        paired = mode == Mode.PAIRED;
    }

    // Advance to the normal closed interval without replaying a possibly released ball.
    void closeActivePulse(long now) {
        if (phase != Phase.FIRST && phase != Phase.SECOND) throw new IllegalStateException("No active pulse");
        phase = phase == Phase.FIRST ? Phase.GAP : Phase.RECOVERY;
        stable = false;
        changedAt = now;
    }

    public String phase() { return phase.name(); }
    public boolean waiting() { return phase == Phase.WAITING; }

    public Mode mode() { return mode; }

    public void cycleMode() {
        mode = mode == Mode.AUTO ? Mode.RAPID : mode == Mode.RAPID ? Mode.PAIRED : Mode.AUTO;
        paired = mode == Mode.PAIRED;
        phase = Phase.WAITING;
        stable = false;
    }

    // Field coordinates of the turret pivot in inches. Unknown or off-field poses
    // must never treat a standalone odometry origin as a corner.
    public static boolean inCorner(double x, double y) {
        return x >= 0 && x <= 144 && y >= 0 && y <= 144
                && (x <= 24 || x >= 120) && (y <= 24 || y >= 120);
    }

    public boolean select(double inches, boolean wasFeeding, long now) {
        return select(inches, false, wasFeeding, now);
    }

    public boolean select(double inches, boolean corner, boolean wasFeeding, long now) {
        if (mode != Mode.AUTO || !Double.isFinite(inches) || inches <= 0) return paired;
        if (!corner && inches <= RAPID_IN) {
            paired = false;
            phase = Phase.WAITING;
            stable = false;
        } else if (!paired && (corner || inches >= PAIRED_IN)) {
            paired = true;
            // Close an ongoing rapid stream and let the wheel recover before the first pair.
            phase = wasFeeding ? Phase.RECOVERY : Phase.WAITING;
            changedAt = now;
            stable = false;
        }
        return paired;
    }

    public boolean update(boolean permitted, double target, double measured, long now) {
        return update(permitted, target, measured, now, 0);
    }

    // Red corner autonomous uses a minimum speed instead of the TeleOp settling band.
    public boolean update(boolean permitted, double target, double measured, long now, double minimumTps) {
        return update(permitted, target, measured, now, minimumTps, PULSE_NS, recoveryNs);
    }

    boolean update(boolean permitted, double target, double measured, long now, double minimumTps,
                   long pulseNs) {
        return update(permitted, target, measured, now, minimumTps, pulseNs, recoveryNs);
    }

    boolean update(boolean permitted, double target, double measured, long now, double minimumTps,
                   long pulseNs, long recoveryOverrideNs) {
        if (!permitted || !Double.isFinite(target) || target <= 0
                || !Double.isFinite(measured) || measured < 100) {
            phase = Phase.WAITING;
            stable = false;
            return false;
        }
        // Time from actual servo commands. Never catch up by skipping a closed interval.
        long elapsed = now - changedAt;
        switch (phase) {
            case WAITING:
                phase = Phase.FIRST;
                break;
            case FIRST:
                if (elapsed < pulseNs) return true;
                closeActivePulse(now);
                return false;
            case GAP:
                if (elapsed < GAP_NS) return false;
                phase = Phase.SECOND;
                break;
            case SECOND:
                if (elapsed < pulseNs) return true;
                closeActivePulse(now);
                return false;
            case RECOVERY:
                if (minimumTps > 0) {
                    if (elapsed < recoveryOverrideNs || measured < minimumTps) return false;
                    phase = Phase.FIRST;
                    break;
                }
                if (Math.abs(target - measured) > TOLERANCE_TPS) {
                    stable = false;
                    return false;
                }
                if (!stable) stableSince = now;
                stable = true;
                if (elapsed < recoveryOverrideNs || now - stableSince < STABLE_NS) return false;
                phase = Phase.FIRST;
                break;
        }
        changedAt = now;
        return phase == Phase.FIRST || phase == Phase.SECOND;
    }
}
