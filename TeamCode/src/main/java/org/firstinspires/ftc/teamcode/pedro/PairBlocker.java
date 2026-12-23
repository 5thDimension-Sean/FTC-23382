package org.firstinspires.ftc.teamcode.pedro;

/** TeleOp only. Each timed pulse assumes one ball passes the blocker. */
public final class PairBlocker {
    private static final long PULSE_NS = 220_000_000L;
    private static final long GAP_NS = 120_000_000L;
    private static final long MIN_RECOVERY_NS = 400_000_000L;
    private static final long STABLE_NS = 80_000_000L;
    private static final double TOLERANCE_TPS = 20;

    private enum Phase { WAITING, FIRST, GAP, SECOND, RECOVERY }
    private Phase phase = Phase.WAITING;
    private long changedAt;
    private long stableSince;
    private boolean stable;

    public String phase() { return phase.name(); }

    public boolean update(boolean permitted, double target, double measured, long now) {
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
                if (elapsed < PULSE_NS) return true;
                phase = Phase.GAP;
                break;
            case GAP:
                if (elapsed < GAP_NS) return false;
                phase = Phase.SECOND;
                break;
            case SECOND:
                if (elapsed < PULSE_NS) return true;
                phase = Phase.RECOVERY;
                stable = false;
                break;
            case RECOVERY:
                if (Math.abs(target - measured) > TOLERANCE_TPS) {
                    stable = false;
                    return false;
                }
                if (!stable) stableSince = now;
                stable = true;
                if (elapsed < MIN_RECOVERY_NS || now - stableSince < STABLE_NS) return false;
                phase = Phase.FIRST;
                break;
        }
        changedAt = now;
        return phase == Phase.FIRST || phase == Phase.SECOND;
    }
}
