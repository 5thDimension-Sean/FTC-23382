package org.firstinspires.ftc.teamcode.pedro;

/** TeleOp only. Each timed pulse assumes one ball passes the blocker. */
public final class PairBlocker {
    public enum Mode { AUTO, RAPID, PAIRED }
    private static final double RAPID_IN = 80;
    private static final double PAIRED_IN = 85;
    private Mode mode = Mode.AUTO;
    private boolean paired;
    private static final long PULSE_NS = 100_000_000L;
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

    public Mode mode() { return mode; }

    public void cycleMode() {
        mode = mode == Mode.AUTO ? Mode.RAPID : mode == Mode.RAPID ? Mode.PAIRED : Mode.AUTO;
        paired = mode == Mode.PAIRED;
        phase = Phase.WAITING;
        stable = false;
    }

    // Only a confirmed pivot-to-Hive range can change Auto's last selection.
    public boolean select(double inches, boolean wasFeeding, long now) {
        if (mode != Mode.AUTO || !Double.isFinite(inches) || inches <= 0) return paired;
        if (inches <= RAPID_IN) {
            paired = false;
            phase = Phase.WAITING;
            stable = false;
        } else if (!paired && inches >= PAIRED_IN) {
            paired = true;
            // Close an ongoing rapid stream and let the wheel recover before the first pair.
            phase = wasFeeding ? Phase.RECOVERY : Phase.WAITING;
            changedAt = now;
            stable = false;
        }
        return paired;
    }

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
