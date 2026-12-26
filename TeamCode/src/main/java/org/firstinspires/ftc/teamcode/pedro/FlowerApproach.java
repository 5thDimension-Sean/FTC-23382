package org.firstinspires.ftc.teamcode.pedro;

/** One bounded visual correction window per flower. Distances are robot-right inches. */
public final class FlowerApproach {
    public enum Action { WAIT, NUDGE, LOCK, RESTORE, PLANNED }
    private static final double LIMIT = .65;
    private long started;
    private boolean active, nudged, returning;
    private double offset;

    public double offset() { return offset; }

    public void reset() {
        active = nudged = returning = false;
        offset = 0;
    }

    public Action update(long now, boolean settled, double right, int center) {
        if (!active) {
            if (!settled) return Action.WAIT;
            active = true;
            started = now;
        }
        if (now - started >= 500_000_000L) {
            offset = 0;
            if (nudged && !returning) {
                returning = true;
                return Action.RESTORE;
            }
            return settled ? Action.PLANNED : Action.WAIT;
        }
        if (!settled || center < 0 || Math.abs(right) > LIMIT) return Action.WAIT;
        int error = center - FlowerAlign.CENTER_X;
        if (Math.abs(error) <= FlowerAlign.TOLERANCE) {
            offset = right;
            return Action.LOCK;
        }
        offset = Math.max(-LIMIT, Math.min(LIMIT, right + Math.copySign(.45, error)));
        nudged = true;
        return Action.NUDGE;
    }
}
