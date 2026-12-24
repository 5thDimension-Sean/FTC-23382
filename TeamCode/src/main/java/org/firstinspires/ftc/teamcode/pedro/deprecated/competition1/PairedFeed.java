package org.firstinspires.ftc.teamcode.pedro.deprecated.competition1;

import org.firstinspires.ftc.teamcode.pedro.PairBlocker;

/** One instance per shooting stage. Counts blocker commands, not confirmed balls. */
final class PairedFeed {
    private static final long OPEN_MS = 220;
    private static final long BETWEEN_SHOTS_MS = 120;
    private static final long BETWEEN_PAIRS_MS = PairBlocker.AUTO_RECOVERY_MS;
    private int completed;
    private boolean open;
    private double changeAt;

    boolean open() { return open; }
    int completed() { return completed; }

    boolean updateWindow(double nowMs, double remainingMs, boolean canStart, boolean canContinue) {
        // Reserve both pulses before starting another pair near the stage deadline.
        long needed = completed % 2 == 0 ? 2 * OPEN_MS + BETWEEN_SHOTS_MS : OPEN_MS;
        return update(nowMs, canStart && remainingMs >= needed, canContinue && remainingMs > 0);
    }

    boolean update(double nowMs, boolean canStart, boolean canContinue) {
        if (open) {
            if (!canContinue || nowMs >= changeAt) {
                open = false;
                completed++;
                changeAt = nowMs + (completed % 2 == 0 ? BETWEEN_PAIRS_MS : BETWEEN_SHOTS_MS);
            }
        } else if (canStart && canContinue && nowMs >= changeAt) {
            open = true;
            changeAt = nowMs + OPEN_MS;
        }
        return open;
    }
}
