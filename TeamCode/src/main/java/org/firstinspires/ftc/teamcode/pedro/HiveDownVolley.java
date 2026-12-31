package org.firstinspires.ftc.teamcode.pedro;

/** One stationary 2+2 feed. Count attempts, since the robot has no exit beam. */
final class HiveDownVolley {
    static final double TABLE_TRIM_DEG = -1.0;
    static final double POSITION_IN = .5;
    static final double HEADING_DEG = 2;

    // Both stationary shots are inside the driver table. Never extrapolate a bad pose.
    static double targetTps(double range, double x, double y) {
        ShotTable table = ShotTable.TRIAL_UNALIGNED;
        if (!table.covers(range) || !Double.isFinite(x + y)) return 0;
        return table.ticksPerSecond(range) + ShotTable.trialZoneAdjustment(true, x, y, false);
    }

    private final PairBlocker gate = PairBlocker.autonomous(PairBlocker.Mode.PAIRED);
    private final FlywheelReadiness wheel = new FlywheelReadiness();
    private long alignedSince = -1;
    private int attempts;
    private boolean open;

    int attempts() { return attempts; }
    boolean complete() { return attempts == 4; }
    boolean open() { return open; }

    double command(double target, double measured, long now) {
        return wheel.driverCommand(target, measured, now);
    }

    void update(boolean aligned, double target, double measured, long now) {
        if (complete()) return;
        boolean valid = aligned && target > 0 && Double.isFinite(target)
                && measured >= 100 && Double.isFinite(measured);
        if (!valid) alignedSince = -1;
        else if (alignedSince < 0) alignedSince = now;
        boolean qualified = valid && now - alignedSince >= 150_000_000L;
        // Requalify each opening. A load dip during a pulse must not shorten
        // the servo command or restart the pair on the next loop.
        boolean speed = measured >= FlywheelReadiness.minimum(target) && measured <= target + 20;
        boolean ready = wheel.driverFeed(qualified && (open || speed), target, measured, now, false);
        if (open && !ready) {
            gate.closeActivePulse(now);
            open = false;
            attempts++;
        } else if (ready) {
            boolean next = gate.update(true, target, measured, now);
            if (open && !next) attempts++;
            open = next;
        }
    }
}
