package org.firstinspires.ftc.teamcode.pedro.deprecated.competition1;

/** Require sustained recovery before admitting another ball after a speed drop. */
final class ScoreTableFeed {
    static final double TARGET_TPS = 1500;
    private static final double READY_TPS = TARGET_TPS - 40;
    private static final double PAUSE_TPS = TARGET_TPS - 80;
    private static final long RECOVERY_MS = 80;
    private double readySince = -1;
    private boolean feeding;

    boolean update(double speed, double nowMs) {
        if (!Double.isFinite(speed) || speed < PAUSE_TPS) {
            feeding = false;
            readySince = -1;
        } else if (!feeding) {
            if (speed < READY_TPS) readySince = -1;
            else if (readySince < 0) readySince = nowMs;
            else if (nowMs - readySince >= RECOVERY_MS) feeding = true;
        }
        return feeding;
    }
}
