package org.firstinspires.ftc.teamcode.pedro.deprecated.competition1;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pedro.subsystem.turret;

import java.util.function.BooleanSupplier;
import java.util.function.Consumer;

/** Timed blocker pulses for the stationary four-ball starting shots. */
final class AudienceFeed {
    static final double PRELOAD_TARGET_TPS = 1550;
    static final double PRELOAD_MIN_TPS = 1500;
    private static final double PRELOAD_MAX_TPS = 1570;
    private static final int PULSES = 4;
    private static final long STABLE_MS = 120;
    private static final long TIMEOUT_MS = 5000;

    static boolean run(boolean preload, boolean audienceSide, turret shooter, double target,
                       BooleanSupplier active, Consumer<String> update) {
        String name = preload ? "Preload" : "Garden shot";
        ElapsedTime timer = new ElapsedTime();
        double readyTps = preload ? PRELOAD_MIN_TPS : target - 40;
        double stableSince = -1;
        PairedFeed pulses = new PairedFeed();
        shooter.moveBlocker("close");
        try {
            while (active.getAsBoolean() && timer.milliseconds() < TIMEOUT_MS) {
                if (!preload && !shooter.isHiveCellUpright(audienceSide)) {
                    RobotLog.ii("AudienceFeed", "Stopping garden shot: starting Hive %s after %d pulses",
                            shooter.isHiveCellTipped(audienceSide) ? "tipped" : "unconfirmed", pulses.completed());
                    return false;
                }
                double now = timer.milliseconds();
                double speed = shooter.getFlywheelVelocity();
                boolean wasOpen = pulses.open();
                if (wasOpen || !Double.isFinite(speed) || speed < readyTps
                        || (preload && speed > PRELOAD_MAX_TPS)) {
                    stableSince = -1;
                } else if (stableSince < 0) {
                    stableSince = now;
                }
                boolean open = pulses.update(now, stableSince >= 0 && now - stableSince >= STABLE_MS,
                        Double.isFinite(speed) && speed >= readyTps - 30);
                if (open != wasOpen) shooter.moveBlocker(open ? "open" : "close");
                if (pulses.completed() == PULSES) return true;
                update.accept(name + (open ? " feeding " : " recovering ") + (pulses.completed() + 1));
            }
            RobotLog.ww("AudienceFeed", "%s ended after %d pulses at %.0f / %.0f ticks/s",
                    name, pulses.completed(), shooter.getFlywheelVelocity(), target);
            return false;
        } finally {
            shooter.moveBlocker("close");
        }
    }
}
