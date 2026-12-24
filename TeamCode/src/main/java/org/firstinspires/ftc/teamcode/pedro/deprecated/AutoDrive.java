package org.firstinspires.ftc.teamcode.pedro.deprecated;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

public final class AutoDrive {
    private static final long SETTLE_ALLOWANCE_MS = 2000;
    private static final double TRAVEL_ALLOWANCE_MS_PER_IN = 35;

    private AutoDrive() {}

    public static long timeoutMs(Path path) {
        return SETTLE_ALLOWANCE_MS + (long) Math.ceil(path.curve.length() * TRAVEL_ALLOWANCE_MS_PER_IN);
    }

    public static Command follow(Follower follower, Path path) {
        return follow(follower, path, false);
    }

    public static Command park(Follower follower, Path path) {
        return follow(follower, path, true);
    }

    private static Command follow(Follower follower, Path path, boolean holdAtEnd) {
        ElapsedTime timer = new ElapsedTime();
        long limit = timeoutMs(path);
        return new CommandBuilder()
                .setStart(() -> {
                    follower.follow(path);
                    timer.reset();
                })
                .setDone(() -> !follower.isBusy() || timer.milliseconds() >= limit)
                .setEnd(condition -> {
                    if (condition != EndCondition.NATURALLY) {
                        return;
                    }
                    if (follower.isBusy()) {
                        stopTimedOutPath(follower, path, limit);
                    }
                    if (holdAtEnd) {
                        follower.hold(path.endPose());
                    }
                });
    }

    public static void stopTimedOutPath(Follower follower, Path path, long limitMs) {
        RobotLog.ww("AutoDrive", "Path timed out after %d ms at %s on the way to %s",
                limitMs, follower.pose(), path.endPose());
        follower.stop();
        follower.drivetrain.stop(true);
    }
}
