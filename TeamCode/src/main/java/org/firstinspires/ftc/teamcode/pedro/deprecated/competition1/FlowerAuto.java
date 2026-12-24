package org.firstinspires.ftc.teamcode.pedro.deprecated.competition1;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.deprecated.AutoDrive;
import org.firstinspires.ftc.teamcode.pedro.deprecated.AutoField;
import org.firstinspires.ftc.teamcode.pedro.deprecated.competition1.CompetitionPaths.Step;
import org.firstinspires.ftc.teamcode.pedro.subsystem.intake;
import org.firstinspires.ftc.teamcode.pedro.subsystem.loader;
import org.firstinspires.ftc.teamcode.pedro.subsystem.turret;

abstract class FlowerAuto extends LinearOpMode {
    private final String logTag = getClass().getSimpleName();
    private final AutoField field;
    private final boolean audienceSide;
    private static final long HIVE_WAIT_MS = 20_000;
    private static final long PRELOAD_FEED_MS = 2000;
    private static final long FLOWER_FEED_MS = 3000;
    private static final double FLOWER_TRIM_DEG = -5.0; // Clockwise from the calculated Hive bearing.
    private static final long FLYWHEEL_READY_TIMEOUT_MS = 2500;


    private final CompetitionPaths.Route route;
    private final intake intake = new intake();
    private final loader matchLoader = new loader();
    private final turret turret = new turret();
    private Follower follower;
    private boolean flywheelRunning;
    private boolean intakeRunning;
    private boolean mechanismsStopped;
    private double aimTrimDegrees;

    FlowerAuto(AutoField field) {
        this.field = field;
        route = new CompetitionPaths(field).oneTipScoreTable();
        audienceSide = route.start.y() <= Constants.FIELD_CENTER_IN;
    }

    @Override
    public void runOpMode() throws InterruptedException {
        Constants.selectedTeam = field.alliance;
        matchLoader.init(hardwareMap);
        intake.init(hardwareMap);
        intake.stop();
        turret.init(hardwareMap);
        try {
            turret.moveBlocker("close");
            follower = Constants.create(hardwareMap);
            follower.setPose(route.start);
            follower.holdEnd.set(true);
            while (opModeInInit()) {
                updateRobot("INIT");
            }
            waitForStart();
            if (opModeIsActive()) {
                ElapsedTime autoTimer = new ElapsedTime();
                Constants.setTeleOpAutoAlliance(field.alliance);
                matchLoader.position("drive");
                runRoute(autoTimer);
            }
        } finally {
            if (follower != null) {
                follower.stop();
                follower.drivetrain.stop(true);
            }
            stopMechanisms();
        }
    }

    private void runRoute(ElapsedTime autoTimer) {
        Step approach = route.steps[0];
        Step flower = route.steps[1];
        Step park = route.steps[2];
        if (!waitForUprightHive(autoTimer)) {
            if (opModeIsActive()) {
                RobotLog.ii(logTag, "Hive confirmation timed out; parking from %s", follower.pose());
                parkFromCurrentPose(park);
            }
            return;
        }

        flywheelRunning = true;
        if (!shoot("First shot", PRELOAD_FEED_MS)) {
            parkFromCurrentPose(park);
            return;
        }
        if (!drive(approach.name, approach.path) || !drive(flower.name, flower.path)) {
            parkFromCurrentPose(park);
            return;
        }
        aimTrimDegrees = FLOWER_TRIM_DEG;
        matchLoader.position("down");
        waitAtWaypoint("Lowering match loader", flower.waitAfterMs);
        if (!opModeIsActive()) return;
        RobotLog.ii(logTag, "Flower aim command %.1f deg, servo %.3f, trim %+.1f deg at %s",
                turret.commandedAngleDegrees(), turret.turretServo.getPosition(), aimTrimDegrees, follower.pose());
        shoot("Flower shot", FLOWER_FEED_MS);
        stopMechanisms();
        drive(park.name, park.path);
    }

    private boolean waitForUprightHive(ElapsedTime autoTimer) {
        while (opModeIsActive() && autoTimer.milliseconds() < HIVE_WAIT_MS) {
            telemetry.addData("Hive wait remaining (s)", "%.1f",
                    (HIVE_WAIT_MS - autoTimer.milliseconds()) / 1000.0);
            updateRobot("Waiting for upright starting Hive");
            if (turret.isHiveCellUpright(audienceSide) && autoTimer.milliseconds() < HIVE_WAIT_MS) {
                return true;
            }
        }
        return false;
    }

    private boolean shoot(String stage, long feedMs) {
        ScoreTableFeed feed = new ScoreTableFeed();
        PairedFeed pulses = new PairedFeed();
        ElapsedTime timer = new ElapsedTime();
        double startedAt = -1;
        try {
            while (opModeIsActive()) {
                double now = timer.milliseconds();
                double speed = turret.getFlywheelVelocity();
                if (startedAt < 0 && now >= FLYWHEEL_READY_TIMEOUT_MS) {
                    RobotLog.ww(logTag, "%s spin-up timed out at %.0f ticks/s", stage, speed);
                    return false;
                }
                if (startedAt >= 0 && now - startedAt >= feedMs) return true;
                boolean ready = feed.update(speed, now);
                boolean wasOpen = pulses.open();
                double remaining = startedAt < 0 ? feedMs : feedMs - (now - startedAt);
                boolean open = pulses.updateWindow(now, remaining, ready, ready);
                if (open != wasOpen) {
                    if (open && !turret.trackHive(follower.pose(), telemetry, audienceSide)) {
                        RobotLog.ii(logTag, "%s stopped: starting Hive unconfirmed", stage);
                        return false;
                    }
                    if (open && startedAt < 0) startedAt = now;
                    turret.moveBlocker(open ? "open" : "close");
                    RobotLog.ii(logTag, "%s %s at %.0f ticks/s", stage, open ? "feeding" : "paused", speed);
                }
                if (ready != intakeRunning) {
                    intakeRunning = ready;
                    if (!ready) intake.stop();
                }
                updateRobot(open ? stage : stage + (startedAt < 0 ? " spin-up" : " recovering"));
            }
            return false;
        } finally {
            turret.moveBlocker("close");
            intakeRunning = false;
            intake.stop();
        }
    }

    private void waitAtWaypoint(String stage, long durationMs) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < durationMs) {
            updateRobot(stage);
        }
    }

    private void parkFromCurrentPose(Step park) {
        if (opModeIsActive()) {
            stopMechanisms();
            Pose start = follower.pose();
            Pose end = park.path.endPose();
            drive(park.name, Paths.line(start, end).linear(start, end));
        }
    }

    private boolean drive(String stage, Path path) {
        if (!opModeIsActive()) {
            return false;
        }
        long timeoutMs = AutoDrive.timeoutMs(path);
        RobotLog.ii(logTag, "Starting %s at %s", stage, follower.pose());
        follower.follow(path);
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && follower.isBusy()) {
            updateRobot(stage);
            if (follower.isBusy() && timer.milliseconds() >= timeoutMs) {
                AutoDrive.stopTimedOutPath(follower, path, timeoutMs);
                return false;
            }
        }
        return opModeIsActive();
    }

    private void updateRobot(String stage) {
        follower.update();
        Pose pose = follower.pose();
        if (!mechanismsStopped) {
            turret.aimAtHive(pose, audienceSide, aimTrimDegrees, telemetry);
            turret.trackHive(pose, telemetry, audienceSide);
            if (flywheelRunning) {
                turret.setFlywheelVelocity(ScoreTableFeed.TARGET_TPS);
                telemetry.addData("Flywheel (ticks/s)", "%.0f / %.0f",
                        turret.getFlywheelVelocity(), ScoreTableFeed.TARGET_TPS);
            }
            if (intakeRunning) {
                intake.setPowerGradual(1);
            }
        }
        telemetry.addData("Stage", stage);
        telemetry.addData("Pose", pose);
        telemetry.update();
        idle();
    }

    private void stopMechanisms() {
        if (!mechanismsStopped) {
            intake.stop();
            turret.moveBlocker("close");
            turret.setFlywheelVelocity(0);
            matchLoader.position("drive");
            turret.stopTracking();
            mechanismsStopped = true;
        }
    }
}
