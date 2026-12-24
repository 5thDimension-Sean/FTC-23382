package org.firstinspires.ftc.teamcode.pedro.deprecated.competition1;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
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

abstract class GardenAuto extends LinearOpMode {
    private static final long FEED_MS = 2000;
    private static final long FLYWHEEL_READY_TIMEOUT_MS = 2500;
    private static final long LOADER_SETTLE_MS = 500;
    private static final double SCORER_SIDE_TARGET_TPS = 1450;
    private static final double TWO_TIP_SCORER_TRIM_DEG = -10.0;


    enum Strategy { ONE_TIP, TWO_TIP }
    private final Strategy strategy;
    private final AutoField field;
    private final boolean startAudience;
    private final CompetitionPaths.Route route;
    private final intake intake = new intake();
    private final loader matchLoader = new loader();
    private final turret turret = new turret();
    private Follower follower;
    private boolean collecting;
    private boolean mechanismsStopped;
    private double flywheelTarget;
    private double farTrimDegrees;

    GardenAuto(Strategy strategy, AutoField field) {
        this.field = field;
        CompetitionPaths paths = new CompetitionPaths(field);
        this.strategy = strategy;
        route = strategy == Strategy.TWO_TIP ? paths.twoTipAudience() : paths.oneTipAudience();
        startAudience = route.start.y() <= Constants.FIELD_CENTER_IN;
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
                Constants.setTeleOpAutoAlliance(field.alliance);
                matchLoader.position("drive");
                runRoute();
            }
        } finally {
            if (follower != null) {
                follower.stop();
                follower.drivetrain.stop(true);
            }
            stopMechanisms();
        }
    }

    private void runRoute() {
        Step garden = route.steps[0];
        Step park = route.steps[route.steps.length - 1];

        flywheelTarget = AudienceFeed.PRELOAD_TARGET_TPS;
        if (strategy == Strategy.TWO_TIP) {
            shoot("Preload", false, AudienceFeed.PRELOAD_MIN_TPS);
        } else {
            shootAtStart(true);
        }
        if (!opModeIsActive()) return;
        flywheelTarget = 0;
        turret.setFlywheelVelocity(0);

        collecting = true;
        if (!drive(garden) || !waitAtWaypoint("Collecting garden balls", garden.waitAfterMs)) {
            return;
        }
        stopIntake();
        if (strategy == Strategy.TWO_TIP) {
            if (!runFarSide(route.steps[1])) return;
        } else if (!returnToStart()) {
            return;
        }
        stopMechanisms();
        drive(park);
    }

    private boolean returnToStart() {
        Step startReturn = route.steps[1];
        if (!drive(startReturn) || !waitAtWaypoint("Checking starting Hive", startReturn.waitAfterMs)) {
            return false;
        }

        if (!turret.trackHive(follower.pose(), telemetry, startAudience)) {
            RobotLog.ii(getClass().getSimpleName(), "Skipping garden shot: starting Hive %s",
                    turret.isHiveCellTipped(startAudience) ? "tipped" : "unconfirmed");
        } else {
            flywheelTarget = Constants.flywheelTargetTps(follower.pose());
            shootAtStart(false);
            stopIntake();
        }

        return true;
    }

    private boolean runFarSide(Step otherSide) {
        // Aim during the approach so the trim is in place before the blocker opens.
        farTrimDegrees = TWO_TIP_SCORER_TRIM_DEG;
        flywheelTarget = SCORER_SIDE_TARGET_TPS;
        if (!drive(otherSide)) {
            return false;
        }

        boolean shotAtWaypoint = shoot("Cross-field shot", true);
        if (!opModeIsActive()) {
            return false;
        }
        if (!shotAtWaypoint) {
            matchLoader.position("down");
            if (!waitAtWaypoint("Lowering match loader", LOADER_SETTLE_MS)) {
                return false;
            }
        }

        collecting = true;
        // Collect through the approach and all pickup cycles, leaving park for runRoute.
        for (int i = 2; i < route.steps.length - 1; i++) {
            Step step = route.steps[i];
            if (!drive(step) || !waitAtWaypoint("Collecting flower balls", step.waitAfterMs)) {
                return false;
            }
        }
        shoot("Flower shot", false);
        return opModeIsActive();
    }

    private void shootAtStart(boolean preload) {
        collecting = true;
        AudienceFeed.run(preload, startAudience, turret, flywheelTarget, this::opModeIsActive, this::updateRobot);
    }

    private boolean shoot(String stage, boolean lowerLoaderWhileFeeding) {
        double readyTps = flywheelTarget < Constants.FLYWHEEL_MIN_FEED_TPS
                ? 0.95 * flywheelTarget : Constants.FLYWHEEL_MIN_FEED_TPS;
        return shoot(stage, lowerLoaderWhileFeeding, readyTps);
    }

    private boolean shoot(String stage, boolean lowerLoaderWhileFeeding, double readyTps) {
        ElapsedTime spinup = new ElapsedTime();
        while (opModeIsActive() && spinup.milliseconds() < FLYWHEEL_READY_TIMEOUT_MS
                && turret.getFlywheelVelocity() < readyTps) {
            updateRobot(stage + " spin-up");
        }
        if (!opModeIsActive()) {
            return false;
        }
        if (!(turret.getFlywheelVelocity() >= readyTps)) {
            RobotLog.ww(getClass().getSimpleName(), "%s skipped: flywheel reached %.0f ticks/s",
                    stage, turret.getFlywheelVelocity());
            return false;
        }

        collecting = true;
        if (lowerLoaderWhileFeeding) {
            matchLoader.position("down");
        }
        PairedFeed pulses = new PairedFeed();
        ElapsedTime timer = new ElapsedTime();
        try {
            while (opModeIsActive()) {
                double now = timer.milliseconds();
                if (now >= FEED_MS) return true;
                boolean wasOpen = pulses.open();
                double speed = turret.getFlywheelVelocity();
                boolean open = pulses.updateWindow(now, FEED_MS - now, speed >= readyTps, Double.isFinite(speed));
                if (open != wasOpen) turret.moveBlocker(open ? "open" : "close");
                updateRobot(stage + (open ? " feeding" : " waiting"));
            }
            return false;
        } finally {
            turret.moveBlocker("close");
        }
    }

    private boolean drive(Step step) {
        if (!opModeIsActive()) {
            return false;
        }
        long timeoutMs = AutoDrive.timeoutMs(step.path);
        RobotLog.ii(getClass().getSimpleName(), "Starting %s at %s", step.name, follower.pose());
        follower.follow(step.path);
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && follower.isBusy()) {
            updateRobot(step.name);
            if (follower.isBusy() && timer.milliseconds() >= timeoutMs) {
                return step.finishTimeout(follower, timeoutMs);
            }
        }
        return opModeIsActive();
    }

    private boolean waitAtWaypoint(String stage, long durationMs) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < durationMs) {
            updateRobot(stage);
        }
        return opModeIsActive();
    }

    private void updateRobot(String stage) {
        follower.update();
        Pose pose = follower.pose();
        if (!mechanismsStopped) {
            boolean audienceSide = pose.y() <= Constants.FIELD_CENTER_IN;
            turret.aimAtHive(pose, audienceSide, audienceSide == startAudience ? 0 : farTrimDegrees, telemetry);
            // Blue two-tip reports vision without gating the cross-field shot.
            if (strategy != Strategy.TWO_TIP || field == AutoField.BLUE) {
                turret.trackHive(pose, telemetry, audienceSide);
            }
            if (flywheelTarget > 0) {
                turret.setFlywheelVelocity(flywheelTarget);
                telemetry.addData("Flywheel (ticks/s)", "%.0f / %.0f",
                        turret.getFlywheelVelocity(), flywheelTarget);
            }
            if (collecting) {
                intake.setPowerGradual(1);
            }
        }
        telemetry.addData("Stage", stage);
        telemetry.addData("Pose", pose);
        telemetry.update();
        idle();
    }

    private void stopIntake() {
        collecting = false;
        intake.stop();
    }

    private void stopMechanisms() {
        if (!mechanismsStopped) {
            stopIntake();
            turret.moveBlocker("close");
            turret.setFlywheelVelocity(0);
            matchLoader.position("drive");
            turret.stopTracking();
            mechanismsStopped = true;
        }
    }
}
