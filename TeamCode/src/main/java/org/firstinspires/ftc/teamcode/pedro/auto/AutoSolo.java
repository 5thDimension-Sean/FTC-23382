package org.firstinspires.ftc.teamcode.pedro.auto;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.subsystem.intake;
import org.firstinspires.ftc.teamcode.pedro.subsystem.loader;
import org.firstinspires.ftc.teamcode.pedro.subsystem.nectarSensors;
import org.firstinspires.ftc.teamcode.pedro.subsystem.turret;

@Autonomous(name = "Auto Solo", group = "Auto")
public class AutoSolo extends OpMode {
    private static final PoseFactory DEGREES = PoseFactory.degrees();
    // RedAutoSolo.pp.json from Pedro Pathing Visualizer.
    private static final Pose START = DEGREES.of(57.064, 8.5174, 90);
    private static final Pose FIRST_WAYPOINT = DEGREES.of(57.3015, 11.0, 90);
    private static final double MAX_WHEEL_POWER = 1.0;
    private static final Pose FIRST_INTAKE_HEADING =
            DEGREES.of(FIRST_WAYPOINT.x(), FIRST_WAYPOINT.y(), 180);
    private static final double TURN_POSITION_TOLERANCE_IN = 2.5;
    private static final double TURN_HEADING_TOLERANCE_DEG = 10;
    private static final double READ_RECOVERY_SECONDS = 0.50;
    private static final int RECOVERY_READY_READS = 3;
    private static final double RECOVERY_POSITION_TOLERANCE_IN = 4;
    private static final double RECOVERY_HEADING_TOLERANCE_DEG = 20;

    private static final double FLYWHEEL_TARGET_TPS = 1500;
    private static final double FLYWHEEL_READY_TPS = FLYWHEEL_TARGET_TPS - 25;
    private static final double SHOT_READY_SECONDS = 2.5;
    private static final String FLOWER_PICKUP = "Intake 3";
    private static final double FLOWER_WHEEL_POWER = 0.50;
    private static final double LOADER_MOVE_SECONDS = 0.75;
    private static final double FLOWER_COLLECTION_SECONDS = 2.0;

    private enum LoaderWait { LOWERING, COLLECTING, RAISING }

    private static final class Segment {
        final String name;
        final Path path;
        final boolean settleAtEnd;
        final double shotSeconds;
        final Pose[] turnTargets;

        Segment(String name, Path path) {
            this(name, path, false, 0);
        }

        Segment(String name, Path path, boolean settleAtEnd, double shotSeconds, Pose... turnTargets) {
            this.name = name;
            this.path = path;
            this.settleAtEnd = settleAtEnd;
            this.shotSeconds = shotSeconds;
            this.turnTargets = turnTargets;
        }
    }

    private static final class SampledPinpointLocalizer extends PinpointLocalizer {
        SampledPinpointLocalizer(HardwareMap hardwareMap) {
            super(hardwareMap, Constants.localizerConfig);
            sample();
        }

        void sample() {
            super.update();
        }

        @Override
        public void update() {
            // Auto Solo samples and validates the pose before allowing a follower update.
        }
    }

    private final intake intake = new intake();
    private final loader loader = new loader();
    private final turret turret = new turret();
    private final nectarSensors nectar = new nectarSensors();
    private final ElapsedTime shotTimer = new ElapsedTime();
    private final ElapsedTime loaderTimer = new ElapsedTime();
    private LoaderWait loaderWait;
    private boolean loaderDeployed;
    private double wheelPowerLimit = MAX_WHEEL_POWER;
    private boolean shotPending;
    private String firstShotResult = "Pending";
    private boolean feedingWindowStarted;
    private final Pose fieldToAimFrame = Constants.RED_HIVE_AIM_ORIGIN.invert();
    private boolean intakeInitialized;
    private boolean turretInitialized;
    private final ElapsedTime recoveryTime = new ElapsedTime();
    private GoBildaPinpointDriver pinpoint;
    private SampledPinpointLocalizer localizer;
    private Mecanum drivetrain;
    private Follower follower;
    private Pose lastReadyPose;
    private GoBildaPinpointDriver.DeviceStatus recoveryStartStatus;
    private int recoveredReadCount;
    private int consecutiveReadyReads;
    private Segment[] route;
    private int segmentIndex;
    private int turnTargetIndex;
    private double pathProgress;
    private int pinpointFaultLoopTimeUs;
    private double pinpointFaultAtSeconds = Double.NaN;
    private double pinpointReadyAfterSeconds = Double.NaN;
    private boolean startPoseInitialized;
    private boolean running;
    private String status = "Waiting for PLAY";

    @Override
    public void init() {
        Constants.selectedTeam = Constants.colorRight;
        Constants.setTeleOpAimOrigin(null);
        intake.init(hardwareMap);
        intakeInitialized = true;
        intake.stop();
        turret.init(hardwareMap);
        turretInitialized = true;
        turret.moveBlocker("close");
        turret.moveLink("close");
        nectar.init(hardwareMap);
        loader.init(hardwareMap);
        loader.position("up");
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        drivetrain = new Mecanum(hardwareMap, Constants.drivetrainConfig) {
            @Override
            public void drive(DrivePowers powers, boolean manual) {
                double peak = 0;
                for (double wheelPower : computeWheelPowersUnnormalized(powers)) {
                    peak = Math.max(peak, Math.abs(wheelPower));
                }
                if (!Double.isFinite(peak)) {
                    stop(true);
                    return;
                }
                double scale = Math.min(1.0, wheelPowerLimit / peak);
                super.drive(new DrivePowers(powers.forward() * scale,
                        powers.strafe() * scale, powers.turn() * scale), manual);
            }
        };
        localizer = new SampledPinpointLocalizer(hardwareMap);
        follower = new Follower(localizer, drivetrain, new Foresight(Constants.foresightConfig));
        follower.stop();
        initializeStartPose();
    }

    @Override
    public void init_loop() {
        localizer.sample();
        initializeStartPose();
        showTelemetry();
    }

    private void initializeStartPose() {
        if (!startPoseInitialized && pinpointReady()) {
            follower.setPose(START);
            localizer.sample();
            startPoseInitialized = true;
        }
    }

    @Override
    public void start() {
        localizer.sample();
        if (!pinpointReady()) {
            status = "Drive disabled: Pinpoint is not ready";
            return;
        }
        if (!startPoseInitialized || !finitePose(follower.pose())) {
            status = "Drive disabled: No valid INIT pose";
            return;
        }
        setLoaderTravelPosition();
        lastReadyPose = follower.pose();
        Constants.setTeleOpAimOrigin(Constants.RED_HIVE_AIM_ORIGIN);
        route = buildRoute();
        segmentIndex = 0;
        running = true;
        startSegment();
    }

    private Segment[] buildRoute() {
        // Match redLeft's Garden lane and pickup endpoint.
        Pose gardenEntry = DEGREES.of(31.5, 6.5, 180);
        Pose firstIntake = DEGREES.of(10, 6.5, 180);
        Pose hiveCheck = DEGREES.of(57.6598, 12.0277, 90);
        Pose secondShoot = DEGREES.of(57.9839, 123.5061, 90);
        Pose secondShootHalfTurn = secondShoot.withHeading(Math.toRadians(180));
        Pose secondShootFacingHive = secondShoot.withHeading(Math.toRadians(270));
        Pose pathFiveEnd = DEGREES.of(58.6019, 114.4175, 270);
        Pose thirdIntake = DEGREES.of(46.8924, 127.8338, 90);
        Pose thirdShootHalfTurn = thirdIntake.withHeading(Math.toRadians(180));
        Pose thirdShoot = DEGREES.of(58.2391, 113.2308, 270);
        Pose park = DEGREES.of(8.5392, 111.1749, 0);

        return new Segment[] {
            new Segment("First shoot", Paths.line(START, FIRST_WAYPOINT)
                    .linear(START, FIRST_WAYPOINT), true, 1.0),
            new Segment("Intake first balls", Paths.path(
                    Paths.line(FIRST_INTAKE_HEADING, gardenEntry).constant(gardenEntry),
                    Paths.line(gardenEntry, firstIntake).constant(firstIntake)), true, 0),
            new Segment("CheckHive", Paths.line(firstIntake, hiveCheck)
                    .linear(firstIntake, hiveCheck, 0.75), true, 2.0),
            // Two quarter-turn targets keep the turn direction stable near 180 degrees of error.
            new Segment("Second shoot", Paths.curve(hiveCheck,
                    DEGREES.of(56.5, 40, 90), DEGREES.of(56.5, 96, 90), secondShoot)
                    .linear(hiveCheck, secondShoot),
                    false, 1.0, secondShootHalfTurn, secondShootFacingHive),
            line("Path 5", secondShootFacingHive, pathFiveEnd),
            new Segment(FLOWER_PICKUP, Paths.curve(pathFiveEnd,
                    DEGREES.of(45.3284, 109.549, 0), thirdIntake)
                    .heading(Interpolator.piecewise()
                            .until(0.5, Interpolator.linear(pathFiveEnd, secondShootHalfTurn))
                            .until(1, Interpolator.linear(secondShootHalfTurn, thirdIntake))), true, 0),
            new Segment("Shoot 3", Paths.curve(thirdIntake,
                    DEGREES.of(31.0218, 102.7845, 0), thirdShoot)
                    .heading(Interpolator.piecewise()
                            .until(0.5, Interpolator.linear(thirdIntake, thirdShootHalfTurn))
                            .until(1, Interpolator.linear(thirdShootHalfTurn, thirdShoot))), true, 2.0),
            line("Park", thirdShoot, park)
        };
    }

    private Segment line(String name, Pose from, Pose to) {
        return new Segment(name, Paths.line(from, to).linear(from, to));
    }

    private void startSegment() {
        Segment segment = route[segmentIndex];
        status = "Path " + (segmentIndex + 1) + "/" + route.length + ": " + segment.name;
        pathProgress = 0;
        turnTargetIndex = -1;
        boolean flowerPickup = FLOWER_PICKUP.equals(segment.name);
        wheelPowerLimit = flowerPickup ? FLOWER_WHEEL_POWER : MAX_WHEEL_POWER;
        if (flowerPickup) {
            pauseForLoader(LoaderWait.LOWERING);
            loader.position("down");
            loaderDeployed = true;
        } else {
            follower.follow(segment.path);
        }
    }

    @Override
    public void loop() {
        if (running) {
            updatePath();
            if (running && recoveryStartStatus == null) {
                Pose fieldPose = follower.pose();
                turret.aimAtGoal(fieldToAimFrame.compose(fieldPose), telemetry);
                boolean parking = segmentIndex == route.length - 1;
                turret.setFlywheelVelocity(parking ? 0 : FLYWHEEL_TARGET_TPS);
                boolean targetConfirmed = turret.trackHive(fieldPose, telemetry, segmentIndex < 3);
                double flywheelVelocity = turret.getFlywheelVelocity();
                telemetry.addData("Flywheel (actual / target ticks/s)", "%.0f / %.0f",
                        flywheelVelocity, parking ? 0.0 : FLYWHEEL_TARGET_TPS);
                if (shotPending) {
                    updateShot(segmentIndex == 0 || targetConfirmed, flywheelVelocity);
                }
                if (running) {
                    intake.setPowerGradual(1.0);
                }
                telemetry.addData("Blocker command", "%.2f", turret.blocker.getPosition());
            }
        } else {
            localizer.sample();
            if (Double.isFinite(pinpointFaultAtSeconds)
                    && Double.isNaN(pinpointReadyAfterSeconds) && pinpointReady()) {
                pinpointReadyAfterSeconds = getRuntime() - pinpointFaultAtSeconds;
            }
        }
        showTelemetry();
    }

    private void updatePath() {
        localizer.sample();
        GoBildaPinpointDriver.DeviceStatus deviceStatus = pinpoint.getDeviceStatus();
        boolean ready = deviceStatus == GoBildaPinpointDriver.DeviceStatus.READY;
        if (!ready) {
            if (deviceStatus != GoBildaPinpointDriver.DeviceStatus.NOT_READY
                    && deviceStatus != GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ) {
                finishPinpointFault("Pinpoint " + deviceStatus);
                return;
            }
            if (recoveryStartStatus == null) {
                drivetrain.stop(true);
                intake.stop();
                closeFeed();
                recoveryStartStatus = deviceStatus;
                consecutiveReadyReads = 0;
                recoveryTime.reset();
            }
        }

        Pose pose = follower.pose();
        if (ready && !finitePose(pose)) {
            finishPinpointFault("Non-finite Pinpoint pose");
            return;
        }
        if (recoveryStartStatus != null && !recoverRead(ready, pose)) {
            return;
        }

        lastReadyPose = pose;
        if (loaderWait != null) {
            if (loaderWait == LoaderWait.RAISING) {
                follower.update();
            }
            updateLoaderWait();
            return;
        }
        follower.update();
        if (shotPending) {
            return;
        }
        Segment segment = route[segmentIndex];
        Pose[] turnTargets = segment.turnTargets;
        if (turnTargetIndex < 0) {
            pathProgress = follower.parametricCompletion();
            if (!follower.atParametricEnd()) {
                return;
            }
            if (segment.settleAtEnd && (follower.following() || follower.isBusy())) {
                pathProgress = 1;
                return;
            }
        } else if (!nearPose(pose, turnTargets[turnTargetIndex],
                TURN_POSITION_TOLERANCE_IN, TURN_HEADING_TOLERANCE_DEG)) {
            return;
        }

        turnTargetIndex++;
        if (turnTargetIndex < turnTargets.length) {
            pathProgress = 1;
            follower.hold(turnTargets[turnTargetIndex], true);
            return;
        }

        if (FLOWER_PICKUP.equals(segment.name)) {
            pathProgress = 1;
            pauseForLoader(LoaderWait.COLLECTING);
            return;
        }
        if (segment.shotSeconds > 0) {
            Pose shotPose = turnTargets.length == 0
                    ? segment.path.endPose() : turnTargets[turnTargets.length - 1];
            follower.hold(shotPose, true);
            pathProgress = 1;
            turnTargetIndex = -1;
            if (loaderDeployed) {
                setLoaderTravelPosition();
                loaderDeployed = false;
                loaderWait = LoaderWait.RAISING;
                loaderTimer.reset();
            } else {
                beginShot();
            }
            return;
        }
        advanceSegment();
    }

    private void setLoaderTravelPosition() {
        loader.loaderLeft.setPosition(0.95);
        loader.loaderRight.setPosition(0.05);
    }

    private void pauseForLoader(LoaderWait wait) {
        follower.stop();
        drivetrain.stop(true);
        loaderWait = wait;
        loaderTimer.reset();
    }

    private void updateLoaderWait() {
        double waitSeconds = loaderWait == LoaderWait.COLLECTING
                ? FLOWER_COLLECTION_SECONDS : LOADER_MOVE_SECONDS;
        if (loaderTimer.seconds() < waitSeconds) {
            return;
        }

        switch (loaderWait) {
            case LOWERING:
                loaderWait = null;
                follower.follow(route[segmentIndex].path);
                break;
            case COLLECTING:
                loaderWait = null;
                advanceSegment();
                break;
            case RAISING:
                loaderWait = null;
                beginShot();
                break;
        }
    }

    private void beginShot() {
        shotPending = true;
        feedingWindowStarted = false;
        shotTimer.reset();
    }

    private void updateShot(boolean targetConfirmed, double flywheelVelocity) {
        boolean ready = targetConfirmed && flywheelVelocity >= FLYWHEEL_READY_TPS;
        if (!feedingWindowStarted && ready && shotTimer.seconds() < SHOT_READY_SECONDS) {
            feedingWindowStarted = true;
            shotTimer.reset();
        }
        double deadline = feedingWindowStarted
                ? route[segmentIndex].shotSeconds : SHOT_READY_SECONDS;
        if (shotTimer.seconds() >= deadline) {
            if (segmentIndex == 0 && !feedingWindowStarted) {
                firstShotResult = String.format(java.util.Locale.US,
                        "Skipped: flywheel %.0f / %.0f minimum",
                        flywheelVelocity, FLYWHEEL_READY_TPS);
            }
            telemetry.addData("Shot", feedingWindowStarted ? "Window complete" : "Skipped: readiness timeout");
            closeFeed();
            shotPending = false;
            advanceSegment();
            return;
        }
        // Match redLeft: wheel speed qualifies the start of the shot window.
        if (feedingWindowStarted && targetConfirmed) {
            turret.moveLink(nectar.nectarPresent(telemetry) ? "close" : "open");
            turret.moveBlocker("open");
            if (segmentIndex == 0) {
                firstShotResult = "Feed commanded (blocker 0.17)";
            }
            intake.setKickersEnabled(true);
            telemetry.addData("Shot", "Feeding");
        } else {
            closeFeed();
            telemetry.addData("Shot", "%s; flywheel %.0f / %.0f minimum",
                    segmentIndex == 0 ? "First shot spin-up" : targetConfirmed
                            ? "Hive confirmed upright" : "Expected hive side not confirmed upright",
                    flywheelVelocity, FLYWHEEL_READY_TPS);
        }
    }

    private void closeFeed() {
        intake.setKickersEnabled(false);
        turret.moveBlocker("close");
        turret.moveLink("close");
    }

    private void advanceSegment() {
        segmentIndex++;
        if (segmentIndex == route.length) {
            finish("All " + route.length + " paths completed");
        } else {
            startSegment();
        }
    }

    private boolean recoverRead(boolean ready, Pose pose) {
        if (recoveryTime.seconds() >= READ_RECOVERY_SECONDS) {
            finishPinpointFault("Pinpoint did not recover from " + recoveryStartStatus);
            return false;
        }

        consecutiveReadyReads = ready ? consecutiveReadyReads + 1 : 0;
        if (consecutiveReadyReads < RECOVERY_READY_READS) {
            return false;
        }
        if (!nearPose(pose, lastReadyPose, RECOVERY_POSITION_TOLERANCE_IN,
                RECOVERY_HEADING_TOLERANCE_DEG)) {
            finishPinpointFault("Pinpoint pose jumped after " + recoveryStartStatus);
            return false;
        }

        recoveryStartStatus = null;
        recoveredReadCount++;
        return true;
    }

    private boolean pinpointReady() {
        return pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    private boolean finitePose(Pose pose) {
        return Double.isFinite(pose.x()) && Double.isFinite(pose.y())
                && Double.isFinite(pose.heading());
    }

    private boolean nearPose(Pose actual, Pose target, double distanceIn, double headingDeg) {
        double headingError = AngleUnit.normalizeRadians(actual.heading() - target.heading());
        return Math.hypot(actual.x() - target.x(), actual.y() - target.y()) <= distanceIn
                && Math.abs(Math.toDegrees(headingError)) <= headingDeg;
    }

    private void finishPinpointFault(String reason) {
        pinpointFaultAtSeconds = getRuntime();
        pinpointFaultLoopTimeUs = pinpoint.getLoopTime();
        finish(reason + " on " + status);
    }

    private void finish(String message) {
        stop();
        status = message;
    }

    private void showTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("Auto Solo", status);
        telemetry.addData("First shot result", firstShotResult);
        if (loaderWait != null) {
            telemetry.addData("Flower loader", "%s (%.2f s)", loaderWait, loaderTimer.seconds());
        }
        telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
        if (recoveryStartStatus != null) {
            telemetry.addData("Pinpoint recovery", "%s, %d/%d ready readings",
                    recoveryStartStatus, consecutiveReadyReads, RECOVERY_READY_READS);
        } else if (recoveredReadCount > 0) {
            telemetry.addData("Pinpoint recovery", "Resumed %d time(s)", recoveredReadCount);
        }
        telemetry.addData("Pose (in, deg)", "%.2f, %.2f, %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        if (running) {
            telemetry.addData("Path progress", "%.2f", pathProgress);
            telemetry.addData("Follower", "%s, busy=%s", follower.mode(), follower.isBusy());
            Segment segment = route[segmentIndex];
            double targetHeading = segment.path.heading(pathProgress);
            if (turnTargetIndex >= 0) {
                Pose turnTarget = segment.turnTargets[turnTargetIndex];
                targetHeading = turnTarget.heading();
                telemetry.addData("Turn to hive", "%d/%d, %.1f in from shooting point",
                        turnTargetIndex + 1, segment.turnTargets.length, pose.distance(turnTarget));
            }
            telemetry.addData("Path target heading (deg)", "%.1f", Math.toDegrees(targetHeading));
        } else if (Double.isFinite(pinpointFaultAtSeconds)) {
            telemetry.addData("Path progress at fault", "%.1f%%", 100 * pathProgress);
            telemetry.addData("Last READY pose (in, deg)", "%.2f, %.2f, %.1f",
                    lastReadyPose.x(), lastReadyPose.y(), Math.toDegrees(lastReadyPose.heading()));
            telemetry.addData("Pinpoint loop at fault (us)", pinpointFaultLoopTimeUs);
            if (Double.isFinite(pinpointReadyAfterSeconds)) {
                telemetry.addData("Pinpoint returned to READY after", "%.2f s", pinpointReadyAfterSeconds);
            }
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        running = false;
        recoveryStartStatus = null;
        if (intakeInitialized) {
            intake.stop();
        }
        if (turretInitialized) {
            closeFeed();
            turret.setFlywheelVelocity(0);
            turret.stopTracking();
        }
        if (follower != null) {
            follower.stop();
        }
        if (drivetrain != null) {
            drivetrain.stop(true);
        }
    }
}
