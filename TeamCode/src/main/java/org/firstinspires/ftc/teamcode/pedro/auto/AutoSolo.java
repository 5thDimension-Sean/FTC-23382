package org.firstinspires.ftc.teamcode.pedro.auto;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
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
// import org.firstinspires.ftc.teamcode.pedro.subsystem.nectarSensors;
import org.firstinspires.ftc.teamcode.pedro.subsystem.turret;

public class AutoSolo extends OpMode {
    private static final PoseFactory DEGREES = PoseFactory.degrees();
    // RedAutoSolo.pp.json from Pedro Pathing Visualizer.
    private static final Pose START = DEGREES.of(55.8398, 7.047, 180);
    private static final double MAX_WHEEL_POWER = 1.0;
    private static final double READ_RECOVERY_SECONDS = 0.50;
    private static final int RECOVERY_READY_READS = 3;
    private static final double RECOVERY_POSITION_TOLERANCE_IN = 4;
    private static final double RECOVERY_HEADING_TOLERANCE_DEG = 20;

    private static final double SHOT_READY_SECONDS = 2.5;
    private static final double OPENING_FEED_SECONDS = 2.5;

    private static final class Segment {
        final String name;
        final Path path;

        Segment(String name, Path path) {
            this.name = name;
            this.path = path;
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
    // private final nectarSensors nectar = new nectarSensors();
    private final ElapsedTime shotTimer = new ElapsedTime();
    private final ElapsedTime pathTimer = new ElapsedTime();
    private boolean openingShot;
    private String firstShotResult = "Pending";
    private boolean feedingWindowStarted;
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
    private long pathTimeoutMs;
    private double pathProgress;
    private int pinpointFaultLoopTimeUs;
    private double pinpointFaultAtSeconds = Double.NaN;
    private double pinpointReadyAfterSeconds = Double.NaN;
    private boolean startPoseInitialized;
    private boolean running;
    private String status = "Waiting for PLAY";

    @Override
    public void init() {
        loader.init(hardwareMap);
        Constants.selectedTeam = Constants.colorRight;
        Constants.setTeleOpAutoAlliance(null);
        intake.init(hardwareMap);
        intakeInitialized = true;
        intake.stop();
        turret.init(hardwareMap);
        turretInitialized = true;
        turret.moveBlocker("close");
        // nectar.init(hardwareMap);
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
                double scale = Math.min(1.0, MAX_WHEEL_POWER / peak);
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
        turret.aimAtHive(START, true, telemetry);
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
        loader.position("drive");
        lastReadyPose = follower.pose();
        Constants.setTeleOpAutoAlliance(Constants.colorRight);
        route = buildRoute();
        segmentIndex = 0;
        running = true;
        openingShot = true;
        status = "Opening shot";
        follower.hold(START, true);
        shotTimer.reset();
    }

    private Segment[] buildRoute() {
        Pose wallPickup = DEGREES.of(9.8117, 6.5869, 180);
        Pose wallExit = DEGREES.of(59.8558, 16.1866, 90);
        Pose farSide = DEGREES.of(60.198, 112.6206, 90);
        Pose flowerAlignment = DEGREES.of(46.9227, 112.5444, 90);
        Pose flower = DEGREES.of(45.4428, 125.0324, 90);
        Pose reverseFromFlower = DEGREES.of(46.7315, 110.9508, 89.1402);
        Pose shootingApproach = reverseFromFlower.withHeading(Math.toRadians(90));
        Pose secondShootingPosition = DEGREES.of(64.7865, 110.7695, 270);
        Pose finalPosition = DEGREES.of(4.9078, 110.738, 270);
        return new Segment[] {
            line("Intake wall balls", START, wallPickup),
            line("Leave wall pickup", wallPickup, wallExit),
            line("Switch sides", wallExit, farSide),
            line("Align with flower", farSide, flowerAlignment),
            line("Intake Flower path", flowerAlignment, flower),
            new Segment("Reverse From Flower", Paths.line(flower, reverseFromFlower).reverseTangent()),
            line("Shooting position 2", shootingApproach, secondShootingPosition),
            line("Path 8", secondShootingPosition, finalPosition)
        };
    }

    private Segment line(String name, Pose from, Pose to) {
        return new Segment(name, Paths.line(from, to).linear(from, to));
    }

    private void startSegment() {
        Segment segment = route[segmentIndex];
        status = "Path " + (segmentIndex + 1) + "/" + route.length + ": " + segment.name;
        pathProgress = 0;
        follower.follow(segment.path);
        pathTimeoutMs = AutoDrive.timeoutMs(segment.path);
        pathTimer.reset();
    }

    @Override
    public void loop() {
        if (running) {
            updatePath();
            if (running && recoveryStartStatus == null) {
                if (openingShot) {
                    turret.aimAtHive(follower.pose(), true, telemetry);
                    turret.setFlywheelVelocity(Constants.FLYWHEEL_TARGET_TPS);
                    updateOpeningShot(turret.getFlywheelVelocity());
                } else if (segmentIndex == 0) {
                    intake.setPowerGradual(1.0);
                }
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
        follower.update();
        if (openingShot) {
            return;
        }

        pathProgress = follower.parametricCompletion();
        boolean pathComplete = !follower.following() && !follower.isBusy();
        boolean timedOut = !pathComplete && pathTimer.milliseconds() >= pathTimeoutMs;
        if (timedOut) {
            AutoDrive.stopTimedOutPath(follower, route[segmentIndex].path, pathTimeoutMs);
        }
        if (pathComplete || timedOut) {
            if (segmentIndex == 0) {
                intake.stop();
            }
            advanceSegment();
        }
    }

    private void updateOpeningShot(double flywheelVelocity) {
        if (!feedingWindowStarted && flywheelVelocity >= Constants.FLYWHEEL_MIN_FEED_TPS
                && shotTimer.seconds() < SHOT_READY_SECONDS) {
            feedingWindowStarted = true;
            shotTimer.reset();
        }
        double deadline = feedingWindowStarted ? OPENING_FEED_SECONDS : SHOT_READY_SECONDS;
        if (shotTimer.seconds() >= deadline) {
            if (!feedingWindowStarted) {
                firstShotResult = String.format(java.util.Locale.US,
                        "Skipped: flywheel %.0f / %.0f minimum",
                        flywheelVelocity, Constants.FLYWHEEL_MIN_FEED_TPS);
            }
            closeFeed();
            intake.stop();
            turret.setFlywheelVelocity(0);
            openingShot = false;
            startSegment();
            return;
        }
        if (feedingWindowStarted) {
            turret.moveBlocker("open");
            firstShotResult = "Feed commanded (blocker 0.17)";
            intake.setFeederPower(1);
            intake.setPowerGradual(1.0);
            telemetry.addData("Shot", "Feeding");
        } else {
            telemetry.addData("Shot", "Spin-up: %.0f / %.0f minimum",
                    flywheelVelocity, Constants.FLYWHEEL_MIN_FEED_TPS);
        }
    }

    private void closeFeed() {
        intake.setFeederPower(0);
        turret.moveBlocker("close");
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
            double targetHeading = openingShot ? START.heading() : segment.path.heading(pathProgress);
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
