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

    private static final class Segment {
        final String name;
        final Path path;
        final Pose[] turnTargets;

        Segment(String name, Path path, Pose... turnTargets) {
            this.name = name;
            this.path = path;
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
        intake.init(hardwareMap);
        intakeInitialized = true;
        intake.stop();
        turret.init(hardwareMap);
        turretInitialized = true;
        turret.moveBlocker("close");
        loader.init(hardwareMap);
        // Lower both sides slightly from TeleOp's fully raised position.
        loader.loaderLeft.setPosition(0.95);
        loader.loaderRight.setPosition(0.05);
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
        lastReadyPose = follower.pose();
        route = buildRoute();
        segmentIndex = 0;
        running = true;
        startSegment();
    }

    private Segment[] buildRoute() {
        Pose firstIntake = DEGREES.of(16.373, 11.3071, 180);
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
            line("First shoot", START, FIRST_WAYPOINT),
            line("Intake first balls", FIRST_INTAKE_HEADING, firstIntake),
            new Segment("CheckHive", Paths.line(firstIntake, hiveCheck)
                    .linear(firstIntake, hiveCheck, 0.75)),
            // Two quarter-turn targets keep the turn direction stable near 180 degrees of error.
            new Segment("Second shoot", Paths.line(hiveCheck, secondShoot).linear(hiveCheck, secondShoot),
                    secondShootHalfTurn, secondShootFacingHive),
            line("Path 5", secondShootFacingHive, pathFiveEnd),
            new Segment("Intake 3", Paths.curve(pathFiveEnd,
                    DEGREES.of(45.3284, 109.549, 0), thirdIntake)
                    .heading(Interpolator.piecewise()
                            .until(0.5, Interpolator.linear(pathFiveEnd, secondShootHalfTurn))
                            .until(1, Interpolator.linear(secondShootHalfTurn, thirdIntake)))),
            new Segment("Shoot 3", Paths.curve(thirdIntake,
                    DEGREES.of(31.0218, 102.7845, 0), thirdShoot)
                    .heading(Interpolator.piecewise()
                            .until(0.5, Interpolator.linear(thirdIntake, thirdShootHalfTurn))
                            .until(1, Interpolator.linear(thirdShootHalfTurn, thirdShoot)))),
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
        follower.follow(segment.path);
    }

    @Override
    public void loop() {
        if (running) {
            updatePath();
            if (running && recoveryStartStatus == null) {
                intake.setPowerGradual(1.0);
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
        Pose[] turnTargets = route[segmentIndex].turnTargets;
        if (turnTargetIndex < 0) {
            pathProgress = follower.parametricCompletion();
            if (!follower.atParametricEnd()) {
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
