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

@Autonomous(name = "Auto Solo", group = "Auto")
public class AutoSolo extends OpMode {
    private static final PoseFactory DEGREES = PoseFactory.degrees();
    // RedAutoSolo.pp.json from Pedro Pathing Visualizer.
    private static final Pose START = DEGREES.of(57.064, 8.5174, 90);
    private static final Pose FIRST_WAYPOINT = DEGREES.of(57.3015, 11.0, 90);
    private static final double MAX_WHEEL_POWER = 1.0;
    private static final double PATH_TIMEOUT_SECONDS = 12.0;
    private static final Pose FIRST_INTAKE_HEADING =
            DEGREES.of(FIRST_WAYPOINT.x(), FIRST_WAYPOINT.y(), 180);
    private static final double POSITION_TOLERANCE_IN = 0.75;
    private static final double HEADING_TOLERANCE_DEG = 5;
    private static final double READ_RECOVERY_SECONDS = 0.25;
    private static final int RECOVERY_READY_READS = 3;
    private static final double RECOVERY_POSITION_TOLERANCE_IN = 4;
    private static final double RECOVERY_HEADING_TOLERANCE_DEG = 20;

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

    private final ElapsedTime pathTime = new ElapsedTime();
    private final ElapsedTime recoveryTime = new ElapsedTime();
    private GoBildaPinpointDriver pinpoint;
    private SampledPinpointLocalizer localizer;
    private Mecanum drivetrain;
    private Follower follower;
    private Pose lastReadyPose;
    private boolean recoveringRead;
    private boolean recoveredRead;
    private int consecutiveReadyReads;
    private Segment[] route;
    private int segmentIndex;
    private boolean startPoseInitialized;
    private boolean running;
    private String status = "Waiting for PLAY";

    @Override
    public void init() {
        Constants.selectedTeam = Constants.colorRight;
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
        Pose pose = follower.pose();
        if (!startPoseInitialized
                || !nearPose(pose, START, POSITION_TOLERANCE_IN, HEADING_TOLERANCE_DEG)) {
            status = "Drive disabled: Pinpoint pose differs from INIT start pose";
            return;
        }
        lastReadyPose = pose;
        route = buildRoute();
        segmentIndex = 0;
        running = true;
        startSegment();
    }

    private Segment[] buildRoute() {
        Pose firstIntake = DEGREES.of(16.373, 11.3071, 180);
        Pose hiveCheck = DEGREES.of(57.6598, 12.0277, 90);
        Pose secondShoot = DEGREES.of(57.1713, 117.3318, 270);
        Pose secondShootTurnStart = DEGREES.of(57.1713, 117.3318, 90);
        Pose thirdIntake = DEGREES.of(46.8924, 127.8338, 90);
        Pose thirdShootTurnStart = DEGREES.of(47.1236, 111.1948, 90);
        Pose thirdShoot = DEGREES.of(47.1236, 111.1948, 270);
        Pose park = DEGREES.of(7.2593, 111.2394, 0);

        return new Segment[] {
            line("First shoot", START, FIRST_WAYPOINT),
            line("Intake first balls", FIRST_INTAKE_HEADING, firstIntake),
            line("CheckHive", firstIntake, hiveCheck),
            new Segment("Second shoot", Paths.line(hiveCheck, secondShoot)
                    .heading(Interpolator.piecewise()
                            .until(0.8896, Interpolator.linear(secondShootTurnStart, secondShootTurnStart))
                            .until(1, Interpolator.linear(secondShootTurnStart, secondShoot)))),
            new Segment("Intake 3", Paths.curve(secondShootTurnStart,
                    DEGREES.of(45.3284, 109.549, 0), thirdIntake)
                    .linear(secondShootTurnStart, thirdIntake)),
            new Segment("Shoot 3", Paths.line(thirdIntake, thirdShoot)
                    .heading(Interpolator.piecewise()
                            .until(0.8566, Interpolator.linear(thirdShootTurnStart, thirdShootTurnStart))
                            .until(1, Interpolator.linear(thirdShootTurnStart, thirdShoot)))),
            line("Park", thirdShoot, park)
        };
    }

    private Segment line(String name, Pose from, Pose to) {
        return new Segment(name, Paths.line(from, to).linear(from, to));
    }

    private void startSegment() {
        Segment segment = route[segmentIndex];
        status = "Path " + (segmentIndex + 1) + "/" + route.length + ": " + segment.name;
        follower.follow(segment.path);
        pathTime.reset();
    }

    @Override
    public void loop() {
        if (running) {
            updatePath();
        } else {
            localizer.sample();
        }
        showTelemetry();
    }

    private void updatePath() {
        if (pathTime.seconds() >= PATH_TIMEOUT_SECONDS) {
            finish("Timed out on " + status);
            return;
        }

        localizer.sample();
        GoBildaPinpointDriver.DeviceStatus deviceStatus = pinpoint.getDeviceStatus();
        if (deviceStatus == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ
                && !recoveringRead && !recoveredRead) {
            drivetrain.stop(true);
            recoveringRead = true;
            recoveryTime.reset();
        }

        boolean ready = deviceStatus == GoBildaPinpointDriver.DeviceStatus.READY;
        if (!ready && !(recoveringRead
                && deviceStatus == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ)) {
            finish("Pinpoint " + deviceStatus + " on " + status);
            return;
        }

        Pose pose = follower.pose();
        if (ready && !finitePose(pose)) {
            finish("Non-finite Pinpoint pose on " + status);
            return;
        }
        if (recoveringRead && !recoverRead(ready, pose)) {
            return;
        }

        lastReadyPose = pose;
        follower.update();
        if (follower.atParametricEnd()) {
            segmentIndex++;
            if (segmentIndex == route.length) {
                finish("All seven paths completed");
            } else {
                startSegment();
            }
        }
    }

    private boolean recoverRead(boolean ready, Pose pose) {
        if (recoveryTime.seconds() >= READ_RECOVERY_SECONDS) {
            finish("Pinpoint did not recover from FAULT_BAD_READ on " + status);
            return false;
        }

        consecutiveReadyReads = ready ? consecutiveReadyReads + 1 : 0;
        if (consecutiveReadyReads < RECOVERY_READY_READS) {
            return false;
        }
        if (!nearPose(pose, lastReadyPose, RECOVERY_POSITION_TOLERANCE_IN,
                RECOVERY_HEADING_TOLERANCE_DEG)) {
            finish("Pinpoint pose jumped after FAULT_BAD_READ on " + status);
            return false;
        }

        recoveringRead = false;
        recoveredRead = true;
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

    private void finish(String message) {
        stop();
        status = message;
    }

    private void showTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("Auto Solo", status);
        telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
        if (recoveringRead) {
            telemetry.addData("Pinpoint recovery", "%d/%d ready readings",
                    consecutiveReadyReads, RECOVERY_READY_READS);
        } else if (recoveredRead) {
            telemetry.addData("Pinpoint recovery", "Recovered one bad read");
        }
        telemetry.addData("Pose (in, deg)", "%.2f, %.2f, %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        if (running) {
            telemetry.addData("Path progress", "%.2f", follower.parametricCompletion());
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        running = false;
        recoveringRead = false;
        if (follower != null) {
            follower.stop();
        }
        if (drivetrain != null) {
            drivetrain.stop(true);
        }
    }
}
