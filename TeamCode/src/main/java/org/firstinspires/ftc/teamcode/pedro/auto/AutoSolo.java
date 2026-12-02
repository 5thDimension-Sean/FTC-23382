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
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Auto Solo", group = "Auto")
public class AutoSolo extends OpMode {
    private static final PoseFactory DEGREES = PoseFactory.degrees();
    // RedAutoSolo.pp.json from Pedro Pathing Visualizer.
    private static final Pose START = DEGREES.of(57.064, 8.5174, 90);
    private static final Pose FIRST_WAYPOINT = DEGREES.of(57.3015, 11.0, 90);
    private static final double MAX_WHEEL_POWER = 0.20;
    private static final double PATH_TIMEOUT_SECONDS = 12.0;
    private static final Pose FIRST_INTAKE_HEADING =
            DEGREES.of(FIRST_WAYPOINT.x(), FIRST_WAYPOINT.y(), 180);
    private static final double POSITION_TOLERANCE_IN = 0.75;
    private static final double HEADING_TOLERANCE_DEG = 5;

    private static final class Segment {
        final String name;
        final Path path;
        final Pose endpoint;

        Segment(String name, Path path, Pose endpoint) {
            this.name = name;
            this.path = path;
            this.endpoint = endpoint;
        }
    }

    private final ElapsedTime pathTime = new ElapsedTime();
    private GoBildaPinpointDriver pinpoint;
    private Follower follower;
    private Segment[] route;
    private int segmentIndex;
    private boolean running;
    private String status = "Waiting for PLAY";

    @Override
    public void init() {
        Constants.selectedTeam = Constants.colorRight;
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        Mecanum drivetrain = new Mecanum(hardwareMap, Constants.drivetrainConfig) {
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
        follower = new Follower(new PinpointLocalizer(hardwareMap, Constants.localizerConfig),
                drivetrain, new Foresight(Constants.foresightConfig));
        follower.stop();
        if (pinpointReady()) {
            follower.setPose(START);
        }
    }

    @Override
    public void init_loop() {
        follower.localizer.update();
        showTelemetry();
    }

    @Override
    public void start() {
        follower.localizer.update();
        if (!pinpointReady()) {
            status = "Drive disabled: Pinpoint is not ready";
            return;
        }
        follower.setPose(START);
        follower.localizer.update();
        if (!pinpointReady() || !nearPose(follower.pose(), START)) {
            status = "Drive disabled: Pinpoint did not accept the start pose";
            return;
        }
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
                            .until(1, Interpolator.linear(secondShootTurnStart, secondShoot))), secondShoot),
            new Segment("Intake 3", Paths.curve(secondShootTurnStart,
                    DEGREES.of(45.3284, 109.549, 0), thirdIntake)
                    .linear(secondShootTurnStart, thirdIntake), thirdIntake),
            new Segment("Shoot 3", Paths.line(thirdIntake, thirdShoot)
                    .heading(Interpolator.piecewise()
                            .until(0.8566, Interpolator.linear(thirdShootTurnStart, thirdShootTurnStart))
                            .until(1, Interpolator.linear(thirdShootTurnStart, thirdShoot))), thirdShoot),
            line("Park", thirdShoot, park)
        };
    }

    private Segment line(String name, Pose from, Pose to) {
        return new Segment(name, Paths.line(from, to).linear(from, to), to);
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
            if (pathTime.seconds() >= PATH_TIMEOUT_SECONDS) {
                finish("Timed out on " + status);
            } else if (!pinpointReady()) {
                finish("Pinpoint " + pinpoint.getDeviceStatus() + " on " + status);
            } else {
                follower.update();
                Pose pose = follower.pose();
                if (!pinpointReady()) {
                    finish("Pinpoint " + pinpoint.getDeviceStatus() + " on " + status);
                } else if (!finitePose(pose)) {
                    finish("Non-finite Pinpoint pose on " + status);
                } else if (nearPose(pose, route[segmentIndex].endpoint)) {
                    segmentIndex++;
                    if (segmentIndex == route.length) {
                        finish("All seven paths completed");
                    } else {
                        startSegment();
                    }
                }
            }
        } else {
            follower.localizer.update();
        }
        showTelemetry();
    }

    private boolean pinpointReady() {
        return pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    private boolean finitePose(Pose pose) {
        return Double.isFinite(pose.x()) && Double.isFinite(pose.y())
                && Double.isFinite(pose.heading());
    }

    private boolean nearPose(Pose actual, Pose target) {
        double headingError = AngleUnit.normalizeRadians(actual.heading() - target.heading());
        return Math.hypot(actual.x() - target.x(), actual.y() - target.y()) <= POSITION_TOLERANCE_IN
                && Math.abs(Math.toDegrees(headingError)) <= HEADING_TOLERANCE_DEG;
    }

    private void finish(String message) {
        stop();
        status = message;
    }

    private void showTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("Auto Solo", status);
        telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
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
        if (follower != null) {
            follower.stop();
            ((Mecanum) follower.drivetrain).stop(true);
        }
    }
}
