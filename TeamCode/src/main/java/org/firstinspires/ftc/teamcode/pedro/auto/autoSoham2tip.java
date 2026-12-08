package org.firstinspires.ftc.teamcode.pedro.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.subsystem.intake;
import org.firstinspires.ftc.teamcode.pedro.subsystem.turret;

@Autonomous(name = "autoSoham2tip", group = "Test", preselectTeleOp = "23382 Teleop")
public class autoSoham2tip extends OpMode {
    private static final PoseFactory DEGREES = PoseFactory.degrees();
    private static final Pose START = DEGREES.of(33, 6.75, 180);
    private static final String GARDEN_SEGMENT = "goToGarden";
    private static final String HIVE_CHECK_SEGMENT = "goBackShootCheck";
    private static final long PRELOAD_WINDOW_MS = 3000;
    private static final long PRELOAD_READY_TIMEOUT_MS = 2500;
    private static final double TURN_SPEED_IN_PER_SEC = 9.0;
    private static final long TURN_IN_PLACE_TIMEOUT_MS = 3000;
    private static final double HEADING_TOLERANCE = Math.toRadians(8);
    private static final double TURN_SETTLE_RATE = Math.toRadians(20);

    private final ElapsedTime segmentTimer = new ElapsedTime();
    private final turret turret = new turret();
    private final intake intake = new intake();
    private boolean preloadActive;
    private boolean preloadReady;
    private boolean feeding;
    private Follower follower;
    private Segment[] route;
    private int segmentIndex;
    private boolean turningInPlace;
    private Path activePath;
    private long activePathTimeoutMs;
    private String stopReason;
    private String hiveCheckStatus;

    @Override
    public void init() {
        Constants.selectedTeam = Constants.colorRight;
        intake.init(hardwareMap);
        intake.stop();
        turret.init(hardwareMap);
        turret.moveBlocker("close");
        follower = Constants.create(hardwareMap);
        follower.setPose(START);
        follower.holdEnd.set(true);
        follower.update();
        route = buildRoute();
        telemetry.addData("Start (in, deg)", "%.2f, %.2f, %.0f",
                START.x(), START.y(), Math.toDegrees(START.heading()));
        telemetry.update();
    }

    @Override
    public void init_loop() {
        follower.localizer.update();
        updateTurretTracking(START);
        telemetry.update();
    }

    @Override
    public void start() {
        Constants.setTeleOpAutoAlliance(Constants.colorRight);
        preloadActive = true;
        segmentTimer.reset();
    }

    @Override
    public void loop() {
        follower.update();
        Pose pose = follower.pose();
        boolean targetHiveUpright = updateTurretTracking(pose);
        if (preloadActive) {
            updatePreload(pose);
        } else if (stopReason != null) {
            telemetry.addData("Route stopped at", route[segmentIndex].name);
            telemetry.addData("Reason", stopReason);
        } else if (segmentIndex == route.length) {
            telemetry.addLine("Route complete");
        } else {
            Segment segment = route[segmentIndex];
            telemetry.addData("Segment", "%d/%d %s", segmentIndex + 1, route.length, segment.name);
            updateSegment(segment, targetHiveUpright);
        }
        if (hiveCheckStatus != null) {
            telemetry.addData("Audience Hive at return", hiveCheckStatus);
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop(true);
        }
        if (preloadActive) {
            stopPreload();
        } else {
            intake.stop();
        }
        turret.stopTracking();
    }

    private void updatePreload(Pose pose) {
        double elapsedMs = segmentTimer.milliseconds();
        if (elapsedMs >= PRELOAD_WINDOW_MS) {
            RobotLog.ii("Soham2tip", "Preload window ended, ready=%s", preloadReady);
            stopPreload();
            startSegment();
            return;
        }

        turret.setFlywheelVelocity(Constants.flywheelTargetTps(pose));
        double flywheelVelocity = turret.getFlywheelVelocity();
        // Red Corner qualifies its preload using the start heading and minimum flywheel speed.
        boolean atStartHeading = Math.abs(headingError(START, pose)) <= HEADING_TOLERANCE;
        if (elapsedMs <= PRELOAD_READY_TIMEOUT_MS && atStartHeading
                && flywheelVelocity >= Constants.FLYWHEEL_MIN_FEED_TPS) {
            preloadReady = true;
        }

        boolean shouldFeed = preloadReady && atStartHeading;
        if (shouldFeed != feeding) {
            turret.moveBlocker(shouldFeed ? "open" : "close");
            intake.setFeederPower(shouldFeed ? 1 : 0);
            feeding = shouldFeed;
        }
        intake.setPowerGradual(feeding ? 1 : 0);
        telemetry.addData("Preload", feeding ? "Feeding" : "Waiting for shot readiness");
        telemetry.addData("Flywheel (ticks/s)", "%.0f", flywheelVelocity);
    }

    private void stopPreload() {
        turret.moveBlocker("close");
        intake.stop();
        turret.setFlywheelVelocity(0);
        feeding = false;
        preloadActive = false;
    }

    private boolean updateTurretTracking(Pose pose) {
        boolean audienceSide = pose.y() <= Constants.FIELD_CENTER_IN;
        turret.aimAtHive(pose, audienceSide, telemetry);
        telemetry.addData("Hive target", audienceSide ? "Red audience" : "Red scoring table");
        return turret.trackHive(pose, telemetry, audienceSide);
    }

    private void startSegment() {
        Segment segment = route[segmentIndex];
        turningInPlace = segment.turnBeforeDriving;
        RobotLog.ii("Soham2tip", "Starting %s at %s", segment.name, follower.pose());
        if (turningInPlace) {
            follower.hold(follower.pose().withHeading(segment.path.endPose().heading()));
            segmentTimer.reset();
        } else {
            followPath(segment.path, 0);
        }
    }

    private void followPath(Path path, long extraTravelMs) {
        activePath = path;
        activePathTimeoutMs = AutoDrive.timeoutMs(path) + extraTravelMs;
        follower.follow(path);
        segmentTimer.reset();
    }

    private void updateSegment(Segment segment, boolean targetHiveUpright) {
        if (turningInPlace) {
            updateTurnBeforeDrive(segment);
        } else if (!follower.isBusy()) {
            if (GARDEN_SEGMENT.equals(segment.name)) {
                intake.stop();
            }
            if (HIVE_CHECK_SEGMENT.equals(segment.name)) {
                recordAudienceHiveCheck(targetHiveUpright);
            }
            advanceSegment();
        } else if (segmentTimer.milliseconds() >= activePathTimeoutMs) {
            intake.stop();
            stopReason = "Drive timed out";
            AutoDrive.stopTimedOutPath(follower, activePath, activePathTimeoutMs);
        } else if (GARDEN_SEGMENT.equals(segment.name)) {
            intake.setPowerGradual(1);
        }
    }

    private void recordAudienceHiveCheck(boolean targetHiveUpright) {
        if (targetHiveUpright && follower.pose().y() <= Constants.FIELD_CENTER_IN) {
            hiveCheckStatus = "Upright";
        } else if (turret.isHiveCellTipped(true)) {
            hiveCheckStatus = "Tipped";
        } else {
            hiveCheckStatus = "Unconfirmed";
        }
        RobotLog.ii("Soham2tip", "Audience Hive at %s: %s", HIVE_CHECK_SEGMENT, hiveCheckStatus);
    }

    private void updateTurnBeforeDrive(Segment segment) {
        Pose target = segment.path.endPose();
        Pose pose = follower.pose();
        double turnError = headingError(target, pose);
        telemetry.addData("Turn in place (deg)", "%.0f target, %.1f remaining",
                Math.toDegrees(target.heading()), Math.toDegrees(turnError));
        if (Math.abs(turnError) <= HEADING_TOLERANCE
                && Math.abs(follower.velocity().omega) <= TURN_SETTLE_RATE) {
            turningInPlace = false;
            double distance = Math.hypot(target.x() - pose.x(), target.y() - pose.y());
            if (distance <= 0.1) {
                advanceSegment();
                return;
            }
            Path approachPath = Paths.line(pose, target).constant(target)
                    .with(Constants.foresightConfig.maxVelocityConstraint.at(TURN_SPEED_IN_PER_SEC));
            long travelMs = (long) Math.ceil(1000 * distance / TURN_SPEED_IN_PER_SEC);
            RobotLog.ii("Soham2tip", "Finished turn for %s at %s, driving to %s", segment.name, pose, target);
            followPath(approachPath, travelMs);
        } else if (segmentTimer.milliseconds() >= TURN_IN_PLACE_TIMEOUT_MS) {
            stopReason = "Turn in place timed out";
            RobotLog.ww("Soham2tip", "%s: %s at %s with %.1f deg remaining",
                    segment.name, stopReason, pose, Math.toDegrees(turnError));
            follower.stop();
            follower.drivetrain.stop(true);
        }
    }

    private static double headingError(Pose target, Pose actual) {
        return Math.IEEEremainder(target.heading() - actual.heading(), 2 * Math.PI);
    }

    private void advanceSegment() {
        segmentIndex++;
        if (segmentIndex < route.length) {
            startSegment();
        }
    }

    private static Segment[] buildRoute() {
        Pose garden = DEGREES.of(10, 6.75, 180);
        Pose otherSide = DEGREES.of(46.5, 119, 90);
        Pose firstShot = DEGREES.of(57.1869, 119.1967, 270);
        Pose intakeApproach = DEGREES.of(46.6878, 119.1014, 90);
        Pose flower = DEGREES.of(46.8989, 130.3053, 88.9205);
        Pose backup = DEGREES.of(47.0332, 122.4834, 90.9839);
        Pose confirmIntakeStart = DEGREES.of(47.0332, 122.4834, 90);
        Pose confirmIntake = DEGREES.of(46.2678, 129.5692, 90);
        Pose finalShot = DEGREES.of(61.0593, 129.4103, 270);
        Pose park = DEGREES.of(10.7219, 116.3416, 0);

        return new Segment[] {
                new Segment(GARDEN_SEGMENT, Paths.line(START, garden).linear(START, garden)),
                new Segment(HIVE_CHECK_SEGMENT, Paths.line(garden, START).reverseTangent()),
                new Segment("goToOtherSideShoot", Paths.curve(START, new Pose(8, 105), otherSide)
                        .linear(START, otherSide)),
                new Segment("rotatetoshoot", Paths.line(otherSide, firstShot).constant(firstShot), true),
                new Segment("rotatetointake", Paths.line(firstShot, intakeApproach).constant(intakeApproach), true),
                new Segment("getFlowerShoot", Paths.line(intakeApproach, flower).tangent()),
                new Segment("backup", Paths.line(flower, backup).reverseTangent()),
                new Segment("confirmintake", Paths.line(confirmIntakeStart, confirmIntake)
                        .linear(confirmIntakeStart, confirmIntake)),
                new Segment("rotatetoshootpos", slowTurn(confirmIntake, finalShot)),
                new Segment("park", Paths.curve(finalShot, new Pose(46.8906, 106.9645), park).linear(finalShot, park))
        };
    }

    private static Path slowTurn(Pose start, Pose end) {
        return Paths.line(start, end).linear(start, end)
                .with(Constants.foresightConfig.maxVelocityConstraint.at(TURN_SPEED_IN_PER_SEC));
    }

    private static final class Segment {
        private final String name;
        private final Path path;
        private final boolean turnBeforeDriving;

        private Segment(String name, Path path) {
            this(name, path, false);
        }

        private Segment(String name, Path path, boolean turnBeforeDriving) {
            this.name = name;
            this.path = path;
            this.turnBeforeDriving = turnBeforeDriving;
        }
    }
}
