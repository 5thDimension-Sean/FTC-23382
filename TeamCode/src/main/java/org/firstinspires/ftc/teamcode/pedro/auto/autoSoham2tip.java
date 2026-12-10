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
import org.firstinspires.ftc.teamcode.pedro.subsystem.loader;
import org.firstinspires.ftc.teamcode.pedro.subsystem.turret;

@Autonomous(name = "autoSoham2tip", group = "Test", preselectTeleOp = "23382 Teleop")
public class autoSoham2tip extends OpMode {
    private static final PoseFactory DEGREES = PoseFactory.degrees();
    private static final Pose START = DEGREES.of(33, 6.75, 180);
    private static final Pose FINAL_SHOT_POSE = DEGREES.of(61.0593, 129.4103, 270);
    private static final double INIT_TURRET_LEFT_TRIM_DEG = 5.0;
    private static final String HIVE_CHECK_SEGMENT = "goBackShootCheck";
    private static final String OTHER_SIDE_SEGMENT = "goToOtherSideShoot";
    private static final String FINAL_SHOOT_APPROACH_SEGMENT = "rotatetoshootpos";
    private static final String OTHER_SIDE_SHOT = "Other-side shot";
    private static final long GARDEN_PICKUP_WAIT_MS = 1000;
    private static final long CONFIRM_INTAKE_WAIT_MS = 500;
    private static final long SHOT_WINDOW_MS = 4000;
    private static final long SHOT_READY_TIMEOUT_MS = 2500;
    private static final long FINAL_TURN_TIMEOUT_MS = 3000;
    private static final double FEEDER_POWER = 0.78;
    private static final double OTHER_SIDE_FLYWHEEL_TARGET_TPS = 1475;
    private static final double FINAL_SHOT_FLYWHEEL_TARGET_TPS = 1450;
    private static final double FLOWER_LEFT_SHIFT_IN = 6.0;
    private static final double FLOWER_EXTRA_APPROACH_IN = 2.0;
    private static final double CONFIRM_INTAKE_EXTRA_APPROACH_IN = 0.5;
    private static final double CONFIRM_INTAKE_END_PROGRESS_TOLERANCE = 0.05;
    private static final double HEADING_TOLERANCE = Math.toRadians(8);
    private static final double FINAL_TURN_SETTLE_RATE = Math.toRadians(20);

    private final ElapsedTime segmentTimer = new ElapsedTime();
    private final turret turret = new turret();
    private final intake intake = new intake();
    private final loader matchLoader = new loader();
    private String shotName;
    private double shotHeading;
    private double shotTargetTps;
    private boolean shotReady;
    private boolean feeding;
    private boolean waitingForPickup;
    private boolean turningForFinalShot;
    private boolean keepIntakingAfterShot;
    private Follower follower;
    private Segment[] route;
    private int segmentIndex;
    private String stopReason;
    private String hiveCheckStatus;

    @Override
    public void init() {
        Constants.selectedTeam = Constants.colorRight;
        matchLoader.init(hardwareMap);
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
        updateTurretTracking(START, INIT_TURRET_LEFT_TRIM_DEG);
        telemetry.update();
    }

    @Override
    public void start() {
        Constants.setTeleOpAutoAlliance(Constants.colorRight);
        matchLoader.position("drive");
        startShot("Preload", START.heading(), Constants.flywheelTargetTps(START));
    }

    @Override
    public void loop() {
        follower.update();
        Pose pose = follower.pose();
        boolean targetHiveUpright = updateTurretTracking(pose, 0);
        if (shotName != null) {
            updateShot(pose);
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
        if (shotName != null) {
            stopShot();
        }
        intake.stop();
        turret.stopTracking();
    }

    private void startShot(String name, double heading, double targetTps) {
        shotName = name;
        shotHeading = heading;
        shotTargetTps = targetTps;
        shotReady = false;
        segmentTimer.reset();
        RobotLog.ii("Soham2tip", "Starting %s at %s, flywheel target %.0f", name, follower.pose(), targetTps);
    }

    private void updateShot(Pose pose) {
        double elapsedMs = segmentTimer.milliseconds();
        if (elapsedMs >= SHOT_WINDOW_MS) {
            RobotLog.ii("Soham2tip", "%s window ended, ready=%s", shotName, shotReady);
            if (OTHER_SIDE_SHOT.equals(shotName)) {
                keepIntakingAfterShot = true;
            }
            stopShot();
            if (keepIntakingAfterShot) {
                intake.setPowerGradual(1);
            } else {
                intake.stop();
            }
            startSegment();
            return;
        }

        turret.setFlywheelVelocity(shotTargetTps);
        double flywheelVelocity = turret.getFlywheelVelocity();
        double headingError = Math.IEEEremainder(shotHeading - pose.heading(), 2 * Math.PI);
        boolean atShotHeading = Math.abs(headingError) <= HEADING_TOLERANCE;
        if (elapsedMs <= SHOT_READY_TIMEOUT_MS && atShotHeading
                && flywheelVelocity >= Constants.FLYWHEEL_MIN_FEED_TPS) {
            shotReady = true;
        }

        boolean shouldFeed = shotReady && atShotHeading;
        if (shouldFeed != feeding) {
            turret.moveBlocker(shouldFeed ? "open" : "close");
            intake.setFeederPower(shouldFeed ? FEEDER_POWER : 0);
            feeding = shouldFeed;
        }
        intake.setPowerGradual(feeding || keepIntakingAfterShot ? 1 : 0);
        telemetry.addData(shotName, feeding ? "Feeding" : "Waiting for shot readiness");
        telemetry.addData("Flywheel (ticks/s)", "%.0f", flywheelVelocity);
    }

    private void stopShot() {
        turret.moveBlocker("close");
        intake.setFeederPower(0);
        turret.setFlywheelVelocity(0);
        feeding = false;
        shotName = null;
    }

    private boolean updateTurretTracking(Pose pose, double trimDegrees) {
        boolean audienceSide = pose.y() <= Constants.FIELD_CENTER_IN;
        turret.aimAtHive(pose, audienceSide, trimDegrees, telemetry);
        telemetry.addData("Hive target", audienceSide ? "Red audience" : "Red scoring table");
        return turret.trackHive(pose, telemetry, audienceSide);
    }

    private void startSegment() {
        Segment segment = route[segmentIndex];
        RobotLog.ii("Soham2tip", "Starting %s at %s", segment.name, follower.pose());
        if (FINAL_SHOOT_APPROACH_SEGMENT.equals(segment.name)) {
            matchLoader.position("drive");
        }
        follower.follow(segment.path);
        segmentTimer.reset();
    }

    private void updateSegment(Segment segment, boolean targetHiveUpright) {
        if (turningForFinalShot) {
            updateFinalTurn(segment);
        } else if (waitingForPickup) {
            telemetry.addData("Pickup", "Holding with intake on");
            if (segmentTimer.milliseconds() >= segment.pickupWaitMs) {
                waitingForPickup = false;
                if (!keepIntakingAfterShot) {
                    intake.stop();
                }
                finishSegment(segment);
            } else {
                intake.setPowerGradual(1);
            }
        } else if (!follower.isBusy()) {
            if (segment.pickupWaitMs > 0) {
                waitingForPickup = true;
                segmentTimer.reset();
                RobotLog.ii("Soham2tip", "Holding at %s for %d ms with intake on", segment.name, segment.pickupWaitMs);
                return;
            }
            if (FINAL_SHOOT_APPROACH_SEGMENT.equals(segment.name)) {
                turningForFinalShot = true;
                follower.hold(FINAL_SHOT_POSE);
                segmentTimer.reset();
                RobotLog.ii("Soham2tip", "Starting final turn at %s", follower.pose());
                return;
            }
            if (HIVE_CHECK_SEGMENT.equals(segment.name)) {
                recordAudienceHiveCheck(targetHiveUpright);
            }
            finishSegment(segment);
        } else if (segmentTimer.milliseconds() >= segment.timeoutMs) {
            intake.stop();
            stopReason = "Drive timed out";
            AutoDrive.stopTimedOutPath(follower, segment.path, segment.timeoutMs);
        } else if (segment.pickupWaitMs > 0 || keepIntakingAfterShot) {
            intake.setPowerGradual(1);
        }
    }

    private void updateFinalTurn(Segment segment) {
        Pose pose = follower.pose();
        double turnError = Math.IEEEremainder(FINAL_SHOT_POSE.heading() - pose.heading(), 2 * Math.PI);
        telemetry.addData("Final turn remaining (deg)", "%.1f", Math.toDegrees(turnError));
        intake.setPowerGradual(1);
        if (Math.abs(turnError) <= HEADING_TOLERANCE
                && Math.abs(follower.velocity().omega) <= FINAL_TURN_SETTLE_RATE) {
            turningForFinalShot = false;
            finishSegment(segment);
        } else if (segmentTimer.milliseconds() >= FINAL_TURN_TIMEOUT_MS) {
            stopReason = "Final turn timed out";
            RobotLog.ww("Soham2tip", "%s at %s with %.1f deg remaining",
                    stopReason, pose, Math.toDegrees(turnError));
            follower.stop();
            follower.drivetrain.stop(true);
            intake.stop();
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

    private void finishSegment(Segment segment) {
        segmentIndex++;
        if (OTHER_SIDE_SEGMENT.equals(segment.name)) {
            matchLoader.position("down");
            startShot(OTHER_SIDE_SHOT, segment.path.endPose().heading(), OTHER_SIDE_FLYWHEEL_TARGET_TPS);
        } else if (FINAL_SHOOT_APPROACH_SEGMENT.equals(segment.name)) {
            startShot("Final shot", FINAL_SHOT_POSE.heading(), FINAL_SHOT_FLYWHEEL_TARGET_TPS);
        } else if (segmentIndex < route.length) {
            startSegment();
        } else {
            intake.stop();
        }
    }

    private static Segment[] buildRoute() {
        Pose garden = DEGREES.of(9, 6.75, 180);
        Pose otherSide = DEGREES.of(47.0583, 123.2779, 90);
        // At 90 degrees, robot-left is toward smaller field X.
        Pose flowerApproach = new Pose(otherSide.x() - FLOWER_LEFT_SHIFT_IN, otherSide.y(), otherSide.heading());
        Pose flower = DEGREES.of(46.8989 - FLOWER_LEFT_SHIFT_IN, 130.3053 + FLOWER_EXTRA_APPROACH_IN, 91.2994);
        Pose backup = DEGREES.of(47.0332 - FLOWER_LEFT_SHIFT_IN, 122.4834, 90.9839);
        Pose confirmIntakeStart = DEGREES.of(47.0332 - FLOWER_LEFT_SHIFT_IN, 122.4834, 90);
        Pose confirmIntake = DEGREES.of(46.2678 - FLOWER_LEFT_SHIFT_IN,
                129.5692 + FLOWER_EXTRA_APPROACH_IN + CONFIRM_INTAKE_EXTRA_APPROACH_IN, 90);
        Pose park = DEGREES.of(10.7219, 116.3416, 270);

        return new Segment[] {
                new Segment("goToGarden", Paths.line(START, garden).linear(START, garden), GARDEN_PICKUP_WAIT_MS),
                new Segment(HIVE_CHECK_SEGMENT, Paths.line(garden, START).reverseTangent()),
                new Segment(OTHER_SIDE_SEGMENT, Paths.curve(START, new Pose(8, 105), otherSide)
                        .linear(START, otherSide)),
                new Segment("alignToFlower", Paths.line(otherSide, flowerApproach).constant(otherSide)),
                new Segment("getFlowerShoot", Paths.line(flowerApproach, flower).tangent()),
                new Segment("backup", Paths.line(flower, backup).reverseTangent()),
                new Segment("confirmintake", Paths.line(confirmIntakeStart, confirmIntake)
                        .linear(confirmIntakeStart, confirmIntake)
                        .with(Constants.foresightConfig.parametricTConstraint.at(CONFIRM_INTAKE_END_PROGRESS_TOLERANCE)),
                        CONFIRM_INTAKE_WAIT_MS),
                new Segment(FINAL_SHOOT_APPROACH_SEGMENT, Paths.line(confirmIntake, FINAL_SHOT_POSE)
                        .constant(confirmIntake)),
                new Segment("park", Paths.curve(FINAL_SHOT_POSE, new Pose(46.8906, 106.9645), park)
                        .linear(FINAL_SHOT_POSE, park))
        };
    }

    private static final class Segment {
        private final String name;
        private final Path path;
        private final long timeoutMs;
        private final long pickupWaitMs;

        private Segment(String name, Path path) {
            this(name, path, 0);
        }

        private Segment(String name, Path path, long pickupWaitMs) {
            this.name = name;
            this.path = path;
            this.timeoutMs = AutoDrive.timeoutMs(path);
            this.pickupWaitMs = pickupWaitMs;
        }
    }
}
