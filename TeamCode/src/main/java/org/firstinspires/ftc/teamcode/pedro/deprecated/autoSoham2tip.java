package org.firstinspires.ftc.teamcode.pedro.deprecated;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.subsystem.intake;
import org.firstinspires.ftc.teamcode.pedro.subsystem.loader;
import org.firstinspires.ftc.teamcode.pedro.subsystem.turret;

@Disabled
@Autonomous(name = "autoSoham2tip", group = "Test", preselectTeleOp = "23382 Teleop")
public class autoSoham2tip extends OpMode {
    private final AutoField field;
    private final Pose startPose, finalTurnPose;
    private final boolean startAudience;

    public autoSoham2tip() {
        this(AutoField.RED);
    }

    protected autoSoham2tip(AutoField field) {
        this.field = field;
        startPose = field.pose(33, 6.75, 180);
        finalTurnPose = field.pose(61.0593, 129.4103, 270);
        startAudience = startPose.y() <= Constants.FIELD_CENTER_IN;
    }

    private static final double INIT_TURRET_LEFT_TRIM_DEG = 5.0;
    private static final String HIVE_CHECK_SEGMENT = "goBackShootCheck";
    private static final String OTHER_SIDE_SEGMENT = "goToOtherSideShoot";
    private static final String FINAL_TURN_APPROACH_SEGMENT = "rotatetoshootpos";
    private static final long GARDEN_PICKUP_WAIT_MS = 1000;
    private static final long CONFIRM_INTAKE_WAIT_MS = 500;
    private static final long FINAL_TURN_TIMEOUT_MS = 3000;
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
    private boolean waitingForPickup;
    private boolean turningBeforePark;
    private boolean intakingAfterCrossing;
    private Follower follower;
    private Segment[] route;
    private int segmentIndex;
    private String stopReason;
    private String hiveCheckStatus;

    @Override
    public void init() {
        Constants.selectedTeam = field.alliance;
        matchLoader.init(hardwareMap);
        intake.init(hardwareMap);
        intake.stop();
        turret.initTracking(hardwareMap);
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.holdEnd.set(true);
        follower.update();
        route = buildRoute();
        telemetry.addData("Start (in, deg)", "%.2f, %.2f, %.0f",
                startPose.x(), startPose.y(), Math.toDegrees(startPose.heading()));
        telemetry.update();
    }

    @Override
    public void init_loop() {
        follower.localizer.update();
        updateTurretTracking(startPose, INIT_TURRET_LEFT_TRIM_DEG);
        telemetry.update();
    }

    @Override
    public void start() {
        Constants.setTeleOpAutoAlliance(field.alliance);
        matchLoader.position("drive");
        startSegment();
    }

    @Override
    public void loop() {
        follower.update();
        Pose pose = follower.pose();
        boolean targetHiveUpright = updateTurretTracking(pose, 0);
        if (stopReason != null) {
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
            telemetry.addData("Starting Hive at return", hiveCheckStatus);
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop(true);
        }
        intake.stop();
        turret.stopTracking();
    }

    private boolean updateTurretTracking(Pose pose, double trimDegrees) {
        boolean audienceSide = pose.y() <= Constants.FIELD_CENTER_IN;
        turret.aimAtHive(pose, audienceSide, trimDegrees, telemetry);
        telemetry.addData("Hive target", field.alliance + (audienceSide ? " audience" : " scoring table"));
        return turret.trackHive(pose, telemetry, audienceSide);
    }

    private void startSegment() {
        Segment segment = route[segmentIndex];
        RobotLog.ii("Soham2tip", "Starting %s at %s", segment.name, follower.pose());
        if (FINAL_TURN_APPROACH_SEGMENT.equals(segment.name)) {
            matchLoader.position("drive");
        }
        follower.follow(segment.path);
        segmentTimer.reset();
    }

    private void updateSegment(Segment segment, boolean targetHiveUpright) {
        if (turningBeforePark) {
            updateFinalTurn(segment);
        } else if (waitingForPickup) {
            telemetry.addData("Pickup", "Holding with intake on");
            if (segmentTimer.milliseconds() >= segment.pickupWaitMs) {
                waitingForPickup = false;
                if (!intakingAfterCrossing) {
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
            if (FINAL_TURN_APPROACH_SEGMENT.equals(segment.name)) {
                turningBeforePark = true;
                follower.hold(finalTurnPose);
                segmentTimer.reset();
                RobotLog.ii("Soham2tip", "Starting final turn at %s", follower.pose());
                return;
            }
            if (HIVE_CHECK_SEGMENT.equals(segment.name)) {
                recordStartHiveCheck(targetHiveUpright);
            }
            finishSegment(segment);
        } else if (segmentTimer.milliseconds() >= segment.timeoutMs) {
            intake.stop();
            stopReason = "Drive timed out";
            AutoDrive.stopTimedOutPath(follower, segment.path, segment.timeoutMs);
        } else if (segment.pickupWaitMs > 0 || intakingAfterCrossing) {
            intake.setPowerGradual(1);
        }
    }

    private void updateFinalTurn(Segment segment) {
        Pose pose = follower.pose();
        double turnError = Math.IEEEremainder(finalTurnPose.heading() - pose.heading(), 2 * Math.PI);
        telemetry.addData("Final turn remaining (deg)", "%.1f", Math.toDegrees(turnError));
        intake.setPowerGradual(1);
        if (Math.abs(turnError) <= HEADING_TOLERANCE
                && Math.abs(follower.velocity().omega) <= FINAL_TURN_SETTLE_RATE) {
            turningBeforePark = false;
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

    private void recordStartHiveCheck(boolean targetHiveUpright) {
        if (targetHiveUpright && (follower.pose().y() <= Constants.FIELD_CENTER_IN) == startAudience) {
            hiveCheckStatus = "Upright";
        } else if (turret.isHiveCellTipped(startAudience)) {
            hiveCheckStatus = "Tipped";
        } else {
            hiveCheckStatus = "Unconfirmed";
        }
        RobotLog.ii("Soham2tip", "Starting Hive at %s: %s", HIVE_CHECK_SEGMENT, hiveCheckStatus);
    }

    private void finishSegment(Segment segment) {
        segmentIndex++;
        if (OTHER_SIDE_SEGMENT.equals(segment.name)) {
            matchLoader.position("down");
            intakingAfterCrossing = true;
        }
        if (segmentIndex < route.length) {
            startSegment();
        } else {
            intake.stop();
        }
    }

    private Segment[] buildRoute() {
        Pose garden = field.pose(9, 6.75, 180);
        Pose otherSide = field.pose(47.0583, 123.2779, 90);
        // At 90 degrees, robot-left is toward smaller field X.
        Pose flowerApproach = field.pose(47.0583 - FLOWER_LEFT_SHIFT_IN, 123.2779, 90);
        Pose flower = field.pose(46.8989 - FLOWER_LEFT_SHIFT_IN, 130.3053 + FLOWER_EXTRA_APPROACH_IN, 91.2994);
        Pose backup = field.pose(47.0332 - FLOWER_LEFT_SHIFT_IN, 122.4834, 90.9839);
        Pose confirmIntakeStart = field.pose(47.0332 - FLOWER_LEFT_SHIFT_IN, 122.4834, 90);
        Pose confirmIntake = field.pose(46.2678 - FLOWER_LEFT_SHIFT_IN,
                129.5692 + FLOWER_EXTRA_APPROACH_IN + CONFIRM_INTAKE_EXTRA_APPROACH_IN, 90);
        Pose park = field.pose(10.7219, 116.3416, 270);

        return new Segment[] {
                new Segment("goToGarden", Paths.line(startPose, garden).linear(startPose, garden), GARDEN_PICKUP_WAIT_MS),
                new Segment(HIVE_CHECK_SEGMENT, Paths.line(garden, startPose).reverseTangent()),
                new Segment(OTHER_SIDE_SEGMENT, Paths.curve(startPose, field.control(8, 105), otherSide)
                        .linear(startPose, otherSide)),
                new Segment("alignToFlower", Paths.line(otherSide, flowerApproach).constant(otherSide)),
                new Segment("getFlowerShoot", Paths.line(flowerApproach, flower).tangent()),
                new Segment("backup", Paths.line(flower, backup).reverseTangent()),
                new Segment("confirmintake", Paths.line(confirmIntakeStart, confirmIntake)
                        .linear(confirmIntakeStart, confirmIntake)
                        .with(Constants.foresightConfig.parametricTConstraint.at(CONFIRM_INTAKE_END_PROGRESS_TOLERANCE)),
                        CONFIRM_INTAKE_WAIT_MS),
                new Segment(FINAL_TURN_APPROACH_SEGMENT, Paths.line(confirmIntake, finalTurnPose)
                        .constant(confirmIntake)),
                new Segment("park", Paths.curve(finalTurnPose, field.control(46.8906, 106.9645), park)
                        .linear(finalTurnPose, park))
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
