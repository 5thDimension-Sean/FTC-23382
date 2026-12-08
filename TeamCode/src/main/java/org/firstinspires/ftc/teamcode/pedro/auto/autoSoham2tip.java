package org.firstinspires.ftc.teamcode.pedro.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.subsystem.turret;

@Autonomous(name = "autoSoham2tip", group = "Test", preselectTeleOp = "23382 Teleop")
public class autoSoham2tip extends OpMode {
    private static final PoseFactory DEGREES = PoseFactory.degrees();
    private static final Pose START = DEGREES.of(33, 6.75, 180);
    private static final double TURN_SPEED_IN_PER_SEC = 9.0;

    private final ElapsedTime segmentTimer = new ElapsedTime();
    private final turret turret = new turret();
    private Follower follower;
    private Segment[] route;
    private int segmentIndex;
    private boolean timedOut;

    @Override
    public void init() {
        Constants.selectedTeam = Constants.colorRight;
        turret.initTracking(hardwareMap);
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
        startSegment();
    }

    @Override
    public void loop() {
        follower.update();
        updateTurretTracking(follower.pose());
        if (timedOut) {
            telemetry.addData("Route stopped at", route[segmentIndex].name);
        } else if (segmentIndex == route.length) {
            telemetry.addLine("Route complete");
        } else {
            Segment segment = route[segmentIndex];
            telemetry.addData("Segment", "%d/%d %s", segmentIndex + 1, route.length, segment.name);
            updateSegment(segment);
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop(true);
        }
        turret.stopTracking();
    }

    private void updateTurretTracking(Pose pose) {
        boolean audienceSide = pose.y() <= Constants.FIELD_CENTER_IN;
        turret.aimAtHive(pose, audienceSide, telemetry);
        turret.trackHive(pose, telemetry, audienceSide);
        telemetry.addData("Hive target", audienceSide ? "Red audience" : "Red scoring table");
    }

    private void startSegment() {
        follower.follow(route[segmentIndex].path);
        segmentTimer.reset();
    }

    private void updateSegment(Segment segment) {
        if (!follower.isBusy()) {
            segmentIndex++;
            if (segmentIndex < route.length) {
                startSegment();
            }
        } else if (segmentTimer.milliseconds() >= segment.timeoutMs) {
            timedOut = true;
            AutoDrive.stopTimedOutPath(follower, segment.path, segment.timeoutMs);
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
                new Segment("goToGarden", Paths.line(START, garden).linear(START, garden)),
                new Segment("goBackShootCheck", Paths.line(garden, START).reverseTangent()),
                new Segment("goToOtherSideShoot", Paths.curve(START, new Pose(8, 105), otherSide)
                        .linear(START, otherSide)),
                new Segment("rotatetoshoot", slowTurn(otherSide, firstShot)),
                new Segment("rotatetointake", slowTurn(firstShot, intakeApproach)),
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
        private final long timeoutMs;

        private Segment(String name, Path path) {
            this.name = name;
            this.path = path;
            this.timeoutMs = AutoDrive.timeoutMs(path);
        }
    }
}
