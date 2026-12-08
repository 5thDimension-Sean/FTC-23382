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

@Autonomous(name = "autoSoham2tip", group = "Test", preselectTeleOp = "23382 Teleop")
public class autoSoham2tip extends OpMode {
    private static final PoseFactory DEGREES = PoseFactory.degrees();
    private static final Pose START = DEGREES.of(33, 6.75, 90);

    private final ElapsedTime segmentTimer = new ElapsedTime();
    private Follower follower;
    private Segment[] route;
    private int segmentIndex;
    private boolean waiting;
    private boolean timedOut;

    @Override
    public void init() {
        Constants.selectedTeam = Constants.colorRight;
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
    public void start() {
        Constants.setTeleOpAutoAlliance(Constants.colorRight);
        startSegment();
    }

    @Override
    public void loop() {
        follower.update();
        if (timedOut) {
            telemetry.addData("Route stopped at", route[segmentIndex].name);
        } else if (segmentIndex == route.length) {
            telemetry.addLine("Route complete");
        } else {
            Segment segment = route[segmentIndex];
            telemetry.addData("Segment", "%d/%d %s", segmentIndex + 1, route.length, segment.name);
            telemetry.addData("Status", waiting ? "Waiting" : "Driving");
            updateSegment(segment);
        }
        telemetry.addData("Pose", follower.pose());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop(true);
        }
    }

    private void startSegment() {
        waiting = false;
        follower.follow(route[segmentIndex].path);
        segmentTimer.reset();
    }

    private void updateSegment(Segment segment) {
        if (!waiting) {
            if (follower.isBusy()) {
                if (segmentTimer.milliseconds() >= segment.timeoutMs) {
                    timedOut = true;
                    AutoDrive.stopTimedOutPath(follower, segment.path, segment.timeoutMs);
                }
                return;
            }
            waiting = true;
            segmentTimer.reset();
        }
        if (segmentTimer.milliseconds() >= segment.waitAfterMs) {
            segmentIndex++;
            if (segmentIndex < route.length) {
                startSegment();
            }
        }
    }

    private static Segment[] buildRoute() {
        Pose gardenHeadingStart = START.withHeading(Math.PI);
        Pose garden = DEGREES.of(10, 6.75, 180);
        Pose shootCheck = gardenHeadingStart;
        Pose otherSide = DEGREES.of(46.5, 119, 90);
        Pose scorerFlower = DEGREES.of(46.5, 126, 90);
        Pose allianceApproach = DEGREES.of(22, 91, 180);
        Pose alliancePreload = DEGREES.of(9, 91, 180);
        Pose audienceShot = new Pose(43.035417769519775, 12.576667561689703);
        Pose flowerApproach = new Pose(22, 47.000235660202115);
        Pose flower = new Pose(14, 47.000235660202115);
        Pose finalAudienceShot = new Pose(42.54389081682477, 12.772585396664017);
        Pose park = new Pose(11.762971374153391, 95.02372032508924);

        return new Segment[] {
                new Segment("goToGarden", Paths.line(gardenHeadingStart, garden).linear(gardenHeadingStart, garden), 500),
                new Segment("goBackShootCheck", Paths.line(garden, shootCheck).reverseTangent(), 200),
                new Segment("goToOtherSideShoot", Paths.curve(shootCheck, new Pose(8, 105), otherSide)
                        .linear(shootCheck, otherSide), 1200),
                new Segment("getFlowerShoot", Paths.line(otherSide, scorerFlower).tangent(), 2000),
                new Segment("goToAlliance", Paths.curve(scorerFlower, new Pose(49.336596404969576, 114.43399842144693), allianceApproach)
                        .linear(scorerFlower, allianceApproach), 0),
                new Segment("getAlliancePreload", Paths.line(allianceApproach, alliancePreload).tangent(), 500),
                new Segment("goBackShootAudience", Paths.curve(alliancePreload, new Pose(44.11308416974988, 91.36345224697766),
                        new Pose(13.011922220427929, 44.85370834559611), audienceShot).reverseTangent(), 1200),
                new Segment("goToFlower", Paths.curve(audienceShot, new Pose(34.61356208935642, 21.031708599769914), flowerApproach)
                        .tangent(), 0),
                new Segment("getFlower", Paths.line(flowerApproach, flower).tangent(), 2000),
                new Segment("backShootAudience", Paths.curve(flower, new Pose(28.669994346782882, 48.879040712479735), finalAudienceShot)
                        .reverseTangent(), 1200),
                new Segment("park", Paths.curve(finalAudienceShot, new Pose(26.842044778066136, 31.567987908589163), park)
                        .tangent(), 0)
        };
    }

    private static final class Segment {
        private final String name;
        private final Path path;
        private final long waitAfterMs;
        private final long timeoutMs;

        private Segment(String name, Path path, long waitAfterMs) {
            this.name = name;
            this.path = path;
            this.waitAfterMs = waitAfterMs;
            this.timeoutMs = AutoDrive.timeoutMs(path);
        }
    }
}
