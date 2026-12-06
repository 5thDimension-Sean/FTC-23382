package org.firstinspires.ftc.teamcode.pedro.auto.autoNew;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.auto.AutoDrive;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;

@Autonomous(name = "redTwoTip", group = "Auto", preselectTeleOp = "23382 Teleop")
public class redTwoTip extends USELESS {
    private static final PoseFactory DEGREES = PoseFactory.degrees();
    private static final Pose RED_START = DEGREES.of(31.5, 6.5, 180);
    private static final long OTHER_SIDE_SHOT_MS = 2000;

    private final Pose start;
    private final Pose garden;
    private final Pose backShootCheck;
    private final Pose otherSide;
    private final Pose otherSideControl;
    private final Pose flower;
    private final Pose flowerControl;
    private final Pose pickup;
    private final Pose returnPose;
    private final Pose returnControl;
    private final Pose park;
    private final double scorerShootingHeading;
    private boolean crossingToScorerSide;
    private boolean shootingAtOtherSide;

    public redTwoTip() {
        this(Constants.colorRight, Pose.zero());
    }

    protected redTwoTip(String alliance, Pose transform) {
        super(alliance, transform, RED_START);
        start = transform.compose(RED_START);
        garden = transform.compose(DEGREES.of(10, 6.5, 180));
        backShootCheck = transform.compose(DEGREES.of(31.3389, 6.6793, -179.5186));
        otherSide = transform.compose(DEGREES.of(29.5, 132, 90));
        scorerShootingHeading = otherSide.heading() + Math.PI;
        otherSideControl = transform.compose(DEGREES.of(25.8309, 30.4209, 0));
        flower = transform.compose(DEGREES.of(46.5, 112, 90));
        flowerControl = transform.compose(DEGREES.of(33.8714, 115.1943, 0));
        pickup = transform.compose(DEGREES.of(46.3734, 125, 90));
        returnPose = transform.compose(DEGREES.of(29.5, 132, 90));
        returnControl = transform.compose(DEGREES.of(47.8, 91.9, 0));
        park = transform.compose(DEGREES.of(7, 120, 90));
    }

    @Override
    public Path garden() {
        return Paths.line(start, garden).tangent();
    }

    public Path backShootCheck() {
        return Paths.line(garden, backShootCheck).reverseTangent();
    }

    public Path otherSide() {
        Pose otherSideStart = backShootCheck.withHeading(garden.heading());
        return Paths.curve(otherSideStart, otherSideControl, otherSide).linear(otherSideStart, otherSide);
    }

    @Override
    public Path goToFlower() {
        return Paths.curve(otherSide, flowerControl, flower).linear(otherSide, flower);
    }

    @Override
    public Path getFlower() {
        return Paths.line(flower, pickup).tangent();
    }

    @Override
    public Path backShoot2() {
        return Paths.curve(pickup, returnControl, returnPose).linear(pickup, returnPose);
    }

    @Override
    public Path park() {
        return Paths.line(returnPose, park).linear(returnPose, park);
    }

    @Override
    protected boolean targetsRedRouteAudienceSide() {
        return !crossingToScorerSide;
    }

    @Override
    protected boolean canShootAtHive() {
        if (targetsRedRouteAudienceSide()) {
            return super.canShootAtHive();
        }
        return atHeading(scorerShootingHeading) && (shootingAtOtherSide || super.canShootAtHive());
    }

    @Override
    protected Command autoRoutine() {
        return sequential(
                shoot("Preload shot", INITIAL_SHOT_READY_TIMEOUT_MS, SHOT_DURATION_MS),
                instant(this::startIntake),
                drivePath("Garden", garden()),
                waitMs(750),
                drivePath("Back to check audience cell", backShootCheck()),
                instant(() -> setStage("Waiting to check audience cell")),
                waitMs(2000),
                conditional(this::isTargetHiveCellTipped,
                        instant(() -> setStage("Audience cell tipped: skip shot")),
                        shoot("Audience shot", INITIAL_SHOT_READY_TIMEOUT_MS, SHOT_DURATION_MS)),
                instant(() -> crossingToScorerSide = true),
                drivePath("Cross to scorer side", otherSide()),
                turnTo("Face Hive at other side", scorerShootingHeading),
                instant(() -> shootingAtOtherSide = true),
                shoot("Other-side shot", INITIAL_SHOT_READY_TIMEOUT_MS, OTHER_SIDE_SHOT_MS),
                instant(() -> shootingAtOtherSide = false),
                turnTo("Face flower path heading", otherSide.heading()),
                drivePath("Go to flower", goToFlower()),
                instant(() -> setLoaderPosition("down")),
                waitMs(500),
                drivePath("Intake flower", getFlower()),
                waitMs(2000),
                instant(() -> setStage("Back to shoot")),
                parallel(
                        AutoDrive.follow(follower, backShoot2()),
                        sequential(
                                waitUntil(() -> !follower.isBusy()
                                        || (follower.parametricCompletion() > 0 && follower.completion() >= 0.5)),
                                instant(() -> setLoaderPosition("drive")))),
                turnTo("Face Hive for final shot", scorerShootingHeading),
                shoot("Final shot", INITIAL_SHOT_READY_TIMEOUT_MS, FINAL_SHOT_DURATION_MS),
                instant(this::stopScoring),
                turnTo("Face parking path heading", returnPose.heading()),
                drivePath("Park", park())
        );
    }
}
