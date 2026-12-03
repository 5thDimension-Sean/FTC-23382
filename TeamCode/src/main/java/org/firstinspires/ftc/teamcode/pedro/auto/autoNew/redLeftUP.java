package org.firstinspires.ftc.teamcode.pedro.auto.autoNew;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

@Autonomous(name = "redLeftUP", group = "Auto", preselectTeleOp = "23382 Teleop")
public class redLeftUP extends redLeft {
    private static final PoseFactory DEGREES = PoseFactory.degrees();
    private static final Pose RED_START = DEGREES.of(64, 133, 90);
    private static final long TIP_TIMEOUT_MS = 20000;
    private static final long SHOT_READY_TIMEOUT_MS = 2500;
    private static final long TURN_TIMEOUT_MS = 1500;
    private static final double HEADING_TOLERANCE = Math.toRadians(8);

    private final Pose start;
    private final Pose flower;
    private final Pose flowerControl;
    private final Pose pickup;
    private final Pose returnStart;
    private final Pose returnControl;
    private final Pose shootingPose;
    private final Pose parkingPose;
    private final Pose parkControl;
    private final Pose directParkControl;
    private final double shootingHeading;
    private boolean tipDetected;
    private boolean spinFlywheel;

    public redLeftUP() {
        this(Constants.colorRight, Pose.zero());
    }

    protected redLeftUP(String alliance, Pose transform) {
        super(alliance, transform, RED_START);
        start = transform.compose(RED_START);
        flower = transform.compose(DEGREES.of(47, 115, 90));
        flowerControl = transform.compose(DEGREES.of(65.5901, 118.0433, 0));
        pickup = transform.compose(DEGREES.of(46.9767, 124, 90.1481));
        returnStart = transform.compose(DEGREES.of(46.9767, 124, 90));
        returnControl = transform.compose(DEGREES.of(54.764, 98.9234, 0));
        shootingPose = transform.compose(DEGREES.of(59, 133, 90));
        parkingPose = transform.compose(DEGREES.of(7, 120, 90));
        parkControl = transform.compose(DEGREES.of(58.3727, 102.1522, 0));
        directParkControl = transform.compose(DEGREES.of(58.37, 102.15, 0));
        shootingHeading = start.heading() + Math.PI;
    }

    @Override
    public Path goToFlower() {
        return Paths.curve(start, flowerControl, flower).linear(start, flower);
    }

    @Override
    public Path getFlower() {
        return Paths.line(flower, pickup).tangent();
    }

    @Override
    public Path backShoot() {
        return Paths.curve(returnStart, returnControl, shootingPose).linear(returnStart, shootingPose);
    }

    @Override
    public Path park() {
        return Paths.curve(shootingPose, parkControl, parkingPose).linear(shootingPose, parkingPose);
    }

    Path directPark() {
        return Paths.curve(start, directParkControl, parkingPose).linear(start, parkingPose);
    }

    private boolean atHeading(double heading) {
        double error = Math.IEEEremainder(heading - follower.pose().heading(), 2 * Math.PI);
        return Math.abs(error) <= HEADING_TOLERANCE;
    }

    private Command turnTo(String stage, double heading) {
        return sequential(
                instant(() -> {
                    setStage(stage);
                    follower.hold(follower.pose().withHeading(heading));
                }),
                race(waitUntil(() -> atHeading(heading)), waitMs(TURN_TIMEOUT_MS))
        );
    }

    @Override
    protected boolean canShootAtHive() {
        return tipDetected && atHeading(shootingHeading);
    }

    @Override
    protected double flywheelTargetTps() {
        return spinFlywheel ? 1625 : 0;
    }

    @Override
    protected double flywheelReadyTps() {
        return 1600;
    }

    @Override
    protected Command autoRoutine() {
        Command scoringRoute = sequential(
                instant(() -> {
                    tipDetected = true;
                    spinFlywheel = true;
                }),
                turnTo("Face Hive for first shot", shootingHeading),
                shoot("First shot", SHOT_READY_TIMEOUT_MS, 1000),
                instant(() -> {
                    spinFlywheel = false;
                    startIntake();
                }),
                turnTo("Face initial path heading", start.heading()),
                drivePath("Go to flower", goToFlower()),
                waitUntil(() -> !follower.isBusy()),
                instant(() -> setLoaderPosition("down")),
                waitMs(500),
                drivePath("Intake flower", getFlower()),
                waitUntil(() -> !follower.isBusy()),
                instant(() -> {
                    setLoaderPosition("up");
                    spinFlywheel = true;
                }),
                drivePath("Back to shoot", backShoot()),
                waitUntil(() -> !follower.isBusy()),
                turnTo("Face Hive for final shot", shootingHeading),
                shoot("Final shot", SHOT_READY_TIMEOUT_MS, 2000),
                instant(this::stopScoring),
                turnTo("Face parking path heading", shootingPose.heading()),
                drivePath("Park", park()),
                waitUntil(() -> !follower.isBusy())
        );
        Command parkingOnly = sequential(
                instant(this::stopScoring),
                drivePath("No tip detected: direct park", directPark()),
                waitUntil(() -> !follower.isBusy())
        );
        return sequential(
                instant(() -> setStage("Waiting for audience-side Hive")),
                race(waitUntil(this::isAudienceConfirmed), waitMs(TIP_TIMEOUT_MS)),
                conditional(this::isAudienceConfirmed, scoringRoute, parkingOnly)
        );
    }
}
