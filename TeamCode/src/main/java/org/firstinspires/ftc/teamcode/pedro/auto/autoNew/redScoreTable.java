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

@Autonomous(name = "redScoreTable", group = "Auto", preselectTeleOp = "23382 Teleop")
public class redScoreTable extends redAudience {
    private static final PoseFactory DEGREES = PoseFactory.degrees();
    private static final Pose RED_START = DEGREES.of(29.5, 132, 90);
    private static final long TIP_TIMEOUT_MS = 20000;
    private static final long SHOT_READY_TIMEOUT_MS = 2500;
    private static final long TURN_TIMEOUT_MS = 1500;
    private static final double HEADING_TOLERANCE = Math.toRadians(8);

    private final Pose start;
    private final Pose flower;
    private final Pose flowerControl;
    private final Pose pickup;
    private final Pose returnControl;
    private final Pose parkingPose;
    private final Pose timeoutParkingPose;
    private final Pose timeoutParkControl;
    private final double shootingHeading;
    private boolean tipDetected;
    private boolean spinFlywheel;

    public redScoreTable() {
        this(Constants.colorRight, Pose.zero());
    }

    protected redScoreTable(String alliance, Pose transform) {
        super(alliance, transform, RED_START);
        start = transform.compose(RED_START);
        flower = transform.compose(DEGREES.of(46.5, 112, 90));
        flowerControl = transform.compose(DEGREES.of(27.6036, 106.2041, 0));
        pickup = transform.compose(DEGREES.of(46.5, 122, 90));
        returnControl = transform.compose(DEGREES.of(47.7998, 91.8959, 0));
        parkingPose = transform.compose(DEGREES.of(7.7872, 120.7023, 90));
        timeoutParkingPose = transform.compose(DEGREES.of(7, 120, 90));
        timeoutParkControl = transform.compose(DEGREES.of(58.37, 102.15, 0));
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
        return Paths.curve(pickup, returnControl, start).linear(pickup, start);
    }

    @Override
    public Path park() {
        return Paths.line(start, parkingPose).linear(start, parkingPose);
    }

    Path directPark() {
        return Paths.curve(start, timeoutParkControl, timeoutParkingPose).linear(start, timeoutParkingPose);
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
        return spinFlywheel ? Constants.FLYWHEEL_TARGET_TPS : 0;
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
                turnTo("Face parking path heading", start.heading()),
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
