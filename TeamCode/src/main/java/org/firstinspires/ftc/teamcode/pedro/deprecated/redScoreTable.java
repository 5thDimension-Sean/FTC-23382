package org.firstinspires.ftc.teamcode.pedro.deprecated;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

@Disabled
@Autonomous(name = "redScoreTable", group = "Auto", preselectTeleOp = "23382 Teleop")
public class redScoreTable extends USELESS {
    private static final PoseFactory DEGREES = PoseFactory.degrees();
    private static final Pose RED_START = DEGREES.of(29.5, 132, 90);
    private static final long UPRIGHT_TIMEOUT_MS = 20000;
    private static final long SHOT_FEED_MS = 3000;

    private final Pose start;
    private final Pose parkingPose;
    private final Pose timeoutParkingPose;
    private final Pose timeoutParkControl;
    private boolean uprightConfirmed;

    public redScoreTable() {
        this(Constants.colorRight, Pose.zero());
    }

    protected redScoreTable(String alliance, Pose transform) {
        super(alliance, transform, RED_START);
        start = transform.compose(RED_START);
        parkingPose = transform.compose(DEGREES.of(7.7872, 120.7023, 90));
        timeoutParkingPose = transform.compose(DEGREES.of(7, 120, 90));
        timeoutParkControl = transform.compose(DEGREES.of(58.37, 102.15, 0));
    }

    @Override
    public Path park() {
        return Paths.line(start, parkingPose).linear(start, parkingPose);
    }

    Path directPark() {
        return Paths.curve(start, timeoutParkControl, timeoutParkingPose).linear(start, timeoutParkingPose);
    }

    @Override
    protected boolean targetsRedRouteAudienceSide() {
        return false;
    }

    @Override
    protected boolean canShootAtHive() {
        return uprightConfirmed && atHeading(start.heading());
    }

    @Override
    protected Command autoRoutine() {
        Command shootAndPark = sequential(
                instant(() -> uprightConfirmed = true),
                shoot("Upright Hive shot", INITIAL_SHOT_READY_TIMEOUT_MS, SHOT_FEED_MS),
                instant(this::stopScoring),
                parkPath("Park", park())
        );
        Command parkingOnly = sequential(
                instant(this::stopScoring),
                parkPath("Hive upright unconfirmed: direct park", directPark())
        );
        return sequential(
                instant(() -> setStage("Waiting for shooting-side Hive to be upright")),
                race(waitUntil(this::isHiveTargetConfirmed), waitMs(UPRIGHT_TIMEOUT_MS)),
                conditional(this::isHiveTargetConfirmed, shootAndPark, parkingOnly)
        );
    }
}
