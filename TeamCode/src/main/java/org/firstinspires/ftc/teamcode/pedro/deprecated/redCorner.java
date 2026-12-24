package org.firstinspires.ftc.teamcode.pedro.deprecated;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

@Disabled
@Autonomous(name = "redCorner", group = "Auto", preselectTeleOp = "23382 Teleop")
public class redCorner extends USELESS {
    private static final PoseFactory DEGREES = PoseFactory.degrees();
    private static final Pose RED_START = DEGREES.of(31.5, 6.5, 180);

    private final Pose start;
    private final Pose garden;
    private final Pose backShoot;
    private final Pose park;
    private final Pose parkControl;

    public redCorner() {
        this(Constants.colorRight, Pose.zero());
    }

    protected redCorner(String alliance, Pose transform) {
        super(alliance, transform, RED_START);
        start = transform.compose(RED_START);
        garden = transform.compose(DEGREES.of(10, 6.5, 180));
        backShoot = transform.compose(DEGREES.of(31.5, 6.5, 180));
        park = transform.compose(DEGREES.of(12.31, 92.09, 270));
        parkControl = transform.compose(DEGREES.of(27.6036, 35.8024, 0));
    }

    @Override
    protected boolean canShootAtHive() {
        return atHeading(start.heading());
    }

    @Override
    protected Command autoRoutine() {
        long shotDurationMs = SHOT_DURATION_MS + 1500;
        return finishWithPark(sequential(
                shoot("Preload shot", INITIAL_SHOT_READY_TIMEOUT_MS, shotDurationMs),
                instant(this::startIntake),
                drivePath("Garden", garden()),
                instant(() -> setStage("Wait at garden")),
                waitMs(750),
                drivePath("Back to shoot", backShoot()),
                instant(() -> setStage("Wait at shooting position")),
                waitMs(2000),
                shoot("Garden shot", SHOT_READY_TIMEOUT_MS, shotDurationMs)
        ));
    }

    @Override
    public Path garden() {
        return Paths.line(start, garden).tangent();
    }

    @Override
    public Path backShoot() {
        return Paths.line(garden, backShoot).reverseTangent();
    }

    @Override
    public Path park() {
        return Paths.curve(backShoot, parkControl, park).linear(backShoot, park);
    }
}
