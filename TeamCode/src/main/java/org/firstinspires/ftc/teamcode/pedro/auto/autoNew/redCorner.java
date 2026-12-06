package org.firstinspires.ftc.teamcode.pedro.auto.autoNew;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "redCorner", group = "Auto", preselectTeleOp = "23382 Teleop")
public class redCorner extends USELESS {
    private static final PoseFactory DEGREES = PoseFactory.degrees();
    private static final Pose RED_START = DEGREES.of(31.5, 6.5, 180);

    private final Pose start;
    private final Pose garden;
    private final Pose backShoot;
    private final Pose flower;
    private final Pose pickup;
    private final Pose backShoot2;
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
        flower = transform.compose(DEGREES.of(23, 46.5, 180));
        pickup = transform.compose(DEGREES.of(13, 46.5, 180));
        backShoot2 = transform.compose(DEGREES.of(31.8282, 6.3669, 180));
        park = transform.compose(DEGREES.of(7.4935, 99.9383, 270));
        parkControl = transform.compose(DEGREES.of(27.6036, 35.8024, 0));
    }

    @Override
    protected Command autoRoutine() {
        return finishWithPark(scoringRoute(0));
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
    public Path goToFlower() {
        return Paths.line(backShoot, flower).linear(backShoot, flower);
    }

    @Override
    public Path getFlower() {
        return Paths.line(flower, pickup).tangent();
    }

    @Override
    public Path back() {
        return Paths.line(pickup, flower).reverseTangent();
    }

    @Override
    public Path backShoot2() {
        return Paths.line(flower, backShoot2).linear(flower, backShoot2);
    }

    @Override
    public Path park() {
        return Paths.curve(backShoot2, parkControl, park).linear(backShoot2, park);
    }
}
