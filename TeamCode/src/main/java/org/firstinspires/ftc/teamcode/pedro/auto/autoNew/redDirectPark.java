package org.firstinspires.ftc.teamcode.pedro.auto.autoNew;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import static org.firstinspires.ftc.teamcode.pedro.subsystem.turret.RED_HIVE_LATERAL_OFFSET_IN;

@Autonomous(name = "redDirectPark", group = "Auto", preselectTeleOp = "23382 Teleop")
public class redDirectPark extends OpMode {
    private static final PoseFactory DEGREES = PoseFactory.degrees();

    private final String alliance;
    private final Pose start;
    private final Pose park;
    private final Pose aimOrigin;
    private Follower follower;

    public redDirectPark() {
        this(Constants.colorRight, Pose.zero());
    }

    protected redDirectPark(String alliance, Pose transform) {
        this.alliance = alliance;
        start = transform.compose(DEGREES.of(7, 134.5, 90));
        park = transform.compose(DEGREES.of(7, 120, 90));
        Pose rotatedAimOrigin = transform.compose(Constants.RED_HIVE_AIM_ORIGIN);
        aimOrigin = Constants.colorLeft.equals(alliance)
                ? rotatedAimOrigin.compose(new Pose(0, RED_HIVE_LATERAL_OFFSET_IN))
                : rotatedAimOrigin;
    }

    @Override
    public void init() {
        Constants.selectedTeam = alliance;
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
    }

    @Override
    public void start() {
        Constants.setTeleOpAimOrigin(aimOrigin);
        follower.follow(Paths.line(start, park).linear(start, park));
    }

    @Override
    public void loop() {
        follower.update();
        if (!follower.isBusy()) {
            requestOpModeStop();
        }
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop(true);
        }
    }
}
