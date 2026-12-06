package org.firstinspires.ftc.teamcode.pedro.auto.autoNew;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.auto.AutoDrive;
import org.firstinspires.ftc.teamcode.pedro.subsystem.loader;

@Autonomous(name = "redDirectPark", group = "Auto", preselectTeleOp = "23382 Teleop")
public class redDirectPark extends OpMode {
    private static final PoseFactory DEGREES = PoseFactory.degrees();

    private final String alliance;
    private final Pose start;
    private final Pose park;
    private final loader matchLoader = new loader();
    private Follower follower;
    private Command parkDrive;

    public redDirectPark() {
        this(Constants.colorRight, Pose.zero());
    }

    protected redDirectPark(String alliance, Pose transform) {
        this.alliance = alliance;
        start = transform.compose(DEGREES.of(7, 134.5, 90));
        park = transform.compose(DEGREES.of(7, 120, 90));
    }

    @Override
    public void init() {
        matchLoader.init(hardwareMap);
        Constants.selectedTeam = alliance;
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Auto start (in, deg)", "%.1f, %.1f, %.1f",
                start.x(), start.y(), Math.toDegrees(start.heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        matchLoader.position("drive");
        Constants.setTeleOpAutoAlliance(alliance);
        parkDrive = AutoDrive.follow(follower, Paths.line(start, park).linear(start, park));
        parkDrive.start();
    }

    @Override
    public void loop() {
        follower.update();
        if (parkDrive.done()) {
            parkDrive.end(EndCondition.NATURALLY);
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
