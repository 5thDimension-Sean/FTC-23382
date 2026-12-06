package org.firstinspires.ftc.teamcode.pedro.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.subsystem.turret;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name = "Red Solo Path Test", group = "Auto")
public class RedSoloPathTest extends OpMode {
    private static final PoseFactory DEGREES = PoseFactory.degrees();
    // RedAutoSolo.pp.json. Use Path 1's initial heading for the wall-facing start.
    private static final Pose START = DEGREES.of(55.8398, 7.047, 180);
    private static final Pose WALL_PICKUP = DEGREES.of(8.9483, 6.4478, 180);
    private static final Pose FIRST_RETURN = DEGREES.of(59.8558, 16.1866, 90);
    private static final Pose FAR_SIDE = DEGREES.of(60.198, 112.6206, 90);
    private static final Pose FLOWER_ALIGNMENT = DEGREES.of(46.9227, 112.5444, 90);
    private static final Pose FLOWER = DEGREES.of(46.9428, 125.0324, 90);
    private static final Pose FLOWER_EXIT = DEGREES.of(46.7315, 110.9508, 90);
    private static final Pose SECOND_SHOOTING_SPOT = DEGREES.of(64.7865, 110.7695, 270);
    private static final Pose PARK = DEGREES.of(6.0144, 110.7967, 270);

    private final turret turret = new turret();
    private final Pose fieldToAimFrame = Constants.RED_HIVE_AIM_ORIGIN.invert();
    private boolean turretInitialized;
    private Follower follower;
    private Command routine;
    private String stage = "INIT";

    private Command drivePath(String name, Path path) {
        return sequential(
                instant(() -> stage = name),
                follow(follower, path),
                waitUntil(() -> !follower.following() && !follower.isBusy())
        );
    }

    private Command autoRoutine() {
        return sequential(
                drivePath("Wall pickup", Paths.line(START, WALL_PICKUP).linear(START, WALL_PICKUP)),
                waitMs(1500),
                drivePath("First return", Paths.line(WALL_PICKUP, FIRST_RETURN).linear(WALL_PICKUP, FIRST_RETURN)),
                waitMs(2000),
                drivePath("Switch sides", Paths.line(FIRST_RETURN, FAR_SIDE).linear(FIRST_RETURN, FAR_SIDE)),
                waitMs(500),
                drivePath("Align with flower", Paths.line(FAR_SIDE, FLOWER_ALIGNMENT).linear(FAR_SIDE, FLOWER_ALIGNMENT)),
                waitMs(1000),
                drivePath("Flower approach", Paths.line(FLOWER_ALIGNMENT, FLOWER).linear(FLOWER_ALIGNMENT, FLOWER)),
                waitMs(3000),
                drivePath("Reverse from flower", Paths.line(FLOWER, FLOWER_EXIT).reverseTangent()),
                waitMs(200),
                drivePath("Second shooting spot", Paths.line(FLOWER_EXIT, SECOND_SHOOTING_SPOT)
                        .linear(FLOWER_EXIT, SECOND_SHOOTING_SPOT)),
                waitMs(2000),
                drivePath("Park", Paths.line(SECOND_SHOOTING_SPOT, PARK).linear(SECOND_SHOOTING_SPOT, PARK))
        );
    }

    @Override
    public void init() {
        Constants.selectedTeam = Constants.colorRight;
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.holdEnd.set(true);
        follower.setPose(START);
        follower.update();
        turret.init(hardwareMap);
        turretInitialized = true;
        turret.moveBlocker("close");
        turret.moveLink("close");
    }

    @Override
    public void init_loop() {
        follower.localizer.update();
        telemetry.addData("Expected upright cell at start", "Red audience side");
        Pose pose = follower.pose();
        if (Double.isFinite(pose.x()) && Double.isFinite(pose.y()) && Double.isFinite(pose.heading())) {
            turret.aimAtGoal(fieldToAimFrame.compose(pose), telemetry);
            turret.trackHive(pose, telemetry);
        }
        telemetry.update();
    }

    @Override
    public void start() {
        Constants.setTeleOpAimOrigin(Constants.RED_HIVE_AIM_ORIGIN);
        routine = autoRoutine();
        Scheduler.schedule(routine);
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
        if (!Scheduler.isScheduled(routine)) {
            requestOpModeStop();
            return;
        }

        Pose pose = follower.pose();
        turret.aimAtGoal(fieldToAimFrame.compose(pose), telemetry);
        turret.trackHive(pose, telemetry);
        telemetry.addData("Stage", stage);
        telemetry.addData("Pose (in, deg)", "%.2f, %.2f, %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.update();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop(true);
        }
        if (turretInitialized) {
            turret.stopTracking();
        }
    }
}
