package org.firstinspires.ftc.teamcode.pedro.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.subsystem.intake;
import org.firstinspires.ftc.teamcode.pedro.subsystem.turret;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name = "Auto Solo", group = "Auto", preselectTeleOp = Constants.DRIVER_TELEOP_NAME)
public class AutoSolo extends OpMode {
    private static final double INTAKE_WAIT_SECONDS = 0.40;
    private static final double HIVE_CHECK_SECONDS = 0.25;
    private static final double SPIN_UP_SECONDS = 0.85;
    private static final double SHOT_WAIT_SECONDS = 1.50;
    private static final double AUTO_CUTOFF_SECONDS = 29.5;
    // Starting camera-aim reference. Verify against the opening on the robot.
    private static final double ALIGNED_OPENING_BEARING_DEGREES = 0.0;

    private enum Action { DRIVE, INTAKE, CHECK_HIVE, SHOOT }

    private final PoseFactory degrees = PoseFactory.degrees();
    // Coordinates and headings from the RedAutoSolo Visualizer export.
    private final Pose start = degrees.of(57.361, 8.253, 180);
    private final Pose firstShoot = degrees.of(57.3015, 11, 180);
    private final Pose firstIntake = degrees.of(11.7411, 5.6498, 180);
    private final Pose checkHive = degrees.of(57.6598, 12.0277, 90);
    private final Pose secondShoot = degrees.of(57.1713, 117.3318, 90);
    private final Pose intakeThree = degrees.of(47.8566, 129.0095, 90);
    private final Pose shootThree = degrees.of(47.1236, 111.1948, 87.644);
    private final Pose intakeFourApproach = degrees.of(23.2331, 47.8089, 180);
    private final Pose intakeFour = degrees.of(10.9626, 47.3241, 180);
    private final Pose reverse = degrees.of(23.4797, 47.1826, 179.3522);
    private final Pose park = degrees.of(9.5543, 95.8906, 0);

    private final intake intake = new intake();
    private final turret turret = new turret();
    private final ElapsedTime autoTime = new ElapsedTime();
    private final ElapsedTime actionTime = new ElapsedTime();
    private Follower follower;
    private Command routine;
    private Action action = Action.DRIVE;
    private boolean shootingEnabled;

    @Override
    public void init() {
        Constants.selectedTeam = Constants.colorRight;
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
        intake.init(hardwareMap);
        turret.init(hardwareMap);
    }

    @Override
    public void init_loop() {
        if (gamepad1.a) {
            shootingEnabled = true;
        } else if (gamepad1.b) {
            shootingEnabled = false;
        }
        telemetry.addData("Shooting", shootingEnabled ? "Enabled" : "Dry run");
        telemetry.addLine("INIT: A enables shooting, B selects dry run.");
        telemetry.update();
    }

    @Override
    public void start() {
        turret.turretServo.setPosition(Constants.TURRET_CENTER);
        turret.moveBlocker("close");
        turret.moveLink("close");
        autoTime.reset();
        routine = buildRoutine();
        Scheduler.schedule(routine);
    }

    private Command buildRoutine() {
        Pose fourthApproachStart = degrees.of(shootThree.x(), shootThree.y(), 180);
        Pose parkStart = degrees.of(reverse.x(), reverse.y(), 180);
        return sequential(
                follow(follower, line(start, firstShoot)),
                waitAt(firstShoot, Action.SHOOT, SHOT_WAIT_SECONDS),
                instant(() -> action = Action.INTAKE),
                follow(follower, line(firstShoot, firstIntake)),
                waitAt(firstIntake, Action.INTAKE, INTAKE_WAIT_SECONDS),
                instant(() -> action = Action.DRIVE),
                follow(follower, line(firstIntake, checkHive)),
                waitAt(checkHive, Action.CHECK_HIVE, HIVE_CHECK_SECONDS),
                instant(() -> action = Action.DRIVE),
                follow(follower, line(checkHive, secondShoot)),
                waitAt(secondShoot, Action.SHOOT, SHOT_WAIT_SECONDS),
                instant(() -> action = Action.INTAKE),
                follow(follower, Paths.curve(secondShoot, degrees.of(45.3284, 109.549, 0),
                        intakeThree).linear(secondShoot, intakeThree)),
                waitAt(intakeThree, Action.INTAKE, INTAKE_WAIT_SECONDS),
                instant(() -> action = Action.DRIVE),
                follow(follower, Paths.line(intakeThree, shootThree).reverseTangent()),
                waitAt(shootThree, Action.SHOOT, SHOT_WAIT_SECONDS),
                instant(() -> action = Action.DRIVE),
                follow(follower, Paths.curve(fourthApproachStart, degrees.of(23.747, 100.9571, 0),
                        intakeFourApproach).linear(fourthApproachStart, intakeFourApproach)),
                instant(() -> action = Action.INTAKE),
                follow(follower, line(intakeFourApproach, intakeFour)),
                waitAt(intakeFour, Action.INTAKE, INTAKE_WAIT_SECONDS),
                instant(() -> action = Action.DRIVE),
                follow(follower, Paths.line(intakeFour, reverse).reverseTangent()),
                follow(follower, line(parkStart, park))
        );
    }

    private Path line(Pose from, Pose to) {
        return Paths.line(from, to).linear(from, to);
    }

    private CommandBuilder waitAt(Pose pose, Action next, double seconds) {
        return new CommandBuilder()
                .setStart(() -> {
                    follower.hold(pose);
                    action = next;
                    actionTime.reset();
                })
                .setDone(() -> actionTime.seconds() >= seconds);
    }

    @Override
    public void loop() {
        if (autoTime.seconds() >= AUTO_CUTOFF_SECONDS) {
            requestOpModeStop();
            return;
        }
        follower.update();
        Scheduler.execute();
        if (!Scheduler.isScheduled(routine)) {
            requestOpModeStop();
            return;
        }

        boolean shooting = action == Action.SHOOT;
        boolean feed = false;
        if (shooting) {
            boolean aligned = turret.aimAtRedOpening(ALIGNED_OPENING_BEARING_DEGREES, telemetry);
            feed = shootingEnabled && aligned && actionTime.seconds() >= SPIN_UP_SECONDS;
        } else if (action == Action.CHECK_HIVE) {
            turret.trackHive(follower.pose(), telemetry);
        }

        turret.setFlywheelVelocity(shootingEnabled && shooting ? Constants.TURRET_FLYWHEEL_SHOT_TICKS_PER_SEC : 0);
        turret.moveBlocker(feed ? "open" : "close");
        turret.moveLink(feed ? "open" : "close");
        intake.setPowerGradual(action == Action.INTAKE || feed ? 1.0 : 0.0);
        telemetry.addData("Auto Solo action", action);
        telemetry.addData("Auto time (s)", "%.1f", autoTime.seconds());
        telemetry.update();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        if (follower != null) {
            follower.stop();
        }
        intake.stop();
        turret.setFlywheelVelocity(0);
        turret.moveBlocker("close");
        turret.moveLink("close");
        turret.stopTracking();
    }
}
