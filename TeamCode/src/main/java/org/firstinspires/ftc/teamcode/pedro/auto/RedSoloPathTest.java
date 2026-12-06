package org.firstinspires.ftc.teamcode.pedro.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.subsystem.intake;
import org.firstinspires.ftc.teamcode.pedro.subsystem.turret;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name = "Red Solo Soham", group = "Auto", preselectTeleOp = "23382 Teleop")
public class RedSoloPathTest extends OpMode {
    private static final PoseFactory DEGREES = PoseFactory.degrees();
    // Match Path 1's initial heading so the intake faces the side wall during INIT.
    private static final Pose START = DEGREES.of(55.8398, 7.047, 180);
    private static final Pose WALL_PICKUP = DEGREES.of(8.9483, 6.4478, 180);
    private static final Pose FIRST_RETURN = DEGREES.of(56.2005, 12.3385, 90);
    private static final Pose FAR_SIDE = DEGREES.of(60.198, 112.6206, 90);
    private static final Pose FLOWER_ALIGNMENT = DEGREES.of(42.9689, 112.1140, 90);
    private static final Pose FLOWER = DEGREES.of(42.9882, 133.2242, 90);
    private static final Pose FLOWER_EXIT = DEGREES.of(46.8453, 120.1040, 90);
    private static final Pose FINAL_SHOOTING_SPOT = DEGREES.of(63.4783, 132.7444, 270);
    private static final Pose PARK = DEGREES.of(6.0144, 110.7967, 270);
    private static final double WALL_RETURN_TURN_START = 0.78;
    private static final double FLOWER_APPROACH_SPEED_IN_PER_SEC = 18.0;
    private static final double SECOND_SHOT_TARGET_TPS = 1475;
    private static final long INITIAL_SPINUP_MS = 1000;
    private static final long SHOT_READY_TIMEOUT_MS = 2500;
    private static final long FEED_DURATION_MS = 2000;
    private static final long FINAL_FEED_DURATION_MS = 3500;
    private static final long BLOCKER_SETTLE_MS = 200;

    // Match the latest TeleOp presets for loaderLeft.
    private static final double LOADER_STOWED = 0.4985;
    private static final double LOADER_DRIVE = 0.4685;
    private static final double LOADER_DOWN = 0.325;
    private static final String LOG_TAG = "RedSoloSoham";

    private final intake intake = new intake();
    private final turret turret = new turret();
    private Follower follower;
    private ServoImplEx loaderLeft;
    private Command routine;
    private String stage = "INIT";
    private boolean targetAudience = true;
    private boolean secondShotActive;
    private boolean hiveTargetConfirmed;
    private boolean intakeRunning;
    private boolean shotRequested;
    private boolean feeding;
    private boolean turretInitialized;
    private boolean scoringStopped;
    private double flywheelVelocity;

    @Override
    public void init() {
        Constants.selectedTeam = Constants.colorRight;
        Scheduler.reset();
        loaderLeft = hardwareMap.get(ServoImplEx.class, "loaderLeft");
        loaderLeft.setPwmRange(new PwmControl.PwmRange(500, 2500));
        loaderLeft.setPosition(LOADER_STOWED);
        intake.init(hardwareMap);
        turret.init(hardwareMap);
        turretInitialized = true;
        intake.stop();
        setFeeding(false);
        follower = Constants.create(hardwareMap);
        follower.setPose(START);
        follower.holdEnd.set(true);
        follower.update();
    }

    @Override
    public void init_loop() {
        follower.localizer.update();
        turret.aimAtHive(START, targetAudience, telemetry);
        turret.trackHive(follower.pose(), telemetry, targetAudience);
        reportStatus();
    }

    @Override
    public void start() {
        loaderLeft.setPosition(LOADER_DRIVE);
        Constants.setTeleOpAutoAlliance(Constants.colorRight);
        routine = autoRoutine();
        Scheduler.schedule(routine);
    }

    @Override
    public void loop() {
        follower.update();
        if (!scoringStopped) {
            Pose pose = follower.pose();
            double flywheelTarget = secondShotActive
                    ? SECOND_SHOT_TARGET_TPS : Constants.flywheelTargetTps(pose);
            turret.setFlywheelVelocity(flywheelTarget);
            telemetry.addData("Flywheel target (ticks/s)", "%.0f", flywheelTarget);
            turret.aimAtHive(pose, targetAudience, telemetry);
            flywheelVelocity = turret.getFlywheelVelocity();
            hiveTargetConfirmed = turret.trackHive(pose, telemetry, targetAudience);
        }
        Scheduler.execute();
        if (!scoringStopped) {
            boolean canFeed = shotRequested && hiveTargetConfirmed;
            if (shotRequested) {
                telemetry.addData("Shot", canFeed ? "Feeding" : "Paused: Hive side unconfirmed");
            }
            if (canFeed != feeding) {
                setFeeding(canFeed);
            }
            intake.setPowerGradual(intakeRunning || canFeed ? 1 : 0);
            telemetry.addData("Flywheel (ticks/s)", "%.0f", flywheelVelocity);
        }
        reportStatus();
        if (!Scheduler.isScheduled(routine)) {
            requestOpModeStop();
        }
    }

    @Override
    public void stop() {
        Scheduler.reset();
        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop(true);
        }
        stopScoring();
    }

    private void reportStatus() {
        telemetry.addData("Stage", stage);
        telemetry.addData("Hive target", targetAudience ? "Red audience" : "Red scoring table");
        telemetry.addData("Matchloader target", "%.4f", loaderLeft.getPosition());
        telemetry.addData("Follower", "%s, busy=%s", follower.mode(), follower.isBusy());
        telemetry.update();
    }

    private void setStage(String stage) {
        this.stage = stage;
        RobotLog.ii(LOG_TAG, "%s at %s", stage, follower.pose());
    }

    private void setFeeding(boolean enabled) {
        turret.moveBlocker(enabled ? "open" : "close");
        intake.setFeederPower(enabled ? 1 : 0);
        feeding = enabled;
    }

    private void stopScoring() {
        if (scoringStopped) {
            return;
        }
        scoringStopped = true;
        shotRequested = false;
        intake.stop();
        if (turretInitialized) {
            turret.moveBlocker("close");
            turret.setFlywheelVelocity(0);
            turret.stopTracking();
        }
    }

    private boolean shotReady() {
        return hiveTargetConfirmed && flywheelVelocity >= Constants.FLYWHEEL_MIN_FEED_TPS;
    }

    private Command shoot(String name, long feedDurationMs) {
        return sequential(
                instant(() -> setStage(name + " setup")),
                race(waitUntil(this::shotReady), waitMs(SHOT_READY_TIMEOUT_MS)),
                conditional(this::shotReady,
                        sequential(
                                instant(() -> {
                                    setStage(name);
                                    shotRequested = true;
                                }),
                                waitMs(feedDurationMs),
                                instant(() -> shotRequested = false)),
                        instant(() -> RobotLog.ii(LOG_TAG,
                                "Skipped %s: Hive side confirmed=%s, flywheel=%.0f ticks/s",
                                name, hiveTargetConfirmed, flywheelVelocity)))
        );
    }

    private Command driveAndWait(String name, Path path) {
        return sequential(
                instant(() -> setStage(name)),
                follow(follower, path),
                waitUntil(this::pathSettled)
        );
    }

    private boolean pathSettled() {
        return !follower.following() && !follower.isBusy();
    }

    private Command driveToFinalShot() {
        Path path = Paths.line(FLOWER_EXIT, FINAL_SHOOTING_SPOT)
                .linear(FLOWER_EXIT, FINAL_SHOOTING_SPOT);
        return sequential(
                instant(() -> {
                    setStage("Shooting pos 2");
                    loaderLeft.setPosition(LOADER_DRIVE);
                    follower.follow(path);
                }),
                parallel(
                        sequential(waitUntil(this::pathSettled), waitMs(2000)),
                        sequential(
                                waitUntil(() -> pathSettled() || follower.completion() >= 0.5),
                                shoot("Final shot (flower pickup)", FINAL_FEED_DURATION_MS))
                )
        );
    }

    private Command autoRoutine() {
        return sequential(
                instant(() -> setStage("Flywheel spin-up")),
                waitMs(INITIAL_SPINUP_MS),
                shoot("First shot (preloads)", FEED_DURATION_MS),
                instant(() -> setStage("Close blocker before wall pickup")),
                waitMs(BLOCKER_SETTLE_MS),
                instant(() -> intakeRunning = true),
                driveAndWait("Wall pickup", Paths.line(START, WALL_PICKUP).linear(START, WALL_PICKUP)),
                waitMs(1500),
                // Keep the chassis square to the wall until it has room to turn.
                driveAndWait("First return", Paths.line(WALL_PICKUP, FIRST_RETURN)
                        .heading(Interpolator.piecewise()
                                .until(WALL_RETURN_TURN_START, Interpolator.constant(WALL_PICKUP))
                                .until(1.0, Interpolator.linear(WALL_PICKUP, FIRST_RETURN)))),
                instant(() -> secondShotActive = true),
                waitMs(2000),
                shoot("Second shot (wall pickup)", FEED_DURATION_MS),
                instant(() -> {
                    secondShotActive = false;
                    targetAudience = false;
                }),
                driveAndWait("Switch sides", Paths.line(FIRST_RETURN, FAR_SIDE).linear(FIRST_RETURN, FAR_SIDE)),
                waitMs(500),
                driveAndWait("Align with flower",
                        Paths.line(FAR_SIDE, FLOWER_ALIGNMENT).linear(FAR_SIDE, FLOWER_ALIGNMENT)),
                instant(() -> {
                    setStage("Lower matchloader");
                    loaderLeft.setPosition(LOADER_DOWN);
                }),
                waitMs(1000),
                driveAndWait("Intake flower", Paths.line(FLOWER_ALIGNMENT, FLOWER)
                        .linear(FLOWER_ALIGNMENT, FLOWER)
                        .with(Constants.foresightConfig.maxVelocityConstraint.at(FLOWER_APPROACH_SPEED_IN_PER_SEC))),
                instant(() -> setStage("Collect at flower")),
                waitMs(3000),
                // Back out diagonally without turning the loader into the flower.
                driveAndWait("Reverse from flower", Paths.line(FLOWER, FLOWER_EXIT).constant(FLOWER)),
                waitMs(200),
                driveToFinalShot(),
                instant(this::stopScoring),
                driveAndWait("Park", Paths.line(FINAL_SHOOTING_SPOT, PARK).linear(FINAL_SHOOTING_SPOT, PARK))
        );
    }
}
