package org.firstinspires.ftc.teamcode.pedro.auto.autoNew;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.auto.AutoDrive;
import org.firstinspires.ftc.teamcode.pedro.subsystem.intake;
import org.firstinspires.ftc.teamcode.pedro.subsystem.loader;
// import org.firstinspires.ftc.teamcode.pedro.subsystem.nectarSensors;
import org.firstinspires.ftc.teamcode.pedro.subsystem.turret;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;


public class USELESS extends OpMode {
    protected static final long INITIAL_SHOT_READY_TIMEOUT_MS = 2500;
    private static final long SHOT_READY_TIMEOUT_MS = 750;
    protected static final long SHOT_DURATION_MS = 1500;
    protected static final long FINAL_SHOT_DURATION_MS = 2500;
    private static final long AUDIENCE_EXTRA_SHOT_MS = 1000;
    private static final long TURN_TIMEOUT_MS = 1500;
    private static final double HEADING_TOLERANCE = Math.toRadians(8);

    protected Follower follower;
    private Command routine;
    private final intake intake = new intake();
    private final loader matchLoader = new loader();
    // private final nectarSensors nectar = new nectarSensors();
    private final turret turret = new turret();
    private boolean intakeRunning;
    private boolean shotRequested;
    private boolean shotFed;
    private boolean hiveTargetConfirmed;
    private double flywheelVelocity;
    private boolean feeding;
    private boolean scoringStopped;
    private boolean watchForTippedCell;
    private Pose earlyParkStart;
    private String stage = "INIT";
    private String matchLoaderTarget;
    private final String alliance;
    private final String logTag;
    private final Pose start;
    private final Pose garden;
    private final Pose backShoot;
    private final Pose goToFlower;
    private final Pose getFlower;
    private final Pose back;
    private final Pose backShoot2;
    private final Pose park;
    private final Pose parkControl1;

    public USELESS() {
        this(Constants.colorRight, Pose.zero());
    }

    protected USELESS(String alliance, Pose fieldTransform) {
        this(alliance, fieldTransform, new Pose(31.5, 6.5, Math.PI));
    }

    protected USELESS(String alliance, Pose fieldTransform, Pose redStart) {
        this.alliance = alliance;
        logTag = getClass().getSimpleName();
        PoseFactory degrees = PoseFactory.degrees();
        start = fieldTransform.compose(redStart);
        garden = fieldTransform.compose(degrees.of(10, 6.5, 180));
        backShoot = fieldTransform.compose(degrees.of(55, 7, -179.3489));
        goToFlower = fieldTransform.compose(degrees.of(23, 46.5, 180));
        getFlower = fieldTransform.compose(degrees.of(12, 46.5, 180));
        back = goToFlower;
        backShoot2 = fieldTransform.compose(degrees.of(55, 7, 180));
        park = fieldTransform.compose(degrees.of(8, 100, 270));
        parkControl1 = fieldTransform.compose(degrees.of(27.6, 35.8, 0));

    }

    public Path garden() {
        return Paths.line(start, garden).linear(start, garden);
    }

    public Path backShoot() {
        return Paths.line(garden, backShoot).linear(garden, backShoot);
    }

    public Path goToFlower() {
        return Paths.line(backShoot, goToFlower).linear(backShoot, goToFlower);
    }

    public Path getFlower() {
        return Paths.line(goToFlower, getFlower).tangent();
    }

    public Path back() {
        return Paths.line(getFlower, back).reverseTangent();
    }

    public Path backShoot2() {
        return Paths.line(back, backShoot2).linear(back, backShoot2);
    }

    public Path park() {
        return audienceParkFrom(backShoot2);
    }

    private Path audienceParkFrom(Pose parkStart) {
        return Paths.curve(parkStart, parkControl1, park).linear(parkStart, park);
    }

    protected final Command drivePath(String name, Path path) {
        return sequential(instant(() -> setStage(name)), AutoDrive.follow(follower, path));
    }

    protected final boolean atHeading(double heading) {
        double error = Math.IEEEremainder(heading - follower.pose().heading(), 2 * Math.PI);
        return Math.abs(error) <= HEADING_TOLERANCE;
    }

    protected final Command turnTo(String stage, double heading) {
        return sequential(
                instant(() -> {
                    setStage(stage);
                    follower.hold(follower.pose().withHeading(heading));
                }),
                race(waitUntil(() -> atHeading(heading)), waitMs(TURN_TIMEOUT_MS))
        );
    }

    protected final void setStage(String stage) {
        this.stage = stage;
        RobotLog.ii(logTag, "%s at %s", stage, follower.pose());
    }

    private void setFeeding(boolean feeding) {
        turret.moveBlocker(feeding ? "open" : "close");
        intake.setFeederPower(feeding ? 1 : 0);
        this.feeding = feeding;
        shotFed |= feeding;
    }

    protected boolean targetsRedRouteAudienceSide() {
        return true;
    }

    private boolean targetsPhysicalAudienceSide() {
        return targetsRedRouteAudienceSide() != Constants.colorLeft.equals(alliance);
    }

    protected final boolean isHiveTargetConfirmed() {
        return hiveTargetConfirmed;
    }

    protected final boolean isTargetHiveCellTipped() {
        return turret.isHiveCellTipped(targetsPhysicalAudienceSide());
    }

    protected final boolean lastShotFed() {
        return shotFed;
    }

    protected boolean canShootAtHive() {
        return isHiveTargetConfirmed();
    }

    protected double flywheelTargetTps(Pose fieldPose) {
        return Constants.flywheelTargetTps(fieldPose);
    }

    private boolean shotReady() {
        return canShootAtHive() && flywheelVelocity >= Constants.FLYWHEEL_MIN_FEED_TPS;
    }

    protected final Command shoot(String name, long readyTimeoutMs, long feedDurationMs) {
        return sequential(
                instant(() -> {
                    setStage(name + " setup");
                    shotFed = false;
                }),
                race(waitUntil(this::shotReady), waitMs(readyTimeoutMs)),
                conditional(this::shotReady,
                        sequential(
                                instant(() -> {
                                    setStage(name);
                                    shotRequested = true;
                                }),
                                waitMs(feedDurationMs),
                                instant(() -> shotRequested = false)),
                        instant(() -> RobotLog.ii(logTag,
                                "Skipped %s: target qualified=%s, flywheel=%.0f ticks/s",
                                name, canShootAtHive(), flywheelVelocity)))
        );
    }

    protected final void setLoaderPosition(String position) {
        matchLoader.position(position);
        matchLoaderTarget = position;
        RobotLog.ii(logTag, "Matchloader %s: left=%.2f, right=%.2f",
                position, matchLoader.loaderLeft.getPosition(), matchLoader.loaderRight.getPosition());
    }

    private void reportMatchLoader() {
        telemetry.addData("Matchloader target", "%s (left %.2f, right %.2f)",
                matchLoaderTarget, matchLoader.loaderLeft.getPosition(), matchLoader.loaderRight.getPosition());
    }

    protected final void stopScoring() {
        if (scoringStopped) {
            return;
        }
        scoringStopped = true;
        shotRequested = false;
        setFeeding(false);
        intake.stop();
        turret.setFlywheelVelocity(0);
        turret.stopTracking();
    }

    protected final void startIntake() {
        intakeRunning = true;
    }

    protected Command autoRoutine() {
        return finishWithPark(race(waitUntil(this::detectTippedCell),
                scoringRoute(AUDIENCE_EXTRA_SHOT_MS)));
    }

    private boolean detectTippedCell() {
        if (watchForTippedCell && isTargetHiveCellTipped()) {
            earlyParkStart = follower.pose();
            return true;
        }
        return false;
    }

    protected final Command scoringRoute(long extraShotMs) {
        return sequential(
                instant(() -> setStage("Flywheel spin-up")),
                shoot("First shot", INITIAL_SHOT_READY_TIMEOUT_MS, SHOT_DURATION_MS + extraShotMs),
                instant(this::startIntake),
                drivePath("Garden", garden()),
                instant(() -> setStage("Wait at garden")),
                waitMs(750),
                instant(() -> watchForTippedCell = true),
                drivePath("Back to shoot", backShoot()),
                instant(() -> setStage("Wait at shooting position")),
                waitMs(2000),
                shoot("Second shot", SHOT_READY_TIMEOUT_MS, SHOT_DURATION_MS + extraShotMs),
                instant(() -> watchForTippedCell = false),
                drivePath("Go to flower", goToFlower()),
                instant(() -> setLoaderPosition("down")),
                waitMs(500),
                drivePath("Intake flower", getFlower()),
                waitMs(2000),
                drivePath("Back out of flower", back()),
                instant(() -> setLoaderPosition("drive")),
                instant(() -> watchForTippedCell = true),
                drivePath("Back to shooting position", backShoot2()),
                shoot("Final shot", SHOT_READY_TIMEOUT_MS, FINAL_SHOT_DURATION_MS + extraShotMs)
        );
    }

    protected final Command finishWithPark(Command scoring) {
        return sequential(
                scoring,
                instant(this::stopScoring),
                lazy(() -> earlyParkStart == null
                        ? drivePath("Park", park())
                        : drivePath("Cell tipped: park", audienceParkFrom(earlyParkStart)))
        );
    }

    @Override
    public void init() {
        Constants.selectedTeam = alliance;
        Scheduler.reset();
        matchLoader.init(hardwareMap);
        matchLoaderTarget = "stowed";
        intake.init(hardwareMap);
        turret.init(hardwareMap);
        // nectar.init(hardwareMap);
        intake.stop();
        setFeeding(false);
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
    }

    @Override
    public void init_loop() {
        follower.localizer.update();
        boolean audienceSide = targetsPhysicalAudienceSide();
        turret.aimAtHive(start, audienceSide, telemetry);
        turret.trackHive(follower.pose(), telemetry, audienceSide);
        telemetry.addData("Auto start (in, deg)", "%.1f, %.1f, %.1f",
                start.x(), start.y(), Math.toDegrees(start.heading()));
        telemetry.addData("Hive target", "%s / %s", alliance, audienceSide ? "Audience" : "Scorer table");
        reportMatchLoader();
        telemetry.update();
    }

    @Override
    public void start() {
        setLoaderPosition("drive");
        Constants.setTeleOpAutoAlliance(alliance);
        routine = autoRoutine();
        schedule(routine);
    }

    @Override
    public void loop() {
        follower.update();
        Pose fieldPose = follower.pose();
        if (!scoringStopped) {
            boolean audienceSide = targetsPhysicalAudienceSide();
            double flywheelTarget = flywheelTargetTps(fieldPose);
            turret.setFlywheelVelocity(flywheelTarget);
            telemetry.addData("Flywheel target (ticks/s)", "%.0f", flywheelTarget);
            turret.aimAtHive(fieldPose, audienceSide, telemetry);
            flywheelVelocity = turret.getFlywheelVelocity();
            hiveTargetConfirmed = turret.trackHive(fieldPose, telemetry, audienceSide);
        }
        Scheduler.execute();
        if (!scoringStopped) {
            boolean canFeed = shotRequested && canShootAtHive();
            if (shotRequested) {
                telemetry.addData("Shot", canFeed ? "Feeding" : "Paused: shot conditions lost");
            }
            if (canFeed != feeding) {
                setFeeding(canFeed);
                RobotLog.ii(logTag, "Blocker %s during %s; Hive target confirmed=%s",
                        canFeed ? "open" : "closed", stage, hiveTargetConfirmed);
            }
            intake.setPowerGradual(intakeRunning || canFeed ? 1 : 0);
        }
        if (!Scheduler.isScheduled(routine)) {
            requestOpModeStop();
        }

        telemetry.addData("X", fieldPose.x());
        telemetry.addData("Y", fieldPose.y());
        telemetry.addData("Heading", Math.toDegrees(fieldPose.heading()));
        if (!scoringStopped) {
            telemetry.addData("Flywheel (ticks/s)", "%.0f", flywheelVelocity);
        }
        telemetry.addData("Stage", stage);
        reportMatchLoader();
        telemetry.addData("Follower", "%s, busy=%s", follower.mode(), follower.isBusy());
        if (follower.following()) {
            telemetry.addData("Path", "%.0f%%, %.1f in to end",
                    100 * follower.parametricCompletion(), follower.distanceToEndpoint());
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        if (follower != null) {
            RobotLog.ii(logTag, "Stopped during %s at %s", stage, follower.pose());
            follower.stop();
            follower.drivetrain.stop(true);
            stopScoring();
        }
    }
}
