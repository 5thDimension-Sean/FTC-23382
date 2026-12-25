package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.config.Modifier;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.RobotLog;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.pedro.GardenTestSequence.Stage;
import org.firstinspires.ftc.teamcode.pedro.subsystem.intake;
import org.firstinspires.ftc.teamcode.pedro.subsystem.ChainMatchloader;
import org.firstinspires.ftc.teamcode.pedro.subsystem.turret;

@Autonomous(name = "Red 3 tip Nectar", group = "Test", preselectTeleOp = "23382 Teleop")
public final class Red3TipNectar extends OpMode {
    private static final Pose HOME = new Pose(31.5, 6.5, Math.PI);
    private static final double PRELOAD_LEFT_DEG = 6.0;
    // From behind the turret, -1.75 degrees is about one inch right at 32.7 inches.
    private static final double GARDEN_AIM_DEG = -1.75;
    private final turret gun = new turret();
    private final intake roller = new intake();
    private final ChainMatchloader matchLoader = new ChainMatchloader();
    private final AimField aimField = new AimField();
    private Follower drive;
    private GoBildaPinpointDriver pinpoint;
    private static final Pose RED_PARK = new Pose(11, 110, Math.PI / 2);
    private final NectarControl sensors = new NectarControl();
    private long nextBattery;
    private double volts = Double.NaN, appliedF = Constants.TURRET_FLYWHEEL_KF;
    private Path exitFlower, park;
    private Path garden, backUp, reenter, cross, flower, flowerBack, flowerReturn;
    private boolean retryEnabled;
    private long nextSample, nextAimLog;
    private long nextShotLog, nextDriveLog;
    private int preloadTrimTps = -30;
    private GardenTestSequence test;
    private boolean initialized, stopped;
    private double target;
    private final NectarAim tableAim = new NectarAim();
    private boolean wasReady, testingLoader;

    @Override public void init() {
        Constants.selectedTeam = Constants.colorRight;
        Scheduler.reset();
        matchLoader.init(hardwareMap);
        roller.init(hardwareMap);
        gun.init(hardwareMap);
        initialized = true;
        roller.stop();
        gun.moveBlocker("close");
        gun.setFlywheelVelocity(0);
        drive = Constants.create(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        drive.setPose(HOME);
        drive.update();
        target = Constants.flywheelTargetTps(HOME) + preloadTrimTps;
        Path[] route = AutoPaths.RED.nectar3Tip(HOME);
        // Pedro 3.0.2 limits acceleration from measured speed each loop. At rest
        // that can repeatedly request less than breakaway power. Cap speed instead.
        garden = route[0];
        cross = route[1].with(Constants.foresightConfig.maxPathSpeed.at(1.0));
        flower = route[2]; // Forward speed is capped per update, including the return.
        Pose pickup = garden.endPose();
        Pose retreat = new Pose(pickup.x() + 4, pickup.y(), Math.PI);
        backUp = Paths.line(pickup, retreat).constant(Math.PI)
                .with(Constants.foresightConfig.maxPathSpeed.at(.30));
        reenter = Paths.line(retreat, pickup).constant(Math.PI)
                .with(Constants.foresightConfig.maxPathSpeed.at(.22));
        retryEnabled = GardenTestSequence.DEFAULT_RETRY_ENABLED;
    }

    private void aim(Pose pose) {
        gun.trackHive(drive.pose(), telemetry, true);
        gun.aimAtHive(pose, true, PRELOAD_LEFT_DEG, telemetry);
        aimField.update(pose, Constants.turretPivot(pose), Constants.hiveCellTarget(true, false), gun.tagConfirmed());
    }

    @Override public void init_loop() {
        if (gamepad1.aWasPressed()) retryEnabled = !retryEnabled;
        int step = (gamepad1.dpadUpWasPressed() ? 1 : 0) - (gamepad1.dpadDownWasPressed() ? 1 : 0);
        preloadTrimTps = Math.max(-100, Math.min(0, preloadTrimTps + 20 * step));
        target = Constants.flywheelTargetTps(HOME) + preloadTrimTps;
        telemetry.addData("Preload G1 D-pad up/down", "%.0f TPS (%+d trim)", target, preloadTrimTps);
        telemetry.addData("G1 A garden retry", retryEnabled ? "One 4 in retry at 30% back / 22% in on light or partial load" : "Log only");
        drive.localizer.update();
        aim(HOME);
        telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
        telemetry.addData("Red corner start", HOME);
        if (gamepad1.x != testingLoader) {
            testingLoader = gamepad1.x;
            if (testingLoader) matchLoader.down();
            else matchLoader.stow();
            RobotLog.ii("Red3Test", "INIT loader command=%.4f port=%d pwm=%b",
                    matchLoader.position(), matchLoader.port(), matchLoader.pwmEnabled());
        }
        telemetry.addData("Loader test: hold G1 X down, release to stow", "command %.4f / port %d",
                matchLoader.position(), matchLoader.port());
        telemetry.addData("Pose", drive.pose());
        telemetry.addLine("2+2 > garden 40% to 22% > loader down mid-cross > 2+2 > flower retry > 2+2 > red park");
    }

    @Override public void start() {
        Constants.setTeleOpAutoAlliance(Constants.colorRight);
        matchLoader.drive();
        test = new GardenTestSequence(System.nanoTime(), retryEnabled, Constants.FLYWHEEL_MIN_FEED_TPS);
        resetRuntime();
    }

    private static double headingErrorDeg(Pose pose, Pose goal) {
        return Math.toDegrees(Math.IEEEremainder(pose.heading() - goal.heading(), 2 * Math.PI));
    }

    private boolean near(Pose pose, Pose goal) {
        return test.nearGoal(Math.hypot(pose.x() - goal.x(), pose.y() - goal.y()), headingErrorDeg(pose, goal));
    }

    private Path pathFor(Stage stage) {
        switch (stage) {
            case GARDEN: return garden;
            case BACK_UP: return backUp;
            case REENTER: return reenter;
            case CROSS: return cross;
            case FLOWER_IN: return flower;
            case FLOWER_BACK: return flowerBack;
            case FLOWER_RETURN: return flowerReturn;
            case EXIT_FLOWER: return exitFlower;
            case PARK: return park;
            default: return null;
        }
    }

    private void samplePickup(long now) {
        if (now < nextSample) return;
        nextSample = now + 55_000_000L;
        roller.sampleForwardCurrent(now);
        roller.sampleVelocityNow(now);
        double left = roller.leftCurrentAmps(), right = roller.rightCurrentAmps();
        double l = roller.leftTicksPerSecond(), r = roller.rightTicksPerSecond();
        long age = roller.currentSampleAgeMs();
        if (age >= 0 && age < 80) test.observe(now, left, right, l, r);
        RobotLog.ii(test.loaderDown() ? "FlowerLoad" : "GardenLoad", "t=%.3f left=%.2f right=%.2f tps=%.0f/%.0f age=%d light=%b partial=%b empty=%b",
                getRuntime(), left, right, l, r, age, test.lightLoad(now), test.possiblePartial(now), test.likelyEmpty(now));
    }

    // The red table opening is behind the chassis at the end of the approach.
    // Track it from the actual pivot, without motion lead or a fallback to the opposite row.
    private boolean aimFar(Pose pose, long now) {
        Pose pivot = Constants.turretPivot(pose);
        Pose cell = Constants.hiveCellTarget(false, false);
        double range = Math.hypot(cell.x() - pivot.x(), cell.y() - pivot.y());
        Pose goal = cell;
        gun.selectAudience(pose, telemetry, false, Constants.colorRight, now);
        boolean upright = gun.tagConfirmed() && gun.isHiveCellUpright(false) && !gun.isHiveCellTipped(false);
        Velocity v = drive.velocity();
        boolean still = Math.hypot(v.vx, v.vy) < 2 && Math.abs(v.omega) < Math.toRadians(4);
        // Sample before issuing a new servo command. The lens turns with the turret.
        boolean preparing = test.stage() == Stage.FLOWER_FINISH;
        boolean acquiring = preparing || (test.pulses() == 0 && !test.open()) || test.reacquireTags(now);
        if (acquiring && tableAim.canSample(still && upright, gun.commandedAngleDegrees(), now)) {
            gun.observeRedTable(tableAim, pivot, goal, now);
        }
        double bearing = Math.atan2(goal.y() - pivot.y(), goal.x() - pivot.x());
        double angle = Math.toDegrees(Math.IEEEremainder(bearing - pivot.heading(), 2 * Math.PI)) + tableAim.trim();
        gun.aimAtPointFromPivot(pivot, goal, tableAim.trim(), 0, telemetry);
        aimField.update(pose, pivot, goal, upright);
        double error = Math.IEEEremainder(angle - gun.commandedAngleDegrees(), 360);
        target = test.stage() == Stage.FAR_SHOT
                ? GardenTestSequence.gardenShotTps(range, pose.x(), pose.y())
                : GardenTestSequence.flowerShotTps(range, pose.x(), pose.y());
        boolean flowerVolley = test.stage() == Stage.FLOWER_SHOT;
        boolean onTarget = near(pose, (preparing || flowerVolley) ? flower.endPose() : cross.endPose())
                && still && Math.abs(error) <= 1;
        boolean live = upright && (!acquiring || tableAim.settled(now));
        boolean aligned = flowerVolley
                ? tableAim.flowerAim(now, live, gun.hiveObservationMissing() && !gun.isHiveCellTipped(false),
                        onTarget, gun.commandedAngleDegrees(), test.pulses(), test.open())
                : onTarget && live;
        if (aligned && !live) telemetry.addLine("Flower: holding last confirmed aim");
        telemetry.addData("Table shot", "%.2f in / %+.1f deg / %.0f TPS", range, angle, target);
        telemetry.addData("Red tag error / trim", "%.1f / %+.1f deg", tableAim.residual(), tableAim.trim());
        telemetry.addData("Table aim", "upright=%b still=%b command error=%.1f", upright, still, error);
        if (now >= nextAimLog || (test.open() && !aligned)) {
            nextAimLog = now + 100_000_000L;
            RobotLog.ii("Red3Test", "far pose=%s range=%.2f angle=%.1f command=%.1f tagTrim=%.2f tagError=%.2f TPS=%.0f/%.0f upright=%b still=%b pulses=%d confirmed=%b error=%.2f held=%b",
                    pose, range, angle, gun.commandedAngleDegrees(), tableAim.trim(), tableAim.residual(), gun.getFlywheelVelocity(), target, upright, still, test.pulses(), gun.tagConfirmed(), error, aligned && !live);
        }
        return aligned;
    }

    private void battery(long now, Stage stage) {
        if (now >= nextBattery) {
            nextBattery = now + 150_000_000L;
            volts = Double.NaN;
            for (VoltageSensor sensor : hardwareMap.voltageSensor) {
                double v = sensor.getVoltage();
                if (v >= 8 && v <= 16 && (!Double.isFinite(volts) || v < volts)) volts = v;
            }
            sensors.sampleBattery(volts);
        }
        // Compensate both table volleys, including their closed-gate spin-up.
        double nominal = Constants.TURRET_FLYWHEEL_KF;
        boolean table = stage == Stage.FAR_SHOT || stage == Stage.FLOWER_SHOT
                || stage == Stage.FAR_CLEAR || stage == Stage.FLOWER_CLEAR || test.preSpinTps() > 0;
        double desired = table ? sensors.feedforward(nominal) : nominal;
        if (!test.open() && (Math.abs(desired - appliedF) >= .15 || (desired == nominal && appliedF != nominal))) {
            gun.setAutoFlywheelFeedforward(desired);
            appliedF = desired;
        }
        telemetry.addData("Battery / flywheel F", "%.2f V / %.2f", volts, appliedF);
    }

    @Override public void loop() {
        Stage before = test.stage();
        if (before == Stage.STOPPED) {
            telemetry.addData("Stopped", test.reason());
            return;
        }
        Path path = pathFor(before);
        boolean moving = path != null;
        double speedCap = 0;
        boolean paused = sensors.paused();
        if (paused) drive.localizer.update();
        else if (before == Stage.GARDEN || before == Stage.FLOWER_IN || before == Stage.FLOWER_RETURN) {
            Pose current = drive.pose();
            Pose end = path.endPose();
            double dx = end.x() - current.x(), dy = end.y() - current.y();
            speedCap = before == Stage.GARDEN ? GardenTestSequence.gardenSpeed(Math.hypot(dx, dy))
                    : test.flowerSpeed(System.nanoTime(), dy, dx, headingErrorDeg(current, end));
            Modifier cap = Constants.foresightConfig.maxPathSpeed.at(speedCap);
            cap.apply();
            try { drive.update(); } finally { cap.revert(); }
        } else if (moving) drive.update();
        else drive.localizer.update();
        Pose pose = drive.pose();
        GoBildaPinpointDriver.DeviceStatus device = pinpoint.getDeviceStatus();
        boolean ready = device == GoBildaPinpointDriver.DeviceStatus.READY
                && Double.isFinite(pose.x() + pose.y() + pose.heading());
        if (ready != wasReady) {
            RobotLog.ii("Red3Test", "stage=%s pinpoint=%s ready=%b pose=%s", before, device, ready, pose);
            wasReady = ready;
            if (!ready) tableAim.reset(before == Stage.FAR_SHOT ? GARDEN_AIM_DEG : 0);
        }
        long nowNs = System.nanoTime();
        boolean flowerLeg = before == Stage.FLOWER_IN || before == Stage.FLOWER_BACK
                || before == Stage.FLOWER_RETURN;
        boolean recoverable = flowerLeg || before == Stage.FLOWER_FINISH || before == Stage.FLOWER_COLLECT
                || before == Stage.FAR_CLEAR || before == Stage.CLEAR_SHOT || before == Stage.FLOWER_CLEAR
                || before == Stage.EXIT_FLOWER || before == Stage.PARK;
        if (recoverable && (paused || (!ready && device == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ))) {
            Velocity v = drive.velocity();
            if (sensors.waitForPose(nowNs, ready, Math.hypot(v.vx, v.vy) < 2 && Math.abs(v.omega) < Math.toRadians(4))) {
                if (!paused) {
                    drive.stop();
                    drive.drivetrain.stop(true);
                    roller.stop();
                    gun.moveBlocker("close");
                    gun.setFlywheelVelocity(0);
                }
                telemetry.addData("Braked for Pinpoint", device);
                if (sensors.expired(nowNs) || getRuntime() >= 29.5) {
                    test.stop("Pinpoint recovery deadline");
                    RobotLog.ww("Red3Test", "%s", test.reason());
                    stopOutputs();
                }
                return;
            }
            RobotLog.ii("Red3Test", "Pinpoint recovered %s pose=%s", before, pose);
            if (moving && !near(pose, path.endPose())) {
                Pose end = path.endPose();
                if (Math.abs(headingErrorDeg(pose, end)) > 8 || Math.hypot(end.x()-pose.x(), end.y()-pose.y())
                        > (before == Stage.PARK ? 42 : 10)) {
                    test.stop("unexpected pose after Pinpoint recovery");
                    stopOutputs();
                    return;
                }
                drive.follow(Paths.line(pose, end).constant(Math.PI / 2)
                        .with(Constants.foresightConfig.maxPathSpeed.at(before == Stage.PARK ? 1.0 : .20)));
            }
        }
        if (moving && System.nanoTime() >= nextDriveLog) {
            nextDriveLog = System.nanoTime() + 200_000_000L;
            RobotLog.ii("Red3Drive", "t=%.3f stage=%s pose=%s remaining=%.2f busy=%b loopCap=%s drive=%s",
                    getRuntime(), before, pose, Math.hypot(path.endPose().x() - pose.x(), path.endPose().y() - pose.y()),
                    drive.isBusy(), speedCap > 0 ? Double.toString(speedCap) : "path", drive.drivetrain.debug());
        }
        double speed = gun.getFlywheelVelocity();
        if (before == Stage.COLLECT || before == Stage.FLOWER_COLLECT || before == Stage.FLOWER_FINISH) samplePickup(System.nanoTime());
        if (getRuntime() >= 29.5) test.stop("auto deadline");
        double headingError = Math.toDegrees(Math.IEEEremainder(pose.heading() - HOME.heading(), 2 * Math.PI));
        boolean aligned = (before == Stage.FAR_SHOT || before == Stage.FLOWER_FINISH || before == Stage.FLOWER_SHOT)
                ? ready && aimFar(pose, System.nanoTime()) : Math.abs(headingError) <= 8;
        // Check the starting location before authorizing the route.
        if (before == Stage.WAIT_PINPOINT) aligned &= Math.hypot(pose.x()-HOME.x(), pose.y()-HOME.y()) <= 1.25;
        if (before == Stage.PRELOAD && ready) {
            target = Constants.flywheelTargetTps(pose) + preloadTrimTps;
            aim(pose);
            Velocity v = drive.velocity();
            if (!test.open()) aligned &= near(pose, HOME) && Math.hypot(v.vx, v.vy) < 2
                    && Math.abs(v.omega) < Math.toRadians(4) && gun.isHiveCellUpright(true)
                    && !gun.isHiveCellTipped(true);
        }
        boolean wasOpen = test.open();
        boolean wasDown = test.loaderDown();
        if (before == Stage.CROSS && ready && drive.isBusy()) {
            test.crossingPosition(pose.y(), garden.endPose().y(), cross.endPose().y());
        }
        Path goalPath = path;
        if (before == Stage.FAR_SHOT || before == Stage.FAR_CLEAR) goalPath = cross;
        if (before == Stage.FLOWER_COLLECT || before == Stage.FLOWER_FINISH
                || before == Stage.FLOWER_SHOT) goalPath = flower;
        long sampleTime = System.nanoTime();
        boolean atGoal = goalPath != null && near(pose, goalPath.endPose());
        boolean done = false;
        if (moving && ready && test.stage() != Stage.STOPPED) {
            Pose end = path.endPose();
            double miss = Math.hypot(end.x() - pose.x(), end.y() - pose.y());
            double turn = headingErrorDeg(pose, end);
            boolean correcting = test.correcting();
            // A cancelled follower cannot tell us whether the interrupted path finished.
            done = (paused && atGoal) || test.endpointDone(sampleTime, paused || drive.isBusy(), miss, turn);
            if (!correcting && test.correcting()) {
                RobotLog.ii("Red3Test", "Pedro correction %s miss=%.3f heading=%.2f", before, miss, turn);
                drive.hold(end);
            }
            if (test.correcting()) telemetry.addData("Pedro correction", "%.2f in / %.1f deg", miss, turn);
            if (done) RobotLog.ii("Red3Test", "endpoint %s miss=%.3f heading=%.2f corrected=%b accepted=%b",
                    before, miss, turn, test.correcting(), atGoal);
        }
        if (ready && !done && flowerLeg) {
            Velocity v = drive.velocity();
            Pose end = path.endPose();
            double distance = Math.hypot(end.x() - pose.x(), end.y() - pose.y());
            done = test.settledFlower(sampleTime, atGoal ? distance : Double.POSITIVE_INFINITY,
                    Math.hypot(v.vx, v.vy), Math.toDegrees(v.omega));
            if (done) RobotLog.ii("Red3Test", "settled %s while busy remaining=%.2f", before, distance);
        }
        test.flowerVoltage(volts);
        test.update(sampleTime, ready, aligned, target, speed, done, atGoal);
        Stage stage = test.stage();
        if (stage != before) RobotLog.ii("Red3Test", "%s -> %s pose=%s pulses=%d %s",
                before, stage, pose, test.pulses(), test.reason());
        if (stage == Stage.STOPPED) {
            stopOutputs();
            telemetry.addData("Stopped", test.reason());
            return;
        }
        if (wasDown && !test.loaderDown()) matchLoader.drive();
        if (!wasDown && test.loaderDown()) {
            matchLoader.down();
            RobotLog.ii("Red3Test", "loader down during CROSS command=%.4f port=%d pwm=%b pose=%s toShot=%.2f",
                    matchLoader.position(), matchLoader.port(), matchLoader.pwmEnabled(), pose,
                    Math.hypot(pose.x()-cross.endPose().x(), pose.y()-cross.endPose().y()));
        }
        if (stage != before) {
            if (!done && flowerLeg) {
                RobotLog.ii("Red3Test", "flower timeout recovery %s -> %s pose=%s", before, stage, pose);
            }
            // Use the measured contact point instead of assuming the drive reached Y=128.
            if (stage == Stage.EXIT_FLOWER) {
                // Retract the loader only after reversing clear of the flower.
                Pose clear = new Pose(pose.x(), pose.y() - 8, Math.PI / 2);
                exitFlower = Paths.line(pose, clear).constant(Math.PI / 2)
                        .with(Constants.foresightConfig.maxPathSpeed.at(.40));
            } else if (stage == Stage.PARK) {
                park = Paths.line(pose, RED_PARK).constant(Math.PI / 2)
                        .with(Constants.foresightConfig.maxPathSpeed.at(1.0));
            } else if (stage == Stage.FLOWER_BACK) {
                Pose pullback = new Pose(pose.x(), pose.y() - 3, Math.PI / 2);
                flowerBack = Paths.line(pose, pullback).constant(Math.PI / 2)
                        .with(Constants.foresightConfig.maxPathSpeed.at(.20));
            } else if (stage == Stage.FLOWER_RETURN) {
                flowerReturn = Paths.line(pose, flower.endPose()).constant(Math.PI / 2);
            }
            if (stage == Stage.FLOWER_COLLECT || stage == Stage.FLOWER_FINISH) {
                RobotLog.ii("Red3Test", "loader hold command=%.4f pwm=%b", matchLoader.position(), matchLoader.pwmEnabled());
            }
            if (stage == Stage.FAR_SHOT || stage == Stage.FLOWER_FINISH) {
                tableAim.reset(stage == Stage.FAR_SHOT ? GARDEN_AIM_DEG : 0);
            }
            if (stage == Stage.COLLECT || stage == Stage.FAR_SHOT || stage == Stage.FLOWER_COLLECT
                    || stage == Stage.FLOWER_FINISH) {
                drive.stop();
                drive.drivetrain.stop(true);
                if (stage == Stage.FAR_SHOT) {
                    target = test.feedFloor();
                    gun.pauseTargeting();
                }
            } else if (pathFor(stage) != null) drive.follow(pathFor(stage));
        }
        boolean preload = stage == Stage.PRELOAD || stage == Stage.CLEAR_SHOT;
        if (preload) {
            if (before != Stage.PRELOAD) aim(pose);
            if (!wasOpen && test.open()) {
                RobotLog.ii("Red3Preload", "ball=%d pose=%s turretCmd=%.2f trim=%.1f upright=%b actual=%.0f target=%.0f",
                        test.pulses()+1, pose, gun.commandedAngleDegrees(), PRELOAD_LEFT_DEG,
                        gun.isHiveCellUpright(true), speed, target);
            }
        }
        boolean far = stage == Stage.FAR_SHOT || stage == Stage.FAR_CLEAR;
        boolean flowerShot = stage == Stage.FLOWER_SHOT || stage == Stage.FLOWER_CLEAR;
        double wheelCommand = preload || far || flowerShot
                ? test.wheelCommand(target, speed) : test.preSpinTps();
        battery(nowNs, stage);
        gun.setFlywheelVelocity(wheelCommand);
        gun.moveBlocker(test.open() ? "open" : "close");
        if (preload || far || flowerShot || test.preSpinTps() > 0) {
            telemetry.addData("Feed check", "%s / minimum %.0f TPS", test.status(), test.feedFloor());
            if (preload) telemetry.addData("Start heading error", "%+.1f deg / +/-8", headingError);
            long now = System.nanoTime();
            if (now >= nextShotLog || wasOpen != test.open() || stage != before) {
                nextShotLog = now + 100_000_000L;
                RobotLog.ii("Red3Test", "t=%.3f stage=%s actual=%.0f target=%.0f setpoint=%.0f minimum=%.0f aligned=%b open=%b pulses=%d volts=%.2f kF=%.2f check=%s",
                        getRuntime(), stage, speed, target, gun.flywheelSetpointTps(),
                        test.feedFloor(), aligned, test.open(), test.pulses(), volts, appliedF, test.status());
            }
        }
        if (test.intakeRunning()) roller.setPowerGradual(1);
        else roller.stop();
        telemetry.addData("Stage", stage);
        telemetry.addData("Chain loader", "%.4f", matchLoader.position());
        telemetry.addData("Garden retry", retryEnabled ? "Enabled" : "Log only");
        telemetry.addData("Intake load", "%.2f A / %s", roller.leftCurrentAmps() + roller.rightCurrentAmps(),
                test.lightLoad(System.nanoTime()) ? "Light" : "Unconfirmed");
        telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
        telemetry.addData("Pose", pose);
        if (stage == Stage.PARK || stage == Stage.EXIT_FLOWER) telemetry.addData("Red park", RED_PARK);
        else if (flowerShot) telemetry.addData("Flower pulses", "%d/4", test.pulses());
        else if (stage == Stage.CROSS) telemetry.addData("Loader command", test.loaderDown() ? "Down" : "Drive");
        else if (test.loaderDown() && !far) telemetry.addData("Flower feed", "Collecting, blocker closed");
        else if (far) telemetry.addData("Garden pulses", "%d/4 (2+2)", test.pulses());
        else telemetry.addData("Preload pulses", "%d/4", test.pulses());
        telemetry.addData("Flywheel actual / target TPS", "%.0f / %.0f", speed, wheelCommand);
    }

    private void stopOutputs() {
        if (stopped) return;
        stopped = true;
        if (drive != null) {
            drive.stop();
            drive.drivetrain.stop(true);
        }
        roller.stop();
        if (initialized) {
            gun.moveBlocker("close");
            gun.setFlywheelVelocity(0);
            if (appliedF != Constants.TURRET_FLYWHEEL_KF)
                gun.setAutoFlywheelFeedforward(Constants.TURRET_FLYWHEEL_KF);
            gun.stopTracking();
        }
        aimField.clear();
    }

    @Override public void stop() {
        stopOutputs();
    }
}
