package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.config.Modifier;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.RobotLog;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.pedro.GardenTestSequence.Stage;
import org.firstinspires.ftc.teamcode.pedro.subsystem.ShooterIndicator;
import org.firstinspires.ftc.teamcode.pedro.subsystem.intake;
import org.firstinspires.ftc.teamcode.pedro.subsystem.ChainMatchloader;
import org.firstinspires.ftc.teamcode.pedro.subsystem.turret;

/** Shared hardware and Pedro route for the paired and rapid Red Nectar autos. */
public abstract class RedNectarAuto extends OpMode {
    private final boolean rapid;
    private final boolean audienceReturn;
    private final Pose home;

    protected RedNectarAuto(boolean rapid) {
        this(rapid, false);
    }

    protected RedNectarAuto(boolean rapid, boolean audienceReturn) {
        this.rapid = rapid;
        this.audienceReturn = audienceReturn;
        home = audienceReturn ? AutoPaths.RED.nectar25Home() : new Pose(31.5, 6.5, Math.PI);
    }

    private final ShooterIndicator indicator = new ShooterIndicator();
    private final NectarInventory inventory = new NectarInventory();
    private final turret gun = new turret();
    private final intake roller = new intake();
    private final ChainMatchloader matchLoader = new ChainMatchloader();
    private final AimField aimField = new AimField();
    private Follower drive;
    private NectarLocalizer checkedLocalizer;
    private GoBildaPinpointDriver pinpoint;
    private static final Pose RED_PARK = new Pose(10.62, 117.87, 3 * Math.PI / 2);
    private final NectarControl sensors = new NectarControl();
    private long nextBattery;
    private double volts = Double.NaN, appliedF = Constants.TELEOP_FLYWHEEL_KF;
    private Path exitFlower, park, squareUp, leftApproach, leftIntake, leftShot;
    private Path garden, backUp, reenter, cross, flower, flowerBack, flowerReturn;
    private boolean retryEnabled;
    private long nextSample, nextAimLog;
    private long nextShotLog, nextDriveLog, brakeStarted;
    // Preload uses its own corner calibration and driver trim.
    private int preloadTrimTps = -160;
    private GardenTestSequence test;
    private boolean initialized, stopped;
    private double target;
    private final NectarAim tableAim = new NectarAim();
    private final AutoFlowerAlign flowerAlign = new AutoFlowerAlign();
    private boolean wasReady, testingLoader;
    private double topCorrection;
    private double preaimAngle = Double.NaN;
    private long preaimTime;

    @Override public void init() {
        Constants.selectedTeam = Constants.colorRight;
        Scheduler.reset();
        matchLoader.init(hardwareMap);
        if (rapid) roller.initTeleOp(hardwareMap);
        else roller.init(hardwareMap);
        gun.init(hardwareMap);
        gun.useTeleOpFlywheelGains(true);
        appliedF = Constants.TELEOP_FLYWHEEL_KF;
        if (rapid) inventory.init(hardwareMap);
        else indicator.init(hardwareMap);
        initialized = true;
        roller.stop();
        gun.moveBlocker("close");
        gun.setFlywheelVelocity(0);
        if (rapid) {
            Constants.setTeleOpAutoAlliance(null);
            checkedLocalizer = new NectarLocalizer(hardwareMap);
            drive = Constants.create(hardwareMap, checkedLocalizer);
        } else drive = Constants.create(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        drive.setPose(home);
        drive.update();
        target = Constants.flywheelTargetTps(home) + preloadTrimTps;
        Path[] route = audienceReturn ? AutoPaths.RED.nectar25(home) : AutoPaths.RED.nectar2Tip(home, rapid);
        if (audienceReturn) flowerAlign.enableIfAvailable(this);
        // Pedro 3.0.2 limits acceleration from measured speed each loop. At rest
        // that can repeatedly request less than breakaway power. Cap speed instead.
        garden = route[0];
        cross = route[1].with(Constants.foresightConfig.maxPathSpeed.at(1.0));
        squareUp = route[2];
        flower = route[3];
        leftIntake = route[4]; // Forward speed is capped per update.
        Pose pickup = garden.endPose();
        Pose retreat = new Pose(pickup.x() + 4, pickup.y(), Math.PI);
        backUp = Paths.line(pickup, retreat).constant(Math.PI)
                .with(Constants.foresightConfig.maxPathSpeed.at(.30));
        reenter = Paths.line(retreat, pickup).constant(Math.PI)
                .with(Constants.foresightConfig.maxPathSpeed.at(.22));
        retryEnabled = !rapid && GardenTestSequence.DEFAULT_RETRY_ENABLED;
    }

    private double preloadTrimDeg() {
        return GardenTestSequence.preloadTrimDeg(rapid, test == null ? 0 : test.pulses());
    }

    private void aim(Pose pose) {
        gun.trackHive(drive.pose(), telemetry, true);
        gun.aimAtHive(pose, true, preloadTrimDeg(), telemetry);
        aimField.update(pose, Constants.turretPivot(pose), Constants.hiveCellTarget(true, false), gun.tagConfirmed());
    }

    @Override public void init_loop() {
        flowerAlign.preview(this);
        if (rapid) inventory.report(telemetry);
        else telemetry.addData("Shooter RGB", indicator.status());
        if (!rapid && gamepad1.aWasPressed()) retryEnabled = !retryEnabled;
        int step = (gamepad1.dpadUpWasPressed() ? 1 : 0) - (gamepad1.dpadDownWasPressed() ? 1 : 0);
        preloadTrimTps = Math.max(-200, Math.min(0, preloadTrimTps + 20 * step));
        target = Constants.flywheelTargetTps(home) + preloadTrimTps;
        telemetry.addData("Preload G1 D-pad up/down", "%.0f TPS (%+d trim)", target, preloadTrimTps);
        if (rapid) telemetry.addLine("Paired preload | rapid volleys | one retry below 3 balls if time permits");
        else telemetry.addData("G1 A garden retry", retryEnabled ? "One 4 in retry at 30% back / 22% in on light or partial load" : "Log only");
        drive.localizer.update();
        aim(home);
        telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
        telemetry.addData("Red corner start", home);
        if (gamepad1.x != testingLoader) {
            testingLoader = gamepad1.x;
            if (testingLoader) matchLoader.down();
            else matchLoader.stow();
            RobotLog.ii("Red2Test", "INIT loader command=%.4f port=%d pwm=%b",
                    matchLoader.position(), matchLoader.port(), matchLoader.pwmEnabled());
        }
        telemetry.addData("Loader test: hold G1 X down, release to stow", "command %.4f / port %d",
                matchLoader.position(), matchLoader.port());
        telemetry.addData("Pose", drive.pose());
        telemetry.addLine("Garden slows to 22% > cross 100% > shoot > top flower > shoot > "
                + (audienceReturn ? "left flower > audience shot > park"
                : rapid ? "left flower > park > shoot" : "left if clear by 20.5s > shoot > park"));
    }

    @Override public void start() {
        Constants.setTeleOpAutoAlliance(Constants.colorRight);
        matchLoader.drive();
        test = audienceReturn ? GardenTestSequence.rapidAudienceReturn(System.nanoTime(), Constants.FLYWHEEL_MIN_FEED_TPS)
                : rapid ? GardenTestSequence.rapidTwoTip(System.nanoTime(), Constants.FLYWHEEL_MIN_FEED_TPS)
                : new GardenTestSequence(System.nanoTime(), retryEnabled, Constants.FLYWHEEL_MIN_FEED_TPS, true);
        resetRuntime();
    }

    private static double headingErrorDeg(Pose pose, Pose goal) {
        return Math.toDegrees(Math.IEEEremainder(pose.heading() - goal.heading(), 2 * Math.PI));
    }

    private boolean near(Pose pose, Pose goal) {
        return test.nearGoalXY(goal.x() - pose.x(), goal.y() - pose.y(), headingErrorDeg(pose, goal));
    }

    private Path pathFor(Stage stage) {
        switch (stage) {
            case GARDEN: return garden;
            case BACK_UP: return backUp;
            case REENTER: return reenter;
            case CROSS: return cross;
            case SQUARE_UP: return squareUp;
            case LEFT_APPROACH: return leftApproach;
            case LEFT_SHOT_RETURN: return leftShot;
            case FLOWER_IN: return test.leftFlower() ? leftIntake : flower;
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

    private Path flowerGoal(Stage stage) {
        if (!test.leftFlower()) return flower;
        return stage == Stage.FLOWER_SHOT ? leftShot : leftIntake;
    }

    private boolean audienceVolley(Stage stage) {
        return audienceReturn && test.leftFlower()
                && (stage == Stage.LEFT_SHOT_RETURN || stage == Stage.FLOWER_SHOT);
    }

    // Use the same trim during pre-aim, tag acquisition and localization recovery.
    // Negative is right from behind the turret. Preserve the paired route's offsets.
    private double tableOffset(Stage stage) {
        if (audienceVolley(stage)) return 0;
        if (stage == Stage.CROSS || stage == Stage.FAR_SHOT) return rapid ? -3.25 : -1.75;
        if (stage == Stage.LEFT_SHOT_RETURN || (stage == Stage.FLOWER_SHOT && test.leftFlower()))
            return rapid ? -3.5 : -2.0;
        if (rapid && !test.leftFlower() && (stage == Stage.FLOWER_COLLECT
                || stage == Stage.FLOWER_FINISH || stage == Stage.FLOWER_SHOT)) return -1.0;
        return 0;
    }

    // Track it from the actual pivot, without motion lead or a fallback to the opposite row.
    private boolean aimFar(Pose pose, long now) {
        Pose pivot = Constants.turretPivot(pose);
        boolean audience = audienceVolley(test.stage());
        Pose cell = Constants.hiveCellTarget(audience, false);
        double range = Math.hypot(cell.x() - pivot.x(), cell.y() - pivot.y());
        Pose goal = cell;
        gun.selectAudience(pose, telemetry, audience, Constants.colorRight, now);
        boolean upright = gun.tagConfirmed() && gun.isHiveCellUpright(audience) && !gun.isHiveCellTipped(audience);
        Velocity v = drive.velocity();
        boolean still = Math.hypot(v.vx, v.vy) < 2 && Math.abs(v.omega) < Math.toRadians(4);
        // Sample before issuing a new servo command. The lens turns with the turret.
        boolean preparing = test.stage() == Stage.FLOWER_FINISH || test.stage() == Stage.FLOWER_COLLECT;
        boolean acquiring = preparing || (test.pulses() == 0 && !test.open()) || test.reacquireTags(now);
        // Invalidate a lost tag even on the loop that closes a rapid feed.
        boolean canSample = rapid
                ? tableAim.canSampleRapid(still, upright, gun.commandedAngleDegrees(), now)
                : acquiring && tableAim.canSample(still && upright, gun.commandedAngleDegrees(), now);
        if (acquiring && canSample) {
            gun.observeRedRow(tableAim, pivot, goal, audience, now);
        }
        double bearing = Math.atan2(goal.y() - pivot.y(), goal.x() - pivot.x());
        double angle = Math.toDegrees(Math.IEEEremainder(bearing - pivot.heading(), 2 * Math.PI)) + tableAim.trim();
        gun.aimAtPointFromPivot(pivot, goal, tableAim.trim(), 0, telemetry);
        aimField.update(pose, pivot, goal, upright);
        double error = Math.IEEEremainder(angle - gun.commandedAngleDegrees(), 360);
        target = test.tableShotTps(range, pose.x(), pose.y());
        if (test.rapidTransfer()) {
            telemetry.addData("Rapid feed boost (TPS)", "+%.1f",
                    target > 0 ? ShotTable.rapidFeedBoost(range, true, pose.x(), pose.y()) : 0);
        }
        boolean flowerVolley = test.stage() == Stage.FLOWER_SHOT;
        boolean onTarget = near(pose, (preparing || flowerVolley) ? flowerGoal(test.stage()).endPose() : cross.endPose())
                && still && Math.abs(error) <= 1;
        boolean live = upright && (!acquiring ? !rapid || canSample : tableAim.settled(now));
        boolean aligned = flowerVolley
                ? tableAim.flowerAim(now, live, gun.hiveObservationMissing() && !gun.isHiveCellTipped(audience),
                        onTarget, gun.commandedAngleDegrees(), test.pulses(), test.open())
                : onTarget && live;
        if (aligned && !live) telemetry.addLine("Flower: holding last confirmed aim");
        telemetry.addData("Table shot", "%.2f in / %+.1f deg / %.0f TPS", range, angle, target);
        telemetry.addData("Red tag error / trim", "%.1f / %+.1f deg", tableAim.residual(), tableAim.trim());
        telemetry.addData("Table aim", "upright=%b still=%b command error=%.1f", upright, still, error);
        if (now >= nextAimLog || (test.open() && !aligned)) {
            nextAimLog = now + 100_000_000L;
            RobotLog.ii("Red2Test", "far pose=%s range=%.2f angle=%.1f command=%.1f tagTrim=%.2f tagError=%.2f TPS=%.0f/%.0f upright=%b still=%b pulses=%d confirmed=%b error=%.2f held=%b tableRoll=%.1f",
                    pose, range, angle, gun.commandedAngleDegrees(), tableAim.trim(), tableAim.residual(), gun.getFlywheelVelocity(), target, upright, still, test.pulses(), gun.tagConfirmed(), error, aligned && !live, gun.tableRollDegrees());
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
        // Keep voltage compensation active through preload and table volleys.
        double nominal = Constants.TELEOP_FLYWHEEL_KF;
        boolean shootingStage = stage == Stage.PRELOAD || stage == Stage.CLEAR_SHOT
                || stage == Stage.FAR_SHOT || stage == Stage.FLOWER_SHOT
                || stage == Stage.FAR_CLEAR || stage == Stage.FLOWER_CLEAR || test.preSpinTps() > 0;
        double desired = shootingStage ? sensors.feedforward(nominal) : nominal;
        // A 0.15 kF step is over 1% at 13 V. Track smaller voltage changes
        // during the rapid volleys without scaling the target speed twice.
        double minChange = rapid && (stage == Stage.FAR_SHOT || stage == Stage.FLOWER_SHOT) ? .05 : .15;
        if (Math.abs(desired - appliedF) >= minChange || (desired == nominal && appliedF != nominal)) {
            gun.setTeleOpFlywheelFeedforward(desired, true);
            appliedF = desired;
        }
        telemetry.addData("Battery / flywheel F", "%.2f V / %.2f", volts, appliedF);
    }

    private double updateDrive(Stage before, Path path) {
        double speedCap = 0;
        if (before == Stage.GARDEN || before == Stage.FLOWER_IN || before == Stage.FLOWER_RETURN) {
            Pose current = drive.pose();
            Pose end = path.endPose();
            double dx = end.x() - current.x(), dy = end.y() - current.y();
            speedCap = before == Stage.GARDEN ? GardenTestSequence.gardenSpeed(Math.hypot(dx, dy))
                    : test.flowerSpeed(System.nanoTime(), test.leftFlower() ? -dx : dy,
                            test.leftFlower() ? dy : dx, headingErrorDeg(current, end));
            Modifier cap = Constants.foresightConfig.maxPathSpeed.at(speedCap);
            cap.apply();
            try { drive.update(); } finally { cap.revert(); }
        } else drive.update();
        return speedCap;
    }

    private boolean collectingPollen() {
        return test.intakeRunning() && !test.shooting() && !test.rapidTransfer()
                && test.stage() != Stage.CLEAR_SHOT;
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
        if (rapid) checkedLocalizer.sample();
        else if (paused || !moving) drive.localizer.update();
        else speedCap = updateDrive(before, path);
        Pose pose = drive.pose();
        GoBildaPinpointDriver.DeviceStatus device = pinpoint.getDeviceStatus();
        boolean ready = device == GoBildaPinpointDriver.DeviceStatus.READY
                && Double.isFinite(pose.x() + pose.y() + pose.heading())
                && (!rapid || (pose.x() > 0 && pose.y() > 0 && pose.x() < 144 && pose.y() < 144));
        if (ready != wasReady) {
            RobotLog.ii("Red2Test", "stage=%s pinpoint=%s ready=%b pose=%s", before, device, ready, pose);
            wasReady = ready;
            if (!ready) tableAim.reset(tableOffset(before));
        }
        long nowNs = System.nanoTime();
        boolean flowerLeg = before == Stage.FLOWER_IN || before == Stage.FLOWER_BACK
                || before == Stage.FLOWER_RETURN;
        boolean atStart = before == Stage.PRELOAD || before == Stage.CLEAR_SHOT;
        boolean recoverable = moving || atStart || before == Stage.COLLECT || before == Stage.FLOWER_FINISH
                || before == Stage.FLOWER_COLLECT || before == Stage.FAR_CLEAR
                || before == Stage.FLOWER_CLEAR;
        // A reset can report READY at the origin. Never leave the start on that pose.
        boolean validPose = ready && (!atStart || near(pose, home));
        if (recoverable && ((rapid && moving) || paused || !validPose)) {
            Velocity v = drive.velocity();
            boolean still = Math.hypot(v.vx, v.vy) < 2 && Math.abs(v.omega) < Math.toRadians(4);
            if (rapid && moving
                    ? sensors.waitForDrivePose(nowNs, validPose && Double.isFinite(v.vx + v.vy + v.omega),
                            still, pose.x(), pose.y(), pose.heading())
                    : sensors.waitForPose(nowNs, validPose, still)) {
                if (!paused) {
                    brakeStarted = nowNs;
                    if (before == Stage.PRELOAD) {
                        test.pausePreload(nowNs);
                        RobotLog.ww("Red2Test", "Pinpoint preload pause pulses=%d feedMs=%d resume=%s",
                                test.pulses(), test.feedMs(), test.stage());
                    }
                    // Preserve Pedro's active curve and progress. Only update the localizer while braked.
                    drive.drivetrain.stop(true);
                    roller.stop();
                    gun.moveBlocker("close");
                    if (rapid) inventory.off();
                    else indicator.show(ShooterLight.GREEN);
                }
                // A single lost sample reset the entire flywheel ramp on CROSS.
                // Keep only existing pre-spin through a brief drive dropout.
                if (!rapid || !moving || test.preSpinTps() <= 0 || nowNs - brakeStarted >= 100_000_000L)
                    gun.setFlywheelVelocity(0);
                telemetry.addData("Braked for Pinpoint", device);
                if (getRuntime() >= 29.5) {
                    test.stop("auto deadline");
                    RobotLog.ww("Red2Test", "%s", test.reason());
                    stopOutputs();
                }
                return;
            }
            if (paused) {
                RobotLog.ii("Red2Test", "Pinpoint recovered %s pose=%s after %d ms", before, pose,
                        (nowNs - brakeStarted) / 1_000_000L);
                test.resumeAfterBrake(nowNs - brakeStarted);
            }
        }
        if (rapid) inventory.sample(collectingPollen());
        if (rapid && moving) speedCap = updateDrive(before, path);
        if (moving && nowNs >= nextDriveLog) {
            nextDriveLog = nowNs + 250_000_000L;
            RobotLog.ii("Red2Drive", "t=%.3f stage=%s pose=%s remaining=%.2f busy=%b loopCap=%s",
                    getRuntime(), before, pose, Math.hypot(path.endPose().x() - pose.x(), path.endPose().y() - pose.y()),
                    drive.isBusy(), speedCap > 0 ? Double.toString(speedCap) : "path");
        }
        double speed = gun.getFlywheelVelocity();
        if (before == Stage.COLLECT || before == Stage.FLOWER_COLLECT || before == Stage.FLOWER_FINISH) samplePickup(System.nanoTime());
        if (getRuntime() >= 29.5) test.stop("auto deadline");
        double headingError = Math.toDegrees(Math.IEEEremainder(pose.heading() - home.heading(), 2 * Math.PI));
        // Acquire the top flower aim during collection, with the blocker still closed.
        boolean prepareTop = !test.leftFlower() && (before == Stage.FLOWER_FINISH
                || (rapid && before == Stage.FLOWER_COLLECT));
        boolean aligned = (before == Stage.FAR_SHOT || prepareTop || before == Stage.FLOWER_SHOT)
                ? ready && aimFar(pose, System.nanoTime()) : Math.abs(headingError) <= 8;
        if (rapid && !test.leftFlower() && ready && !test.parkingForTip()) {
            boolean watchingExit = before == Stage.FAR_CLEAR || before == Stage.FLOWER_CLEAR
                    || before == Stage.EXIT_FLOWER;
            if (watchingExit) gun.trackHive(pose, telemetry, false, Constants.colorRight);
            if (watchingExit || before == Stage.FAR_SHOT || before == Stage.FLOWER_SHOT || prepareTop) {
                double roll = gun.tableRollDegrees();
                test.observeTableTilt(System.nanoTime(), gun.hiveFrameTimestamp(), roll);
                telemetry.addData("Scoring tag roll", "%.1f deg", roll);
                if (test.parkingForTip())
                    RobotLog.ii("NectarRapid", "Confirmed table tilt %.1f at %.3f in %s, parking", roll, getRuntime(), before);
            }
        }
        // Check the starting location before authorizing the route.
        if (before == Stage.WAIT_PINPOINT) aligned &= Math.hypot(pose.x()-home.x(), pose.y()-home.y()) <= 1.25;
        if (before == Stage.PRELOAD && ready) {
            target = Constants.flywheelTargetTps(pose) + preloadTrimTps;
            aim(pose);
            Velocity v = drive.velocity();
            if (!test.open()) aligned &= validPose && Math.hypot(v.vx, v.vy) < 2
                    && Math.abs(v.omega) < Math.toRadians(4) && gun.isHiveCellUpright(true)
                    && !gun.isHiveCellTipped(true);
        }
        boolean wasOpen = test.open();
        boolean wasDown = test.loaderDown();
        if (before == Stage.CROSS && ready && drive.isBusy()) {
            test.crossingPosition(pose.y(), garden.endPose().y(), cross.endPose().y());
        }
        if (before == Stage.LEFT_APPROACH && ready) test.leftPosition(pose.y());
        Path goalPath = path;
        if (before == Stage.FAR_SHOT || before == Stage.FAR_CLEAR) goalPath = cross;
        if (before == Stage.FLOWER_COLLECT || before == Stage.FLOWER_FINISH
                || before == Stage.FLOWER_SHOT) goalPath = flowerGoal(before);
        long sampleTime = System.nanoTime();
        // The stationary preload has no Pedro path. Its shooting position is home.
        boolean atGoal = before == Stage.PRELOAD && validPose;
        boolean done = false;
        int held = rapid ? inventory.estimate() : -1;
        if (goalPath != null && ready && test.stage() != Stage.STOPPED) {
            Pose end = goalPath.endPose();
            double dx = end.x() - pose.x(), dy = end.y() - pose.y();
            double miss = Math.hypot(dx, dy);
            double turn = headingErrorDeg(pose, end);
            atGoal = test.nearGoalXY(dx, dy, turn);
            if (before == Stage.FLOWER_IN || before == Stage.FLOWER_RETURN) {
                double lateral = test.leftFlower() ? pose.y() - end.y() : pose.x() - end.x();
                atGoal &= Math.abs(lateral) <= .75;
            }
            if (rapid && (before == Stage.FLOWER_FINISH || before == Stage.FLOWER_COLLECT)
                    && miss <= 3 && Math.abs(test.leftFlower() ? dy : dx) <= .75) {
                // Leave room for the short pullback inside the 5 inch contact window.
                held = inventory.estimate();
            }
            boolean rolling = test.canRollIntoLeft(dx, dy, turn) && !flowerAlign.needsStop();
            if (rolling) {
                Velocity v = drive.velocity();
                rolling = Math.hypot(v.vx, v.vy) <= 34 && Math.abs(v.omega) <= Math.toRadians(35);
            }
            if (rolling) {
                atGoal = done = true;
                RobotLog.ii("Red2Test", "Rolling left entry miss=%.2f lateral=%.2f heading=%.2f", miss, dy, turn);
            } else if (rapid && (before == Stage.FLOWER_BACK || before == Stage.FLOWER_RETURN)) {
                // Reverse direction directly, without a Pedro hold at either end of the retry.
                done = atGoal;
            } else if (moving) {
                boolean correcting = test.correcting();
                done = test.endpointDone(drive.isBusy(), atGoal);
                if ((correcting || (flowerLeg && done) || before == Stage.SQUARE_UP || before == Stage.LEFT_APPROACH
                        || before == Stage.LEFT_SHOT_RETURN || before == Stage.CROSS) && atGoal) {
                    // Do not advance while coasting through the arrival window.
                    Velocity v = drive.velocity();
                    atGoal = done = Math.hypot(v.vx, v.vy) < 2 && Math.abs(v.omega) < Math.toRadians(4);
                } else if (!done && (flowerLeg || (atGoal && before != Stage.EXIT_FLOWER && before != Stage.PARK))) {
                    Velocity v = drive.velocity();
                    double speedIn = Math.hypot(v.vx, v.vy);
                    double turnRate = Math.toDegrees(v.omega);
                    done = flowerLeg ? test.settledFlower(sampleTime, atGoal ? miss : Double.POSITIVE_INFINITY, speedIn, turnRate)
                            : speedIn < 2 && Math.abs(turnRate) < 4;
                }
                if (rapid && before == Stage.FLOWER_IN) {
                    Velocity v = drive.velocity();
                    if (test.shortContact(sampleTime, test.leftFlower() ? -dx : dy, test.leftFlower() ? dy : dx,
                            turn, Math.hypot(v.vx, v.vy), Math.toDegrees(v.omega))) done = true;
                }
                if (!done && !correcting && test.correcting()) {
                    RobotLog.ii("Red2Test", "Pedro correction %s miss=%.3f heading=%.2f", before, miss, turn);
                    // Use Pedro's reduced translation and yaw gains for larger corrections.
                    drive.hold(end, miss > 3 || Math.abs(turn) > 8);
                }
                if (test.correcting()) telemetry.addData("Pedro correction", "%.2f in / %.1f deg", miss, turn);
                if (done) RobotLog.ii("Red2Test", "endpoint %s miss=%.3f heading=%.2f corrected=%b accepted=%b",
                        before, miss, turn, test.correcting(), atGoal);
            }
        }
        if ((before == Stage.SQUARE_UP || before == Stage.LEFT_APPROACH)
                && ready && test.stage() == before && (!audienceReturn || !wasDown)
                && flowerAlign.waiting(this, drive, path.endPose(), pose, done && atGoal, sampleTime)) {
            done = false;
        }
        test.update(sampleTime, ready, aligned, target, speed, done, atGoal, held);
        Stage stage = test.stage();
        if (rapid && (stage != before || wasOpen != test.open()))
            RobotLog.ii("NectarRapid", "%s -> %s left=%b open=%b feedMs=%d loaded=%b empty=%b",
                    before, stage, test.leftFlower(), test.open(), test.feedMs(),
                    test.flowerLoaded(sampleTime), test.likelyEmpty(sampleTime));
        if (stage != before) RobotLog.ii("Red2Test", "%s -> %s pose=%s pulses=%d %s",
                before, stage, pose, test.pulses(), test.reason());
        if (stage == Stage.STOPPED) {
            stopOutputs();
            telemetry.addData("Stopped", test.reason());
            return;
        }
        if (wasDown && !test.loaderDown()) matchLoader.drive();
        if (!wasDown && test.loaderDown()) {
            matchLoader.down();
            RobotLog.ii("Red2Test", "loader down stage=%s command=%.4f port=%d pwm=%b pose=%s",
                    stage, matchLoader.position(), matchLoader.port(), matchLoader.pwmEnabled(), pose);
        }
        if (stage != before) {
            if (stage == Stage.SQUARE_UP || stage == Stage.LEFT_APPROACH) flowerAlign.beginApproach();
            if (rapid && stage == Stage.FLOWER_CLEAR && !test.leftFlower())
                topCorrection = tableAim.trim() - tableOffset(Stage.FLOWER_SHOT);
            if (stage == Stage.FLOWER_IN) {
                if (test.leftFlower()) leftIntake = flowerAlign.pickup(leftIntake, pose);
                else flower = flowerAlign.pickup(flower, pose);
            }
            if (rapid && stage == Stage.FAR_CLEAR) topCorrection = tableAim.trim() - tableOffset(Stage.FAR_SHOT);
            if (rapid && stage == Stage.SQUARE_UP) {
                tableAim.seedTop(topCorrection, tableOffset(Stage.FLOWER_SHOT));
                gun.aimAtPointFromPivot(Constants.turretPivot(flower.endPose()),
                        Constants.hiveCellTarget(false, false), tableAim.trim(), 0, telemetry);
            }
            // Use the measured contact point instead of assuming the drive reached Y=128.
            if (stage == Stage.EXIT_FLOWER) {
                // Retract the loader only after reversing clear of the flower.
                Pose clear = test.leftFlower() ? new Pose(pose.x() + 8, pose.y(), Math.PI)
                        : new Pose(pose.x(), pose.y() - 8, Math.PI / 2);
                exitFlower = Paths.line(pose, clear).constant(clear.heading())
                        .with(Constants.foresightConfig.maxPathSpeed.at(.40));
            } else if (stage == Stage.LEFT_APPROACH) {
                leftApproach = audienceReturn ? AutoPaths.RED.nectar25LeftApproach(pose)
                        : rapid ? AutoPaths.RED.nectarWideLeftApproach(pose) : AutoPaths.RED.nectarLeftApproach(pose);
            } else if (stage == Stage.LEFT_SHOT_RETURN) {
                leftShot = audienceReturn ? AutoPaths.RED.nectar25AudienceShot(pose)
                        : rapid ? AutoPaths.RED.nectarParkShot(pose) : AutoPaths.RED.nectarLeftShot(pose);
            } else if (stage == Stage.PARK) {
                park = audienceReturn ? AutoPaths.RED.nectar25Park(pose,
                        before == Stage.LEFT_SHOT_RETURN || before == Stage.FLOWER_CLEAR)
                        : test.parkingForTip() ? AutoPaths.RED.nectarDirectPark(pose)
                        : Paths.line(pose, RED_PARK).constant(test.leftFlower() ? RED_PARK.heading() : Math.PI / 2)
                        .with(Constants.foresightConfig.maxPathSpeed.at(1.0));
            } else if (stage == Stage.FLOWER_BACK) {
                double back = rapid ? 1.5 : GardenTestSequence.FLOWER_PULLBACK_IN;
                if (rapid) RobotLog.ii("NectarRapid", "Flower retry left=%b count=%d t=%.3f",
                        test.leftFlower(), held, getRuntime());
                Pose pullback = test.leftFlower() ? new Pose(pose.x() + back, pose.y(), Math.PI)
                        : new Pose(pose.x(), pose.y() - back, Math.PI / 2);
                flowerBack = Paths.line(pose, pullback).constant(pullback.heading())
                        .with(Constants.foresightConfig.maxPathSpeed.at(GardenTestSequence.FLOWER_BACK_SPEED));
            } else if (stage == Stage.FLOWER_RETURN) {
                Pose contact = flowerGoal(stage).endPose();
                Pose from = rapid && Math.hypot(pose.x() - contact.x(), pose.y() - contact.y()) < .1
                        ? flowerBack.endPose() : pose;
                flowerReturn = Paths.line(from, contact).constant(contact.heading());
            }
            if (stage == Stage.FLOWER_COLLECT || stage == Stage.FLOWER_FINISH) {
                RobotLog.ii("Red2Test", "loader hold command=%.4f pwm=%b", matchLoader.position(), matchLoader.pwmEnabled());
            }
            if (stage == Stage.FAR_SHOT || stage == Stage.FLOWER_FINISH || stage == Stage.LEFT_SHOT_RETURN
                    || (rapid && stage == Stage.FLOWER_COLLECT && !test.leftFlower())) {
                if (rapid && test.leftFlower() && stage == Stage.LEFT_SHOT_RETURN)
                    tableAim.seedTop(topCorrection, tableOffset(stage));
                else if (rapid && !test.leftFlower() && stage != Stage.FAR_SHOT)
                    tableAim.seedTop(topCorrection, tableOffset(stage));
                else tableAim.reset(tableOffset(stage));
            }
            if (stage == Stage.COLLECT || stage == Stage.FAR_SHOT || stage == Stage.FLOWER_COLLECT
                    || stage == Stage.FLOWER_FINISH || stage == Stage.FLOWER_SHOT) {
                drive.stop();
                drive.drivetrain.stop(true);
                if (stage == Stage.FAR_SHOT || (stage == Stage.FLOWER_SHOT && test.leftFlower())) {
                    target = test.feedFloor();
                    gun.pauseTargeting();
                    if (rapid) tableAim.prepositioned(preaimAngle, preaimTime);
                }
            } else {
                Path next = pathFor(stage);
                // Scope the override to this route, including dynamically built legs.
                if (next != null) {
                    // Pre-position the turret while driving. Only aimFar at rest authorizes a shot.
                    if (rapid && (stage == Stage.CROSS || stage == Stage.LEFT_SHOT_RETURN)) {
                        gun.aimAtPointFromPivot(Constants.turretPivot(next.endPose()),
                                Constants.hiveCellTarget(audienceVolley(stage), false),
                                tableOffset(stage), 0, telemetry);
                        preaimAngle = gun.commandedAngleDegrees();
                        preaimTime = System.nanoTime();
                    }
                    drive.follow(next.with(Constants.foresightConfig.timeoutConstraint.at(Double.POSITIVE_INFINITY)));
                }
            }
        }
        boolean preload = stage == Stage.PRELOAD || stage == Stage.CLEAR_SHOT;
        if (preload) {
            if (before != Stage.PRELOAD) aim(pose);
            if (!wasOpen && test.open()) {
                RobotLog.ii("Red2Preload", "ball=%d pose=%s turretCmd=%.2f trim=%.2f upright=%b actual=%.0f target=%.0f",
                        test.pulses() + 1, pose, gun.commandedAngleDegrees(), preloadTrimDeg(),
                        gun.isHiveCellUpright(true), speed, target);
            }
        }
        boolean far = stage == Stage.FAR_SHOT || stage == Stage.FAR_CLEAR;
        boolean flowerShot = stage == Stage.FLOWER_SHOT || stage == Stage.FLOWER_CLEAR;
        double requestedWheel = preload || far || flowerShot ? target : test.preSpinTps();
        double wheelCommand = test.wheelCommand(requestedWheel, speed, nowNs);
        battery(nowNs, stage);
        gun.setTeleOpVelocity(wheelCommand, speed);
        gun.moveBlocker(test.open() ? "open" : "close");
        if (!rapid) {
            indicator.show(ShooterLight.status(test.open()));
            telemetry.addData("Shooter RGB", indicator.status());
        }
        if (preload || far || flowerShot || test.preSpinTps() > 0) {
            telemetry.addData("Feed check", "%s / minimum %.0f TPS", test.status(), test.feedFloor());
            if (preload) telemetry.addData("Start heading error", "%+.1f deg / +/-8", headingError);
            long now = System.nanoTime();
            if (now >= nextShotLog || wasOpen != test.open() || stage != before) {
                nextShotLog = now + 100_000_000L;
                RobotLog.ii("Red2Test", "t=%.3f stage=%s actual=%.0f target=%.0f setpoint=%.0f minimum=%.0f aligned=%b open=%b pulses=%d volts=%.2f kF=%.2f check=%s",
                        getRuntime(), stage, speed, target, gun.flywheelSetpointTps(),
                        test.feedFloor(), aligned, test.open(), test.pulses(), volts, appliedF, test.status());
            }
        }
        if (!test.intakeRunning()) roller.stop();
        else if (preload || test.rapidTransfer()) roller.runCompetitionFeed(true, false, false, true);
        else if (rapid) roller.runNectarPickup();
        else roller.setPowerGradual(1);
        if (rapid) inventory.update(stage, test.leftFlower(), collectingPollen(), test.open(), telemetry);
        telemetry.addData("Stage", stage);
        telemetry.addData("Flower", test.leftFlower() ? "Left" : "Top");
        telemetry.addData("Chain loader", "%.4f", matchLoader.position());
        if (!rapid) telemetry.addData("Garden retry", retryEnabled ? "Enabled" : "Log only");
        else if (test.rapidTransfer()) telemetry.addData("Rapid transfer", "%.0f TPS / %d ms open", roller.targetTicksPerSecond(), test.feedMs());
        telemetry.addData("Intake load", "%.2f A / %s", roller.leftCurrentAmps() + roller.rightCurrentAmps(),
                test.lightLoad(System.nanoTime()) ? "Light" : "Unconfirmed");
        telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
        telemetry.addData("Pose", pose);
        if (stage == Stage.PARK) telemetry.addData("Red park", park.endPose());
        else if (rapid && preload) telemetry.addData("Preload", "Paired / %.0f TPS", target);
        else if (rapid) telemetry.addData("Roller load detected", test.flowerLoaded(System.nanoTime()));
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
        flowerAlign.stop();
        if (drive != null) {
            drive.stop();
            drive.drivetrain.stop(true);
        }
        roller.stop();
        if (rapid) inventory.off();
        else indicator.show(ShooterLight.OFF);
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
