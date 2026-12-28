package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pedro.subsystem.ShooterIndicator;
import org.firstinspires.ftc.teamcode.pedro.subsystem.intake;
import org.firstinspires.ftc.teamcode.pedro.subsystem.loader;
import org.firstinspires.ftc.teamcode.pedro.subsystem.nectarSensors;
import org.firstinspires.ftc.teamcode.pedro.subsystem.turret;

public abstract class Audience3Tip extends OpMode {
    private static final double FIRST_GARDEN_SPEED = 0.40;
    private final boolean blue;
    private final String alliance;
    private final Path[] paths;
    private final Pose home, farTip;

    protected Audience3Tip(AutoPaths side) {
        blue = side == AutoPaths.BLUE;
        alliance = blue ? Constants.colorLeft : Constants.colorRight;
        paths = side.audience3Tip();
        // Path-local acceleration limits soften pickup and the abrupt change of direction.
        paths[GARDEN - 1] = paths[GARDEN - 1].with(
                Constants.foresightConfig.maxPathSpeed.at(FIRST_GARDEN_SPEED),
                Constants.foresightConfig.maxAccelerationConstraint.at(85.0));
        paths[TOP_APPROACH - 1] = paths[TOP_APPROACH - 1].with(
                Constants.foresightConfig.maxAccelerationConstraint.at(85.0));
        home = paths[0].get(0);
        farTip = paths[TOP_LOAD - 1].endPose();
    }

    private static final int PRELOAD=0, GARDEN=1, TOP_APPROACH=2, TOP_LOAD=3,
            CENTER_APPROACH=4, CENTER=5, CENTER_RETURN=6, LEFT_APPROACH=7,
            LEFT_LOAD=8, FINAL_RETURN=9, PARK=10;
    // Seconds after arrival. Deployment at each approach is additional to the video waits.
    private static final double[] DWELL = {3.5, 0, .20, 3, 0, 0, 1, .20, 2, 1, 0};
    private static final double RETRACT = .25, STOP_AT = 29.5, PARK_RESERVE = 2.85;
    private static final double LEFT_CYCLE = 7.85;

    private final intake roller = new intake();
    private final loader triangle = new loader();
    private final ShooterIndicator indicator = new ShooterIndicator();
    private final turret gun = new turret();
    private final AimField aimField = new AimField();
    private final nectarSensors balls = new nectarSensors();
    private final HiveAutoShot shooter = new HiveAutoShot();
    private final AutoFlowerAlign flowerAlign = new AutoFlowerAlign();
    private final PairBlocker cadence = PairBlocker.autonomous(PairBlocker.Mode.AUTO);
    private final PollenSequence stack = new PollenSequence();
    private Follower drive;
    private GoBildaPinpointDriver pinpoint;
    private long nextTrace;
    private double settleStarted = -1;
    private int step;
    private long epoch, nextSample;
    private double began, arrived, limit, raisedAt;
    private boolean lastAudience;
    private boolean done, initialized, feeding, holding;
    private String loaderState = "stowed";

    @Override public void init() {
        Constants.selectedTeam = alliance;
        drive = Constants.create(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        drive.setPose(home);
        roller.initTeleOp(hardwareMap);
        triangle.init(hardwareMap);
        balls.init(hardwareMap);
        gun.init(hardwareMap);
        indicator.init(hardwareMap);
        gun.moveBlocker("close");
        gun.useTeleOpFlywheelGains(true);
        initialized = true;
    }

    @Override public void init_loop() {
        flowerAlign.preview(this);
        telemetry.addData("Shooter RGB", indicator.status());
        drive.localizer.update();
        telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
        // Pinpoint may still be recalibrating. Use the known start placement
        // and zero motion lead until START. Only command the turret here.
        lastAudience = gun.selectAudience(drive.pose(), telemetry, !blue, alliance, System.nanoTime());
        Pose aim = preloadAim(lastAudience);
        Pose pivot = Constants.turretPivot(home);
        gun.aimAtPointFromPivot(pivot, aim, 0, 0, telemetry);
        aimField.update(home, pivot, aim, gun.tagConfirmed());
        telemetry.addData("INIT pollen aim", "%s (%.1f, %.1f) / planned start",
                alliance + (lastAudience ? " audience" : " table"), aim.x(), aim.y());
        telemetry.addData("Confirm start, loader stowed", home);
    }

    private Pose preloadAim(boolean audience) {
        Pose cell = Constants.hiveCellTarget(audience, blue);
        return new Pose(cell.x() + ShotTable.trialAimShift(home.x(), home.y(), cell.x()), cell.y());
    }

    @Override public void start() {
        Constants.setTeleOpAutoAlliance(alliance);
        epoch = System.nanoTime();
        drive.hold(home);
        arrived = 0;
        setLoader("drive");
    }

    private void setLoader(String state) {
        if (!loaderState.equals(state)) triangle.position(state);
        loaderState = state;
    }

    private void begin(int next, double t) {
        gun.moveBlocker("close");
        indicator.show(ShooterLight.GREEN);
        feeding = false;
        shooter.close(System.nanoTime());
        step = next;
        if (step == TOP_APPROACH || step == LEFT_APPROACH) flowerAlign.beginApproach();
        began = t;
        arrived = -1;
        raisedAt = -1;
        holding = false;
        settleStarted = -1;
        limit = 2 + paths[step - 1].curve.length() * .035;
        if (step == PARK) {
            roller.stop();
            gun.setFlywheelVelocity(0);
            setLoader("stowed");
        }
        RobotLog.ii(alliance + "3", "%.3f start path %d", t, step);
        drive.follow(paths[step - 1]);
    }

    private static boolean near(Pose p, Pose goal) {
        return Math.hypot(p.x()-goal.x(), p.y()-goal.y()) <= 1.25
                && Math.abs(Math.IEEEremainder(p.heading()-goal.heading(), 2*Math.PI))
                <= Math.toRadians(4);
    }

    @Override public void loop() {
        if (done) return;
        drive.update();
        long now = System.nanoTime();
        double t = (now-epoch)*1e-9;
        Pose p = drive.pose();
        Velocity v = drive.velocity();
        if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            finish("Pinpoint " + pinpoint.getDeviceStatus());
            return;
        }
        if (t >= STOP_AT || !Double.isFinite(p.x()+p.y()+p.heading()+v.vx+v.vy+v.omega)) {
            finish("deadline or invalid localization");
            return;
        }
        Pose goal = step == PRELOAD ? home : paths[step - 1].endPose();
        boolean aligned = near(p, goal);
        boolean settled = aligned && Math.hypot(v.vx,v.vy)<2 && Math.abs(v.omega)<Math.toRadians(8);
        boolean approach = step == TOP_APPROACH || step == LEFT_APPROACH;
        boolean wall = step == TOP_LOAD || step == LEFT_LOAD;
        if (arrived < 0) {
            if (t-began >= limit) {
                finish("path timeout");
                return;
            }
            if (holding || !drive.isBusy()) {
                if (!aligned) {
                    double error = Math.hypot(p.x()-goal.x(), p.y()-goal.y());
                    double degrees = Math.toDegrees(Math.IEEEremainder(p.heading()-goal.heading(), 2*Math.PI));
                    if (settleStarted < 0) settleStarted = t;
                    // Only trim a small approach miss with the loader raised. Never
                    // deploy or advance outside the original 1.25 in / 4 deg tolerance.
                    if (step != TOP_APPROACH || error > 2.5 || Math.abs(degrees) > 8
                            || t-settleStarted >= .45) {
                        RobotLog.ii(alliance+"3", "Miss pose=%s goal=%s error=%.2f in heading=%.1f deg",
                                p, goal, error, degrees);
                        finish("missed endpoint");
                        return;
                    }
                }
                if (!holding && (DWELL[step] > 0 || step == PARK)) {
                    drive.hold(goal);
                    holding = true;
                }
                if (aligned && (!holding || settled)) {
                    arrived = t;
                    RobotLog.ii(alliance + "3", "%.3f arrived %d %s", t, step, p);
                    if (approach) setLoader("down");
                }
            }
        }
        double dwell = arrived < 0 ? -1 : t-arrived;
        if ((wall || approach) && arrived >= 0 && !aligned) {
            finish("lost wall alignment");
            return;
        }
        boolean retracting = wall && dwell >= DWELL[step]-RETRACT;
        if (retracting && raisedAt < 0) {
            setLoader("drive");
            raisedAt = t;
        }
        boolean dwellComplete = dwell >= DWELL[step] && (!wall || t-raisedAt >= RETRACT);
        if (dwellComplete || (dwell >= 0 && step == FINAL_RETURN && t >= STOP_AT-PARK_RESERVE)) {
            if (step == PARK) {
                finish("park endpoint");
                return;
            }
            // Only bypass the left cycle from the shared shot/park origin.
            boolean skip = step == CENTER_RETURN && STOP_AT-t < LEFT_CYCLE+PARK_RESERVE;
            if (approach && flowerAlign.waiting(this, drive, goal, p, settled, now)) {
                mechanisms(p, v, now, false);
                return;
            }
            if ((skip || step == FINAL_RETURN || approach) && !settled) {
                finish("unsafe departure");
                return;
            }
            if (approach) paths[step] = flowerAlign.pickup(paths[step], p);
            begin(skip ? PARK : step+1, t);
            return;
        }
        telemetry.addData("Auto", "%.2f path %d dwell %.2f loader %s", t, step, dwell, loaderState);
        if (step == PARK) {
            aimField.update(p, null, null, false);
            return;
        }
        boolean shot = step == PRELOAD || step == TOP_LOAD || step == CENTER_RETURN || step == FINAL_RETURN;
        boolean returning = step == CENTER_RETURN || step == FINAL_RETURN;
        boolean rolling = returning && arrived < 0 && !holding
                && HiveAutoShot.onFinalApproach(home.x()-p.x(), home.y()-p.y(),
                        home.heading()-p.heading(), v.vx, v.vy, v.omega);
        mechanisms(p, v, now, rolling || (shot && settled && dwell >= 0 && !retracting));
    }

    private void mechanisms(Pose p, Velocity v, long now, boolean window) {
        // A half-turn swaps physical Hive sides. Use the actual alliance's opening.
        boolean nearHome = step == PRELOAD || step >= CENTER_APPROACH;
        boolean audience = gun.selectAudience(p, telemetry, nearHome != blue, alliance, now);
        if (audience != lastAudience) {
            shooter.close(now);
            lastAudience = audience;
        }
        Pose cell = Constants.hiveCellTarget(audience, blue);
        Pose pivot = Constants.turretPivot(p);
        double vx = v.vx - v.omega * (pivot.y() - p.y());
        double vy = v.vy + v.omega * (pivot.x() - p.x());
        ShotTable.Solution intercept = ShotTable.HIVE_V1.trialShot(
                cell.x()-pivot.x(), cell.y()-pivot.y(), vx, vy, false, 0);
        double shift = ShotTable.trialAimShift(p.x(), p.y(), cell.x());
        // An approach never fires on the move. Do not leave a velocity-led
        // bearing on the servo if the follower stops short of the wall.
        boolean lead = (step == CENTER_RETURN || step == FINAL_RETURN) && intercept != null;
        Pose aim = new Pose(cell.x()+shift+(lead ? intercept.offsetX : 0),
                cell.y()+(lead ? intercept.offsetY : 0));
        gun.aimAtPointFromPivot(pivot, aim, 0, lead ? v.omega : 0, telemetry);
        aimField.update(p, pivot, aim, gun.tagConfirmed());
        boolean upright = gun.tagConfirmed();
        // Spin up for the next window while crossing unsupported ranges. Never feed
        // from that prediction. Only the real, current intercept can authorize feed.
        double nominal = intercept == null ? preSpin(nearHome ? home : farTip, cell)
                : intercept.tps + ShotTable.trialZoneAdjustment(true, p.x(), p.y(), false);
        double measured = gun.getFlywheelVelocity();
        double tps = shooter.burstTarget(nominal, measured);
        roller.sampleForwardCurrent(now);
        boolean tipped = gun.isHiveCellTipped(audience);
        boolean missing = !tipped && gun.hiveObservationMissing();
        boolean open = shooter.feed(window, upright && !tipped, missing,
                false, intercept, tps, measured, now, Math.hypot(vx, vy));
        // Select by physical range, independent of the moving-shot intercept.
        double range = Math.hypot(cell.x() - pivot.x(), cell.y() - pivot.y());
        boolean corner = PairBlocker.inCorner(pivot.x(), pivot.y());
        boolean paired = cadence.select(range, corner, feeding, now);
        if (paired) open = cadence.update(open, tps, measured, now);
        telemetry.addData("Auto fire", "%s / %.1f in", paired
                ? (corner ? "Paired (corner)" : "Paired") : "Rapid", range);
        gun.setFlywheelVelocity(shooter.command(tps, measured, now));
        if (now >= nextTrace || open != feeding) {
            nextTrace = now + 100_000_000L;
            RobotLog.ii(alliance+"3", "%.3f step=%d pose=%s v=%.1f,%.1f yaw=%.1f aim=%.2f,%.2f turretCmd=%.1f wheel=%.0f/%.0f window=%b open=%b upright=%b missing=%b tipped=%b audience=%b tags=%s nominal=%.0f setpoint=%.0f",
                    (now-epoch)*1e-9, step, p, v.vx, v.vy, Math.toDegrees(v.omega),
                    aim.x(), aim.y(), gun.commandedAngleDegrees(), measured, tps, window, open,
                    upright, missing, tipped, audience, gun.tagState(), nominal, gun.flywheelSetpointTps());
        }
        telemetry.addData("Hive", "%s / %s / shift %+.1f in", audience ? "Audience" : "Table",
                intercept == null ? "Pre-spin only" : window ? "Shot window" : "Tracking", shift);
        if (intercept != null) telemetry.addData("Intercept", "%.1f in / %.2f s",
                intercept.distance, intercept.leadSeconds);
        if (open != feeding) {
            RobotLog.ii(alliance + "3", "%.3f path %d feed %s %.0f/%.0f speed=%.1f shift=%.1f upright=%b",
                    (now-epoch)*1e-9, step, open, measured, tps, Math.hypot(vx, vy), shift, upright);
            feeding = open;
        }
        gun.moveBlocker(open ? "open" : "close");
        indicator.show(ShooterLight.status(open));
        telemetry.addData("Shooter RGB", indicator.status());
        stack.observe(!open, roller.leftCurrentAmps()+roller.rightCurrentAmps(),
                roller.currentSampleAgeMs(), now);
        if (stack.stacked() && !open) roller.holdStack();
        else roller.runTeleOp(true, false);
        telemetry.addData("Feed", "%s %.0f/%.0f", open, measured, tps);
        if (now >= nextSample) {
            telemetry.addData("Presence only", balls.ballPresence());
            nextSample = now+150_000_000L;
        }
    }

    private static double preSpin(Pose endpoint, Pose cell) {
        Pose pivot = Constants.turretPivot(endpoint);
        ShotTable.Solution shot = ShotTable.HIVE_V1.trialShot(
                cell.x()-pivot.x(), cell.y()-pivot.y(), 0, 0, false, 0);
        return shot == null ? 0 : shot.tps
                + ShotTable.trialZoneAdjustment(true, endpoint.x(), endpoint.y(), false);
    }

    private void finish(String reason) {
        if (done) return;
        done = true;
        flowerAlign.stop();
        if (drive != null) {
            drive.stop();
            drive.drivetrain.stop(true);
        }
        roller.stop();
        indicator.show(ShooterLight.OFF);
        if (initialized) {
            gun.moveBlocker("close");
            gun.setFlywheelVelocity(0);
            setLoader("stowed");
        }
        gun.stopTracking();
        aimField.clear();
        RobotLog.ii(alliance + "3", "End %d %s at %.3f", step, reason, (System.nanoTime()-epoch)*1e-9);
        telemetry.addData("Stopped", reason);
    }

    @Override public void stop() {
        finish("SDK stop");
    }
}
