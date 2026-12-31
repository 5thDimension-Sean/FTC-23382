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
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pedro.GardenTestSequence.Stage;
import org.firstinspires.ftc.teamcode.pedro.subsystem.ChainMatchloader;
import org.firstinspires.ftc.teamcode.pedro.subsystem.intake;
import org.firstinspires.ftc.teamcode.pedro.subsystem.turret;

@Autonomous(name = "1 tip hive down", group = "Test", preselectTeleOp = "23382 Teleop")
public final class Red1TipHiveDown extends OpMode {
    private enum Step { START, FORWARD, PRELOAD, DEPLOY, DISTANCE, ALIGN, LOAD, CLEAR, RETURN, FLOWER_SHOT, CLOSE, PARK, DONE }
    private static final Pose CELL = Constants.hiveCellTarget(false, false);
    private static final double TABLE_TRIM_DEG = HiveDownVolley.TABLE_TRIM_DEG;
    static final long HIVE_WAIT_NS = 8_000_000_000L;
    private final intake roller = new intake();
    private final ChainMatchloader loader = new ChainMatchloader();
    private final turret gun = new turret();
    private final NectarInventory inventory = new NectarInventory();
    private final NectarControl sensors = new NectarControl();
    private final NectarAim aim = new NectarAim();
    private final AutoFlowerAlign alignment = new AutoFlowerAlign();
    private final AimField field = new AimField();
    private Follower drive;
    private NectarLocalizer localizer;
    private GoBildaPinpointDriver pinpoint;
    private Path[] route;
    private Path path, contact;
    private Pose home, goal;
    private GardenTestSequence pickup;
    private HiveDownVolley volley;
    private Step step = Step.START;
    private long epoch, since, nextBattery, stable = -1, brakedAt, nextLog;
    private boolean correcting, initialized, hiveTimedOut;
    private double finishedSeconds, firstUprightSeconds = -1;
    private int feedAttempts;
    private double appliedF = Constants.TELEOP_FLYWHEEL_KF;
    private String reason;

    @Override public void init() {
        Constants.selectedTeam = Constants.colorRight;
        Constants.setTeleOpAutoAlliance(null);
        Scheduler.reset();
        localizer = new NectarLocalizer(hardwareMap);
        drive = Constants.create(hardwareMap, localizer);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        route = AutoPaths.RED.hiveDown1Tip();
        home = route[0].get(0);
        drive.setPose(home);
        loader.init(hardwareMap);
        roller.initTeleOp(hardwareMap);
        gun.init(hardwareMap);
        gun.useTeleOpFlywheelGains(true);
        inventory.init(hardwareMap);
        initialized = true;
        idleShooter();
        alignment.enableIfAvailable(this);
    }

    @Override public void init_loop() {
        drive.localizer.update();
        alignment.preview(this);
        gun.aimAtFieldPoint(home, CELL, TABLE_TRIM_DEG, 0, telemetry);
        gun.trackHive(home, telemetry, false, Constants.colorRight);
        telemetry.addData("Red start", home);
        Pose shot = route[0].endPose();
        Pose pivot = Constants.turretPivot(shot);
        double range = distance(pivot,CELL);
        telemetry.addData("Both shots", "%.2f in / %.0f TPS / %.2f deg before tag correction",
                range, HiveDownVolley.targetTps(range,shot.x(),shot.y()), shotAngle(pivot,TABLE_TRIM_DEG));
        telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
        telemetry.addLine("After nudge: 8 s for upright red table tags 30-33, then direct park");
    }

    @Override public void start() {
        Constants.setTeleOpAutoAlliance(Constants.colorRight);
        loader.drive();
        epoch = since = System.nanoTime();
    }

    private void enter(Step next, long now) {
        RobotLog.ii("HiveDown", "%.3f %s -> %s pose=%s", (now-epoch)*1e-9, step, next, drive.pose());
        step = next;
        since = now;
        stable = -1;
        correcting = false;
    }

    private void follow(Step next, Path leg, long now) {
        enter(next, now);
        path = leg;
        goal = leg.endPose();
        if (next == Step.FORWARD || next == Step.RETURN) {
            aim.reset(TABLE_TRIM_DEG);
            gun.moveBlocker("close");
            volley = new HiveDownVolley();
        }
        drive.follow(leg.with(Constants.foresightConfig.timeoutConstraint.at(Double.POSITIVE_INFINITY)));
    }

    private void brake() {
        drive.stop();
        drive.drivetrain.stop(true);
        path = null;
    }

    private void idleShooter() {
        gun.moveBlocker("close");
        gun.setFlywheelVelocity(0);
        roller.stop();
    }

    private static double error(Pose p, Pose end) {
        return Math.toDegrees(Math.IEEEremainder(p.heading()-end.heading(), 2*Math.PI));
    }

    private static double distance(Pose p, Pose end) {
        return Math.hypot(end.x()-p.x(), end.y()-p.y());
    }

    private static boolean still(Velocity v) {
        return Math.hypot(v.vx,v.vy) < 2 && Math.abs(v.omega) < Math.toRadians(4);
    }

    private boolean arrived(Pose p, Velocity v, long now) {
        Pose target = step == Step.ALIGN ? alignment.stagingTarget(goal) : goal;
        double miss = distance(p, target), turn = Math.abs(error(p, target));
        boolean shot = step == Step.FORWARD || step == Step.RETURN;
        boolean near = shot ? withinShotPose(miss,turn) : miss <= (step == Step.ALIGN ? .35 : 1.25) && turn <= 4;
        if (near && still(v)) {
            if (stable < 0) stable = now;
            return now-stable >= 80_000_000L;
        }
        stable = -1;
        if (!near && !correcting && !drive.isBusy()) {
            if (miss > 3 || turn > 8) finish("Missed " + step);
            else {
                drive.hold(target);
                correcting = true;
            }
        }
        return false;
    }

    private static boolean withinShotPose(double miss, double turn) {
        return miss <= HiveDownVolley.POSITION_IN && Math.abs(turn) <= HiveDownVolley.HEADING_DEG;
    }

    private static double shotAngle(Pose pivot, double trim) {
        double bearing = Math.atan2(CELL.y()-pivot.y(), CELL.x()-pivot.x());
        return Math.IEEEremainder(Math.toDegrees(bearing-pivot.heading()) + trim,360);
    }

    private void spin(double target, double speed, long now) {
        if (now >= nextBattery) {
            nextBattery = now + 150_000_000L;
            double volts = Double.POSITIVE_INFINITY;
            for (VoltageSensor sensor : hardwareMap.voltageSensor) {
                double sample = sensor.getVoltage();
                if (sample >= 8 && sample <= 16) volts = Math.min(volts, sample);
            }
            sensors.sampleBattery(volts);
            double f = sensors.feedforward(Constants.TELEOP_FLYWHEEL_KF);
            if (Math.abs(f-appliedF) >= .05) {
                gun.setTeleOpFlywheelFeedforward(f, true);
                appliedF = f;
            }
        }
        gun.setTeleOpVelocity(volley.command(target,speed,now),speed);
    }

    private void approachShot(Pose p, Velocity v, long now) {
        // Project only to the shared endpoint. No tag samples or feed while driving.
        Pose pivot = Constants.turretPivot(goal);
        gun.aimAtPointFromPivot(pivot,CELL,TABLE_TRIM_DEG,0,telemetry);
        aim.canSample(true, gun.commandedAngleDegrees(), now);
        double target = HiveDownVolley.targetTps(distance(pivot,CELL),goal.x(),goal.y());
        spin(target, gun.getFlywheelVelocity(), now);
        if (arrived(p,v,now)) {
            brake();
            enter(step == Step.FORWARD ? Step.PRELOAD : Step.FLOWER_SHOT,now);
            gun.pauseTargeting();
        }
    }

    static boolean hiveWaitExpired(long elapsedNs, boolean confirmed) {
        return !confirmed && elapsedNs >= HIVE_WAIT_NS;
    }

    private void shoot(Pose p, Velocity v, long now, double t) {
        boolean first = step == Step.PRELOAD;
        if (t >= (first ? 19 : 26.5)) {
            park(p, now);
            return;
        }
        Pose pivot = Constants.turretPivot(p);
        double range = distance(pivot,CELL);
        double target = HiveDownVolley.targetTps(range,p.x(),p.y());
        gun.selectAudience(p, telemetry, false, Constants.colorRight, now);
        boolean upright = gun.tagConfirmed() && gun.isHiveCellUpright(false)
                && !gun.isHiveCellTipped(false) && gun.tableRollDegrees() < 60;
        // A camera read can straddle the deadline. Use its completion time.
        if (first) {
            long observed = System.nanoTime();
            long elapsed = observed - since;
            if (hiveWaitExpired(elapsed, firstUprightSeconds >= 0)) {
                hiveTimedOut = true;
                RobotLog.ii("HiveDown","%.3f Hive wait expired, direct park",(observed-epoch)*1e-9);
                park(p,observed);
                return;
            }
            if (firstUprightSeconds < 0) {
                if (upright) firstUprightSeconds = (observed-epoch)*1e-9;
                else telemetry.addData("Hive countdown", "%.1f s", (HIVE_WAIT_NS-elapsed)*1e-9);
            }
        }
        boolean onPoint = withinShotPose(distance(p,goal),error(p,goal)) && still(v);
        if (aim.canSampleRapid(onPoint, upright, gun.commandedAngleDegrees(), now))
            gun.observeRedTable(aim, pivot, CELL, now);
        gun.aimAtPointFromPivot(pivot, CELL, aim.trim(), 0, telemetry);
        field.update(p,pivot,CELL,upright);
        double expected = shotAngle(pivot,aim.trim());
        boolean aligned = onPoint && upright && aim.settled(now)
                && Math.abs(Math.IEEEremainder(expected-gun.commandedAngleDegrees(),360)) <= 1;
        double speed = gun.getFlywheelVelocity();
        volley.update(aligned, target, speed, now);
        spin(target,speed,now);
        telemetry.addData("Turret target / command", "%.2f / %.2f deg", expected, gun.commandedAngleDegrees());
        gun.moveBlocker(volley.open() ? "open" : "close");
        if (aligned && target > 0) roller.runCompetitionFeed(true,false,false,true);
        else roller.stop();
        inventory.update(first ? Stage.PRELOAD : Stage.FLOWER_SHOT,false,false,volley.open(),telemetry);
        telemetry.addData("Red table", "%s / aim %b / %.1f in / trim %.1f",gun.tagState(),aligned,range,aim.trim());
        telemetry.addData("Feed", "%d/4 attempts, %.0f / %.0f TPS", volley.attempts(),speed,target);
        if (now >= nextLog) {
            nextLog = now + 100_000_000L;
            RobotLog.ii("HiveDown","%.3f %s pose=%s range=%.2f wheel=%.0f/%.0f tag=%s trim=%.2f angle=%.2f/%.2f aligned=%b attempts=%d",
                    t,step,p,range,speed,target,gun.tagState(),aim.trim(),gun.commandedAngleDegrees(),
                    expected,aligned,volley.attempts());
        }
        if (!volley.complete()) return;
        feedAttempts += volley.attempts();
        volley = null;
        idleShooter();
        if (first) {
            loader.down();
            enter(Step.DEPLOY,now);
        } else enter(Step.CLOSE,now);
    }

    private void park(Pose p, long now) {
        idleShooter();
        loader.drive();
        follow(Step.PARK, AutoPaths.RED.hiveDownPark(p), now);
    }

    private void startPickup(Pose p, long now) {
        contact = alignment.pickup(route[3],p);
        pickup = GardenTestSequence.topPickup(epoch,now,Constants.FLYWHEEL_MIN_FEED_TPS);
        pickup.update(now,true,false,0,0,true,true);
        follow(Step.LOAD,contact,now);
    }

    private void collect(Pose p, Velocity v, long now) {
        Stage before = pickup.stage();
        Pose end = contact.endPose();
        double dx = end.x()-p.x(), dy = end.y()-p.y(), turn = error(p,end);
        if (Math.abs(dx) > 1.25 || Math.abs(turn) > 6 || dy < -1) {
            finish("Outside flower lane");
            return;
        }
        inventory.update(before,false,true,false,telemetry);
        roller.runNectarPickup();
        boolean inLane = Math.abs(dx) <= .75 && Math.abs(turn) <= 4;
        boolean atGoal = inLane && pickup.nearGoalXY(goal.x()-p.x(),goal.y()-p.y(),turn);
        boolean done = atGoal;
        if (before == Stage.FLOWER_IN) {
            double speed = Math.hypot(v.vx,v.vy), yaw = Math.toDegrees(v.omega);
            done = pickup.settledFlower(now,atGoal ? Math.hypot(dx,dy) : Double.POSITIVE_INFINITY,speed,yaw)
                    || pickup.shortContact(now,dy,dx,turn,speed,yaw);
        }
        int held = inLane && Math.hypot(dx,dy) <= 3 ? inventory.estimate() : -1;
        pickup.update(now,true,false,0,0,done,atGoal,held);
        Stage after = pickup.stage();
        telemetry.addData("Flower", "%s lateral %.2f remaining %.2f",after,dx,dy);
        if (before == after) return;
        if (after == Stage.STOPPED) finish(pickup.reason());
        else if (after == Stage.FLOWER_BACK) {
            Pose back = new Pose(p.x(),p.y()-1.5,Math.PI/2);
            follow(Step.LOAD,Paths.line(p,back).constant(Math.PI/2),now);
        } else if (after == Stage.FLOWER_RETURN) {
            follow(Step.LOAD,Paths.line(distance(p,end)<.1 ? goal : p,end).constant(Math.PI/2),now);
        } else if (after == Stage.FLOWER_COLLECT || after == Stage.FLOWER_FINISH) {
            brake();
            goal = end;
        } else if (after == Stage.FLOWER_SHOT) {
            roller.stop();
            // Reverse on the measured lane with the loader down, even after a short push.
            Pose clear = new Pose(p.x(),p.y()-8,Math.PI/2);
            follow(Step.CLEAR, Paths.line(p,clear).constant(Math.PI/2)
                    .with(Constants.foresightConfig.maxPathSpeed.at(.40)),now);
        }
    }

    private void updateDrive(Pose p, long now) {
        if (path == null) return;
        if (step != Step.LOAD) {
            drive.update();
            return;
        }
        double cap = pickup.stage() == Stage.FLOWER_BACK ? .35 :
                pickup.flowerSpeed(now,goal.y()-p.y(),goal.x()-p.x(),error(p,goal));
        Modifier speed = Constants.foresightConfig.maxPathSpeed.at(cap);
        speed.apply();
        try { drive.update(); } finally { speed.revert(); }
    }

    @Override public void loop() {
        if (step == Step.DONE) {
            telemetry.addData("Stopped", "%s in %.2f s, %d/8 attempts", reason, finishedSeconds, feedAttempts);
            if (firstUprightSeconds >= 0) telemetry.addData("Hive confirmed at", "%.2f s", firstUprightSeconds);
            return;
        }
        localizer.sample();
        Pose p = drive.pose();
        Velocity v = drive.velocity();
        long now = System.nanoTime();
        double t = (now-epoch)*1e-9;
        if (t >= 29.5) {
            finish("Auto deadline");
            return;
        }
        boolean ready = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                && Double.isFinite(p.x()+p.y()+p.heading()+v.vx+v.vy+v.omega);
        if (step == Step.START) ready &= distance(p,home) <= 1.25 && Math.abs(error(p,home)) <= 4;
        boolean paused = sensors.paused();
        if (sensors.waitForDrivePose(now,ready,still(v),p.x(),p.y(),p.heading())) {
            if (!paused) {
                brakedAt = now;
                drive.drivetrain.stop(true);
                idleShooter();
                if (volley != null) volley.update(false,0,0,now);
                gun.pauseTargeting();
                aim.reset(TABLE_TRIM_DEG);
                stable = -1;
            }
            telemetry.addData("Waiting for valid pose",pinpoint.getDeviceStatus());
            if (step != Step.START && now-brakedAt > 1_000_000_000L) finish("Lost Pinpoint");
            return;
        }
        if (paused && step == Step.LOAD) pickup.resumeAfterBrake(now-brakedAt);
        updateDrive(p,now);
        telemetry.addData("1 tip hive down", "%.2f s / %s", t,step);
        telemetry.addData("Pose",p);
        double elapsed = (now-since)*1e-9;
        if (path != null && elapsed > 3.0 + path.curve.length()*.055) {
            finish("Path timeout at " + step);
            return;
        }
        switch (step) {
            case START:
                follow(Step.FORWARD,route[0],now);
                break;
            case FORWARD:
            case RETURN:
                approachShot(p,v,now);
                break;
            case PRELOAD:
            case FLOWER_SHOT:
                shoot(p,v,now,t);
                break;
            case DEPLOY:
                if (elapsed >= .25) follow(Step.DISTANCE,route[1],now);
                break;
            case DISTANCE:
                if (arrived(p,v,now)) {
                    alignment.beginApproach();
                    follow(Step.ALIGN,route[2],now);
                }
                break;
            case ALIGN:
                boolean settled = arrived(p,v,now);
                if (step == Step.DONE) return;
                if (!alignment.waiting(this,drive,goal,p,settled,now) && settled)
                    startPickup(p,now);
                break;
            case LOAD:
                collect(p,v,now);
                break;
            case CLEAR:
                if (arrived(p,v,now)) {
                    loader.drive();
                    follow(Step.RETURN,AutoPaths.RED.hiveDownReturn(p),now);
                }
                break;
            case CLOSE:
                if (elapsed >= .18) park(p,now);
                break;
            case PARK:
                if (hiveTimedOut) telemetry.addLine("Hive timeout - direct park");
                if (arrived(p,v,now)) finish(hiveTimedOut ? "Parked after Hive timeout" : "Parked");
                break;
        }
    }

    private void finish(String why) {
        if (step == Step.DONE) return;
        finishedSeconds = epoch == 0 ? 0 : (System.nanoTime()-epoch)*1e-9;
        if (volley != null) feedAttempts += volley.attempts();
        reason = why;
        step = Step.DONE;
        if (drive != null) brake();
        alignment.stop();
        if (initialized) {
            idleShooter();
            inventory.off();
            loader.stow();
            gun.setAutoFlywheelFeedforward(Constants.TURRET_FLYWHEEL_KF);
            gun.stopTracking();
        }
        field.clear();
        RobotLog.ii("HiveDown","%s at %.3f s, first upright %.3f s, attempts %d/8",
                why,finishedSeconds,firstUprightSeconds,feedAttempts);
    }

    @Override public void stop() { finish("SDK stop"); }
}
