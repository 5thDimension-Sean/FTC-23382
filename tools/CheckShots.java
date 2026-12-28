import org.firstinspires.ftc.teamcode.pedro.PairBlocker;
import org.firstinspires.ftc.teamcode.pedro.FlowerAlign;
import org.firstinspires.ftc.teamcode.pedro.FlowerApproach;
import org.firstinspires.ftc.teamcode.pedro.FlowerApproach.Action;
import org.firstinspires.ftc.teamcode.pedro.subsystem.HiveTarget;
import org.firstinspires.ftc.teamcode.pedro.subsystem.HiveTarget.Row;
import org.firstinspires.ftc.teamcode.pedro.subsystem.TurretTravel;
import org.firstinspires.ftc.teamcode.pedro.ShotTable;
import org.firstinspires.ftc.teamcode.pedro.TeleOpGuard;
import org.firstinspires.ftc.teamcode.pedro.HiveAutoShot;
import org.firstinspires.ftc.teamcode.pedro.FlywheelReadiness;
import org.firstinspires.ftc.teamcode.pedro.PollenSequence;

/** Standalone math checks. Synthetic samples are unrelated to robot calibration. */
public class CheckShots {
    private static void check(double expected, double actual) {
        if (!(Math.abs(expected - actual) < 1e-6)) {
            throw new AssertionError("Expected " + expected + ", got " + actual);
        }
    }

    private static void checkTagTargets() {
        long ms = 1_000_000L;
        for (boolean blue : new boolean[]{false, true}) {
            for (int id = 29; id <= 46; id++) {
                Row expected = blue ? (id >= 38 && id <= 41 ? Row.AUDIENCE
                        : id >= 42 && id <= 45 ? Row.SCORING_TABLE : Row.UNKNOWN)
                        : (id >= 34 && id <= 37 ? Row.AUDIENCE
                        : id >= 30 && id <= 33 ? Row.SCORING_TABLE : Row.UNKNOWN);
                if (HiveTarget.rowForId(blue, id) != expected) throw new AssertionError("Tag " + id);
            }
            HiveTarget t = new HiveTarget();
            if (t.update(blue, false, Row.AUDIENCE, 1, 0)
                    || t.update(blue, false, Row.AUDIENCE, 1, ms) || t.confirmed()
                    || !t.update(blue, false, Row.AUDIENCE, 2, 2*ms) || !t.confirmed())
                throw new AssertionError("Two frames override hint");
            t.update(blue, true, Row.SCORING_TABLE, 3, 3*ms);
            if (t.permitsFeed(true, false, 3*ms)
                    || t.update(blue, true, Row.SCORING_TABLE, 4, 4*ms) || !t.confirmed())
                throw new AssertionError("Switch to table");
            t.update(blue, true, Row.UNKNOWN, Double.NaN, 5*ms);
            if (t.permitsFeed(false, true, 5*ms) || !t.permitsFeed(true, true, 204*ms)
                    || !t.permitsFeed(true, true, 304*ms) || t.permitsFeed(true, true, 305*ms))
                throw new AssertionError("Continue only an active burst for at most 300 ms");
            t.update(blue, true, Row.AMBIGUOUS, 5, 304*ms);
            if (t.confirmed() || t.permitsFeed(true, false, 304*ms)
                    || !t.update(blue, true, Row.UNKNOWN, Double.NaN, 305*ms))
                throw new AssertionError("Expired selection");
            t.update(blue, false, Row.AUDIENCE, 6, 310*ms);
            t.update(!blue, false, Row.AUDIENCE, 7, 315*ms);
            if (t.confirmed()) throw new AssertionError("Alliance change");
            t.reset();
            t.update(!blue, false, Row.AUDIENCE, 8, 320*ms);
            if (t.confirmed()) throw new AssertionError("Paused camera");
        }
        if (HiveTarget.classify(true,true,false,false) != Row.AMBIGUOUS
                || HiveTarget.classify(true,false,true,false) != Row.AMBIGUOUS
                || HiveTarget.classify(false,true,false,true) != Row.UNKNOWN
                || HiveTarget.classify(false,true,true,false) != Row.SCORING_TABLE
                || HiveTarget.classify(true,false,false,true) != Row.AUDIENCE)
            throw new AssertionError("Tag orientation conflict");
    }

    private static void checkAutoShots() {
        // Home and top-wall poses on both sides. Apply the measured pivot offset.
        for (double[] mark : new double[][] {
                {33, 7, 180, 57.5, 53, 1440, 6},
                {111, 137, 0, 84.5, 91, 1441, -6},
                {46.5, 127, 90, 57.5, 91, 1423.125, .9375},
                {97.5, 17, 270, 84.5, 53, 1423.125, -.9375}}) {
            double h = Math.toRadians(mark[2]);
            double px = mark[0] + ((6.65447-34.71248)*Math.cos(h)+.175*Math.sin(h))/25.4;
            double py = mark[1] + ((6.65447-34.71248)*Math.sin(h)-.175*Math.cos(h))/25.4;
            ShotTable.Solution shot = ShotTable.HIVE_V1.trialShot(mark[3]-px, mark[4]-py, 0, 0, false, 0);
            check(mark[5], shot.tps + ShotTable.trialZoneAdjustment(true, mark[0], mark[1], false));
            check(mark[6], ShotTable.trialAimShift(mark[0], mark[1], mark[3]));
        }
        if (!HiveAutoShot.onFinalApproach(0,-6,2*Math.PI,0,-10,0)
                || !HiveAutoShot.onFinalApproach(0,6,0,0,10,0)
                || HiveAutoShot.onFinalApproach(9,0,0,8,0,0)
                || HiveAutoShot.onFinalApproach(6,0,0,-10,0,0)
                || HiveAutoShot.onFinalApproach(6,0,0,13,0,0)
                || HiveAutoShot.onFinalApproach(6,0,.1,8,0,0)
                || HiveAutoShot.onFinalApproach(6,0,0,8,0,.2)) throw new AssertionError("Approach gate");
        ShotTable.Solution s = ShotTable.HIVE_V1.trialShot(60,0,0,8,false,0);
        HiveAutoShot auto = new HiveAutoShot();
        long ms = 1_000_000L;
        if (auto.feed(true,true,false,false,s,1450,1450,0,0)
                || auto.feed(true,true,false,false,s,1450,1450,99*ms,0)
                || !auto.feed(true,true,false,false,s,1450,1410,100*ms,8)
                || !auto.feed(true,true,false,false,s,1450,1360,110*ms,8)
                || auto.command(1450,1360,110*ms) != 1450
                || auto.feed(true,false,false,false,s,1450,1450,120*ms,0)
                || auto.feed(true,true,false,false,s,1450,1450,130*ms,0)
                || !auto.feed(true,true,false,false,s,1450,1450,240*ms,0)
                || auto.feed(true,true,false,true,s,1450,1450,250*ms,0)
                || auto.feed(true,true,false,false,null,1450,1450,500*ms,0)
                || auto.feed(false,true,false,false,s,1450,1450,700*ms,0)) throw new AssertionError("Auto feed");
        if (auto.feed(true,false,true,false,s,1440,1440,800*ms,0)
                || auto.feed(true,true,false,false,s,1440,1440,900*ms,0)
                || !auto.feed(true,true,false,false,s,1440,1440,1000*ms,0)
                || !auto.feed(true,false,true,false,s,1440,1360,1010*ms,0)
                || !auto.feed(true,false,true,false,s,1440,1340,1150*ms,0)
                || auto.feed(true,false,true,false,s,1440,1440,1151*ms,0)
                || auto.feed(true,true,false,false,s,1440,1440,1200*ms,0)
                || !auto.feed(true,true,false,false,s,1440,1440,1300*ms,0)
                || auto.feed(true,false,false,false,s,1440,1440,1301*ms,0)
                || auto.feed(true,false,true,false,s,1440,1440,1302*ms,0)) {
            throw new AssertionError("Missing frames must never start/restart feed or mask a contrary reading");
        }
        System.out.println("3TIP home, wall, rolling shot, feed interlocks and rapid fire passed");
    }

    // Times relative to 19:50:21.726 in the IMG_8550 run. The first
    // confirmed frame after the dropout was at +346 ms, feed at +736 ms.
    private static void checkCornerStop() {
        long ms = 1_000_000L;
        TeleOpGuard guard = new TeleOpGuard();
        if (guard.settled(-42.9, 0) || guard.settled(-42.9, 311*ms))
            throw new AssertionError("Wait for physical settling");
        guard.breakSequence();
        if (guard.settled(-42.9, 346*ms) || !guard.settled(-42.9, 453*ms))
            throw new AssertionError("Tag loss restarted the physical settling clock");
        FlywheelReadiness wheel = new FlywheelReadiness();
        HiveTarget tags = new HiveTarget();
        tags.update(true, false, Row.SCORING_TABLE, 1, 700*ms);
        tags.update(true, false, Row.SCORING_TABLE, 2, 736*ms);
        if (guard.refreshed() || !wheel.driverFeed(tags.permitsFeed(false, false, 736*ms),
                1460, 1480, 736*ms, false))
            throw new AssertionError("Ready first shot on existing aim before a new fix");
        tags.update(true, false, Row.UNKNOWN, Double.NaN, 940*ms);
        if (!wheel.driverFeed(tags.permitsFeed(true, true, 940*ms), 1480, 1380, 940*ms, false)
                || wheel.driverFeed(tags.permitsFeed(true, true, 1040*ms), 1480, 1480, 1040*ms, false))
            throw new AssertionError("Transient loss versus expired tag during rapid fire");
        guard.referenceUpdated();
        if (!guard.refreshed()) throw new AssertionError("Background fix");
        guard.resetStop();
        if (guard.refreshed()) throw new AssertionError("Old stop retained");
        guard.settled(10, 1100*ms);
        if (guard.settled(16, 1520*ms) || guard.settled(16, 1600*ms))
            throw new AssertionError("Turret movement must restart camera settling");
    }

    private static void checkDriverGuards() {
        long ms = 1_000_000L;
        TeleOpGuard guard = new TeleOpGuard();
        check(1280, TeleOpGuard.restart(1468, 1280));
        check(1468, TeleOpGuard.restart(1468, 1600));
        check(0, TeleOpGuard.restart(1468, Double.NaN));
        check(122, TeleOpGuard.aim(122.4, 122, true));
        check(122.4, TeleOpGuard.aim(122.4, 122, false));
        check(123, TeleOpGuard.aim(123, 122, true));
        if (guard.poseReady(false, 0) || guard.poseReady(true, 149*ms)
                || !guard.poseReady(true, 150*ms) || guard.faults() != 1)
            throw new AssertionError("Pinpoint fault hold");
        if (!guard.accept(0, 0) || !guard.accept(.7, 0) || guard.accept(.7, 0)
                || guard.accept(Double.NaN, 0) || guard.rejected() != 2)
            throw new AssertionError("Cumulative tag drift");
        if (!guard.freeze(true, true) || !guard.freeze(true, false) || guard.freeze(false, false))
            throw new AssertionError("Burst lock through recovery");
        guard.resetStop();
        if (guard.accept(13, 0) || !guard.accept(7, 0))
            throw new AssertionError("Reacquisition after movement");
        guard.resetStop();
        if (guard.accept(15, 0) || guard.accept(15, .1) || guard.accept(15, .2))
            throw new AssertionError("Early relock");
        guard.breakSequence();
        if (guard.accept(15, .3) || guard.accept(15, .1) || guard.accept(15, .2)
                || !guard.accept(15, 0) || guard.accept(15, 0))
            throw new AssertionError("Consensus after movement, then drift limit");
        guard.resetStop();
        for (int i=0; i<8; i++) if (guard.accept(25, 0) || guard.accept(15, i*2))
            throw new AssertionError("Oversized or walking correction");
        double pitch = Math.PI / 4;
        check(0, TeleOpGuard.fieldRight(-Math.PI/2, false, 13, 13, 0, 0, pitch));
        check(0, TeleOpGuard.fieldRight(Math.PI/2, true, 13, 13, 0, 0, pitch));
        check(0, TeleOpGuard.fieldRight(Math.PI/4, true, 13, 13/Math.sqrt(2), 6.5, 6.5, pitch));
        if (Double.isFinite(TeleOpGuard.fieldRight(0, true, 3.75, 3.75, 0, 0, pitch))
                || Double.isFinite(TeleOpGuard.fieldRight(0, true, 13, 13, 0, 5, pitch)))
            throw new AssertionError("Bad tag geometry");
        guard.observeHeading(Math.toRadians(179));
        guard.observeHeading(Math.toRadians(-179));
        if (Double.isFinite(guard.zoneHeading(Double.NaN))) throw new AssertionError("Early field axis");
        guard.observeHeading(Math.PI);
        check(Math.PI, guard.zoneHeading(Double.NaN));
        check(0, guard.zoneHeading(0));
        guard.referenceUpdated();
        guard.freeze(true, true);
        guard.requestTrackingReset(0);
        if (!guard.reacquiring() || guard.refreshed() || guard.freeze(true, false)
                || Double.isFinite(guard.zoneHeading(Double.NaN)) || guard.settled(15, 0)
                || guard.settled(15, 449*ms) || !guard.settled(15, 450*ms))
            throw new AssertionError("Reset must discard lock and wait for fresh observations");
        guard.resetStop();
        if (!guard.reacquiring() || !guard.keepCameraAngle(1999*ms, false)
                || guard.keepCameraAngle(2000*ms, false) || !guard.keepCameraAngle(2100*ms, true))
            throw new AssertionError("Preserve visible Hive during reacquisition");
        guard.referenceUpdated();
        if (guard.reacquiring() || guard.keepCameraAngle(2200*ms, true))
            throw new AssertionError("Resume tracking after a fresh fix");
        check(-2, ShotTable.redNectarTrimDegrees(129.1, 136.9, false, false));
        check(-1, ShotTable.redNectarTrimDegrees(123, 130, false, false));
        check(0, ShotTable.redNectarTrimDegrees(120, 135, false, false));
        check(0, ShotTable.redNectarTrimDegrees(134, 119, false, false));
        check(0, ShotTable.redNectarTrimDegrees(130, 135, true, false));
        check(0, ShotTable.redNectarTrimDegrees(130, 135, false, true));
        check(0, ShotTable.redNectarTrimDegrees(Double.NaN, 135, false, false));
        check(-6, ShotTable.trialAimShift(130, 135, 84.5));
        if (guard.turretReady(189, -169, false, 0) || guard.turretReady(-169, -164, true, 40*ms)
                || guard.turretReady(-164, -164, true, 749*ms) || !guard.turretReady(-164, -164, true, 750*ms))
            throw new AssertionError("Rear sweep settling");
        FlywheelReadiness gate = new FlywheelReadiness();
        if (gate.driverFeed(true, 1436, 1240, 0, false)
                || !gate.driverFeed(true, 1436, 1436, 20*ms, false)
                || !gate.driverFeed(true, 1436, 1196, 30*ms, false)
                || !gate.driverFeed(true, 1436, 1240, 150*ms, false))
            throw new AssertionError("Qualify once then feed through ball load");
        check(1456, gate.driverCommand(1436, 1240, 150*ms));
        if (!gate.driverFeed(true, 1436, 1196, 650*ms, false)
                || !gate.driverFeed(true, 1600, 1376, 680*ms, true)
                || gate.driverFeed(false, 1436, 1436, 700*ms, false)
                || gate.driverFeed(true, 1436, 1240, 720*ms, false)
                || !gate.driverFeed(true, 1436, 1436, 740*ms, false)
                || gate.driverFeed(true, 1436, 0, 760*ms, false))
            throw new AssertionError("Continuous driver burst, release, rearm and stalled encoder");
        gate = new FlywheelReadiness();
        for (int i=0; i<100; i++) gate.driverCommand(1468, 1440, i*20*ms);
        check(1498, gate.driverCommand(1468, 1440, 2000*ms));
        check(0, gate.driverCommand(0, 1440, 2020*ms));
        check(1468, gate.driverCommand(1468, 1280, 2040*ms));
    }

    private static void checkFireMode() {
        PairBlocker rapid = new PairBlocker(PairBlocker.Mode.RAPID);
        PairBlocker pairs = new PairBlocker(PairBlocker.Mode.PAIRED);
        if (rapid.select(96, true, false, 0) || !pairs.select(32, false, false, 0))
            throw new AssertionError("Explicit autonomous shot overrides field zones");
        for (double x : new double[]{0, 24, 120, 144}) {
            for (double y : new double[]{0, 24, 120, 144}) {
                PairBlocker corner = new PairBlocker();
                if (!corner.select(48, PairBlocker.inCorner(x, y), false, 0)
                        || !corner.select(82, false, false, 1)
                        || corner.select(80, false, false, 2))
                    throw new AssertionError("Corner or exit at " + x + "," + y);
                corner.cycleMode();
                if (corner.select(48, true, false, 3)) throw new AssertionError("Manual rapid");
            }
        }
        for (double outside : new double[]{-1, 24.01, 72, 119.99, 145, Double.NaN}) {
            if (PairBlocker.inCorner(outside, 10) || PairBlocker.inCorner(130, outside))
                throw new AssertionError("False corner");
        }
        PairBlocker transition = new PairBlocker();
        if (!transition.select(60, true, true, 0) || transition.update(true, 1500, 1500, 0))
            throw new AssertionError("Missing corner recovery");
        PairBlocker gate = new PairBlocker();
        long ms = 1_000_000L;
        if (gate.mode() != PairBlocker.Mode.AUTO || gate.select(82, false, 0)
                || gate.select(84.99, false, 0) || !gate.select(85, false, 0)
                || !gate.select(80.01, false, 0) || !gate.select(Double.NaN, false, 0)
                || !gate.update(true, 1500, 1500, 0)
                || gate.select(80, true, 10*ms) || gate.select(83, true, 20*ms)
                || !gate.select(86, true, 30*ms)
                || gate.update(true, 1500, 1500, 30*ms)
                || gate.update(true, 1500, 1500, 429*ms)
                || !gate.update(true, 1500, 1500, 430*ms))
            throw new AssertionError("Auto thresholds or rapid-to-pair recovery");
        gate.cycleMode();
        if (gate.mode() != PairBlocker.Mode.RAPID || gate.select(96, false, 0))
            throw new AssertionError("Forced rapid");
        gate.cycleMode();
        if (gate.mode() != PairBlocker.Mode.PAIRED || !gate.select(48, false, 0))
            throw new AssertionError("Forced paired");
        gate.cycleMode();
        if (gate.mode() != PairBlocker.Mode.AUTO || gate.select(82, false, 0))
            throw new AssertionError("Return to auto");
        System.out.println("Auto range switching, recovery and manual modes passed");
    }

    private static void checkPairBlocker() {
        PairBlocker auto = PairBlocker.autonomous(PairBlocker.Mode.AUTO);
        long nanos = 1_000_000L;
        if (!auto.select(90, false, 0)
                || !auto.update(true, 1500, 1500, 0)
                || auto.update(true, 1500, 1500, 100*nanos)
                || !auto.update(true, 1500, 1500, 220*nanos)
                || auto.update(true, 1500, 1500, 320*nanos)
                || auto.update(true, 1500, 1500, 400*nanos)
                || auto.update(true, 1500, 1500, 619*nanos)
                || !auto.update(true, 1500, 1500, 620*nanos))
            throw new AssertionError("Audience auto must wait 300 ms between pairs");
        PairBlocker gate = new PairBlocker();
        long ms = 1_000_000L;
        if (gate.update(false, 1500, 1500, 0)
                || !gate.update(true, 1500, 1500, 10*ms)
                || !gate.update(true, 1500, 1340, 109*ms)
                || gate.update(true, 1500, 1340, 110*ms)
                || gate.update(true, 1500, 1400, 229*ms)
                || !gate.update(true, 1500, 1400, 230*ms)
                || !gate.update(true, 1500, 1360, 329*ms)
                || gate.update(true, 1500, 1360, 330*ms)
                || gate.update(true, 1500, 1500, 360*ms)
                || gate.update(true, 1500, 1500, 729*ms)
                || gate.update(true, 1500, 1420, 730*ms)
                || gate.update(true, 1500, 1500, 1300*ms)
                || gate.update(true, 1500, 1500, 1379*ms)
                || !gate.update(true, 1500, 1500, 1380*ms)
                || gate.update(false, 1500, 1500, 1400*ms)
                || !gate.update(true, 1500, 1500, 1410*ms)
                || gate.update(true, 1500, Double.NaN, 1420*ms))
            throw new AssertionError("TeleOp pair timing, recovery or cancel");
    }

    private static FlowerAlign.Frame posts(int center) {
        FlowerAlign.Frame f = new FlowerAlign.Frame();
        f.add(1, center - 16, 100, 8, 90);
        f.add(1, center + 16, 102, 9, 88);
        return f;
    }

    private static void checkFlower() {
        FlowerAlign a = new FlowerAlign();
        long ms = 1_000_000L;
        for (int center : new int[]{30, 160, 168, 280}) {
            a.reset();
            a.observe(posts(center), 0);
            if (a.strafeRight(0) != 0) throw new AssertionError("Unconfirmed flower");
            a.observe(posts(center), 80*ms);
            double command = a.strafeRight(100*ms);
            if (Math.abs(command) > 0.20 || (center < 152 ? command >= 0
                    : center > 168 ? command <= 0 : command != 0))
                throw new AssertionError("Flower direction");
            if (a.strafeRight(281*ms) != 0) throw new AssertionError("Stale flower");
        }
        a.observe(posts(230), 400*ms);
        a.observe(posts(230), 480*ms);
        FlowerAlign.Frame one = new FlowerAlign.Frame();
        one.add(1, 210, 100, 8, 80);
        one.add(2, 240, 100, 8, 80);
        a.observe(one, 560*ms);
        if (a.strafeRight(560*ms) != 0) throw new AssertionError("Missing post");
        a.observe(posts(230), 640*ms);
        FlowerAlign.Frame many = posts(230);
        many.add(1, 260, 100, 8, 80);
        a.observe(many, 720*ms);
        if (a.strafeRight(720*ms) != 0) throw new AssertionError("Ambiguous posts");
        FlowerAlign.Frame clipped = new FlowerAlign.Frame();
        clipped.add(1, 232, 8, 44, 16);
        clipped.add(1, 122, 7, 40, 14);
        a.observe(clipped, 800*ms);
        if (a.confirmedCenter(800*ms) >= 0) throw new AssertionError("Unconfirmed clipped posts");
        a.observe(clipped, 880*ms);
        if (a.confirmedCenter(880*ms) != 177 || a.strafeRight(880*ms) <= 0)
            throw new AssertionError("Low mount midpoint");
        if (a.confirmedCenter(1081*ms) >= 0) throw new AssertionError("Expired midpoint");
        for (int[] pair : new int[][]{{110,100,210,100}, {110,8,130,8}, {110,8,310,8}}) {
            FlowerAlign.Frame noise = new FlowerAlign.Frame();
            noise.add(1, pair[0], pair[1], 40, 16);
            noise.add(1, pair[2], pair[3], 40, 16);
            a.reset();
            a.observe(noise, 0);
            a.observe(noise, 80*ms);
            if (a.confirmedCenter(80*ms) >= 0) throw new AssertionError("Invalid clipped pair");
        }
        FlowerApproach auto = new FlowerApproach();
        if (auto.update(0, true, 0, -1) != Action.WAIT
                || auto.update(80*ms, true, 0, 177) != Action.NUDGE
                || auto.offset() != .45 || auto.update(160*ms, false, .3, 160) != Action.WAIT
                || auto.update(320*ms, true, .4, 164) != Action.LOCK || auto.offset() != .4)
            throw new AssertionError("Flower lock");
        auto.reset();
        if (auto.update(0, true, -.5, 110) != Action.NUDGE || auto.offset() != -.65
                || auto.update(500*ms, true, -.6, -1) != Action.RESTORE || auto.offset() != 0
                || auto.update(520*ms, false, -.3, 165) != Action.WAIT
                || auto.update(640*ms, true, 0, 165) != Action.PLANNED)
            throw new AssertionError("Flower timeout after correction");
        auto.reset();
        if (auto.update(0, true, 0, -1) != Action.WAIT
                || auto.update(500*ms, true, 0, -1) != Action.PLANNED)
            throw new AssertionError("No green fallback");
        System.out.println("Flower centering, clipped posts, stale targets, auto lock and fallback passed");
    }

    public static void main(String[] args) {
        checkFlower();
        checkFireMode();
        checkPairBlocker();
        checkCornerStop();
        checkDriverGuards();
        checkTagTargets();
        checkAutoShots();
        check(0.274, TurretTravel.servoPosition(90));
        check(0.500, TurretTravel.servoPosition(0));
        check(0.732, TurretTravel.servoPosition(-90));
        check(0.837, TurretTravel.servoPosition(-135));
        check(0.860193, TurretTravel.servoPosition(-144.94));
        check(0.898833, TurretTravel.servoPosition(-161.5));
        check(0.942, TurretTravel.servoPosition(-180));
        check(-180, TurretTravel.angleDegrees(0.942));
        check(0.022889, TurretTravel.servoPosition(200));
        check(0.965333, TurretTravel.servoPosition(-200));
        for (int angle = -190; angle <= 190; angle++) {
            check(angle, TurretTravel.angleDegrees(TurretTravel.servoPosition(angle)));
        }
        check(181, TurretTravel.nearest(-179, 179));
        check(-181, TurretTravel.nearest(179, -179));
        check(190, TurretTravel.nearest(-170, 189));
        check(-190, TurretTravel.nearest(170, -189));
        check(-169, TurretTravel.nearest(191, 190));
        check(169, TurretTravel.nearest(-191, -190));
        check(180, TurretTravel.nearest(-180, 179));
        check(-180, TurretTravel.nearest(180, -179));
        check(175, TurretTravel.nearest(535, Double.NaN));
        for (int previous = -190; previous <= 190; previous++) {
            for (int angle = -360; angle <= 360; angle++) {
                double chosen = TurretTravel.nearest(angle, previous);
                check(0, Math.IEEEremainder(chosen - angle, 360));
                if (Math.abs(chosen) > 190) throw new AssertionError("Outside turret travel");
                for (int other = angle - 360; other <= angle + 360; other += 360) {
                    if (Math.abs(other) <= 190 && Math.abs(other - previous) < Math.abs(chosen - previous))
                        throw new AssertionError("Longer turret path");
                }
            }
        }
        ShotTable trial = ShotTable.HIVE_V1;
        for (double x : new double[]{48, 72, 96}) {
            for (double y = 0; y <= 144; y++) {
                check(-20, ShotTable.trialZoneAdjustment(true, x, y, false));
                check(0, ShotTable.trialAimShift(x, y, 57.5));
                check(0, ShotTable.trialAimShift(x, y, 84.5));
            }
        }
        for (double edge : new double[]{42, 102}) {
            check(0, ShotTable.trialZoneAdjustment(true, edge, 72, true));
            check(-20, ShotTable.trialZoneAdjustment(true, 72, edge, true));
        }
        for (double edge : new double[]{45, 99}) {
            check(-10, ShotTable.trialZoneAdjustment(true, edge, 72, false));
            check(-10, ShotTable.trialZoneAdjustment(true, edge, 144, false));
        }
        check(3, ShotTable.trialAimShift(45, 72, 84.5));
        check(-3, ShotTable.trialAimShift(99, 72, 84.5));
        check(0, ShotTable.trialAimShift(81.5, 132, 84.5));
        check(0, ShotTable.trialAimShift(87.5, 132, 84.5));
        for (double x = 0; x < 144; x += .1) {
            if (Math.abs(ShotTable.trialAimShift(x, 132, 84.5)
                    - ShotTable.trialAimShift(x + .1, 132, 84.5)) > .151
                    || Math.abs(ShotTable.trialZoneAdjustment(true, x, 72, false)
                    - ShotTable.trialZoneAdjustment(true, x + .1, 72, false)) > 1.001) {
                throw new AssertionError("Unexpected trial transition");
            }
        }
        check(0, ShotTable.trialZoneAdjustment(false, 72, 72, false));
        check(-20, ShotTable.trialZoneAdjustment(false, 0, 0, true));
        for (double opening : new double[]{57.5, 84.5}) {
            for (double y : new double[]{12, 132}) {
                check(6, ShotTable.trialAimShift(24, y, opening));
                check(-6, ShotTable.trialAimShift(120, y, opening));
                check(0, ShotTable.trialAimShift(opening, y, opening));
            }
            check(0, ShotTable.trialAimShift(48, 96, opening));
            check(0, ShotTable.trialAimShift(72, 72, opening));
        }
        check(90.5, 84.5 + ShotTable.trialAimShift(24, 132, 84.5));
        check(78.5, 84.5 + ShotTable.trialAimShift(120, 132, 84.5));
        check(1420, trial.trialShot(36, 0, 0, 0, false, 0).tps
                + ShotTable.trialZoneAdjustment(true, 60, 85, false));
        // The Wi-Fi log showed zero lead on every unaligned trial sample.
        check(1440, trial.trialShot(52, 0, 0, 0, false, 0).tps);
        check(1460, trial.trialShot(60, 0, 0, 0, false, 0).tps);
        check(1500, trial.trialShot(70, 0, 0, 0, false, 0).tps);
        check(1572, trial.trialShot(76, 0, 0, 0, false, 0).tps);
        check(1590, trial.trialShot(77.5, 0, 0, 0, false, 0).tps);
        check(1594, trial.trialShot(78.4, 0, 0, 0, false, 0).tps);
        check(0, ShotTable.rapidFeedBoost(54, true, 72, 12));
        check(10, ShotTable.rapidFeedBoost(64, false, 0, 0));
        check(20, ShotTable.rapidFeedBoost(74, false, Double.NaN, Double.NaN));
        check(0, ShotTable.rapidFeedBoost(45, false, 0, 0));
        check(0, ShotTable.rapidFeedBoost(45, true, -1, 12));
        check(0, ShotTable.rapidFeedBoost(Double.NaN, true, 12, 12));
        check(10, ShotTable.rapidFeedBoost(45, true, 36, 130));
        for (double x : new double[]{24, 120}) {
            for (double y : new double[]{24, 120}) {
                check(20, ShotTable.rapidFeedBoost(45, true, x, y));
                check(20, ShotTable.rapidFeedBoost(97, true, x, y));
            }
        }
        check(0, ShotTable.cornerTestBoost(77.5));
        check(0, ShotTable.cornerTestBoost(90));
        check(30, ShotTable.cornerTestBoost(93.32));
        check(60, ShotTable.cornerTestBoost(96.64));
        check(60, ShotTable.cornerTestBoost(97));
        check(60, ShotTable.cornerTestBoost(97.01));
        double previous = 0;
        for (int i = 1; i <= 1440; i++) {
            double d = i / 10.0;
            ShotTable.Solution shot = trial.teleOpShot(d, 0, 0, 0, false, 0);
            double target = shot.tps + ShotTable.cornerTestBoost(shot.distance);
            if (target < previous || shot.estimated != (d < 36 || d > 97))
                throw new AssertionError("TeleOp extension at " + d);
            if (d >= 36 && d <= 97) check(trial.trialShot(d,0,0,0,false,0).tps,shot.tps);
            previous = target;
        }
        check(1410, trial.teleOpShot(24,0,0,0,false,0).tps);
        check(1752, trial.teleOpShot(110,0,0,0,false,0).tps + ShotTable.cornerTestBoost(110));
        if (trial.teleOpShot(96,0,-10,0,false,0) == null
                || trial.teleOpShot(125,0,0,0,true,0) == null
                || trial.teleOpShot(0,0,0,0,false,0) != null
                || trial.teleOpShot(145,0,0,0,false,0) != null
                || trial.teleOpShot(45,0,Double.NaN,0,false,0) != null)
            throw new AssertionError("TeleOp intercept bounds");
        check(0, ShotTable.cornerTestBoost(Double.NaN));
        check(1640, trial.trialShot(90, 0, 0, 0, false, 0).tps);
        check(1640, trial.trialShot(96.6, 0, 0, 0, false, 0).tps);
        check(1640, trial.trialShot(49.5, 83, 0, 0, false, 0).tps);
        check(1640, trial.trialShot(97, 0, 0, 0, false, 0).tps);
        ShotTable.Solution far = trial.trialShot(92, 0, 0, 10, false, 0);
        check(1640, far.tps);
        check(-10 * far.leadSeconds, far.offsetY);
        if (trial.trialShot(97.01, 0, 0, 0, false, 0) != null
                || trial.trialShot(96.6, 0, -2, 0, false, 0) != null
                || trial.trialShot(96.6, 0, 0, 0, true, 0) != null) {
            throw new AssertionError("Corner range gate");
        }
        check(1524, trial.trialShot(52, 0, 0, 0, true, -4).tps);
        for (int xSign : new int[]{-1, 1}) for (int ySign : new int[]{-1, 1}) {
            ShotTable.Solution unaligned = trial.trialShot(xSign*36, ySign*48,
                    -ySign*16, xSign*12, false, 0);
            check(ySign*16*unaligned.leadSeconds, unaligned.offsetX);
            check(-xSign*12*unaligned.leadSeconds, unaligned.offsetY);
            check(1469, unaligned.tps);
        }
        if (trial.trialShot(45, 0, Double.NaN, 0, false, 0) != null
                || trial.trialShot(90, 0, -20, 0, false, 0) != null) {
            throw new AssertionError("Invalid trial intercept");
        }
        FlywheelReadiness recovery = new FlywheelReadiness();
        if (recovery.trialFeed(true, 1600, 1554, 100000000L, true)
                || !recovery.trialFeed(true, 1600, 1555, 120000000L, true)
                || !recovery.trialFeed(true, 1620, 1550, 140000000L, true)
                || !recovery.trialFeed(true, 1620, 1540, 160000000L, true)
                || recovery.trialFeed(true, 1620, 1399, 180000000L, true)) {
            throw new AssertionError("Moving entry and deep dip cutoff");
        }
        FlywheelReadiness trace = new FlywheelReadiness();
        // Replay the 1436 TPS burst, including the 1240 TPS trough.
        if (trace.trialFeed(true,1436,1240,0,false)
                || !trace.trialFeed(true,1436,1436,1000000L,false)
                || !trace.trialFeed(true,1436,1340,35000000L,false)
                || !trace.trialFeed(true,1436,1240,213000000L,false)
                || !trace.trialFeed(true,1436,1340,372000000L,false)
                || !trace.trialFeed(true,1436,1400,481000000L,false)
                || !trace.trialFeed(true,1436,1260,500000000L,false)
                || trace.trialFeed(true,1436,1260,950000000L,false)
                || trace.trialFeed(true,1436,1330,970000000L,false)
                || !trace.trialFeed(true,1436,1436,990000000L,false)
                || trace.trialFeed(true,1630,1436,1000000000L,true)) {
            throw new AssertionError("Rapid burst, timeout or changed shot demand");
        }
        check(1436, trace.trialCommand(1436,1240,213000000L));
        check(1436, trace.trialCommand(1436,1340,372000000L));
        check(0, trace.trialCommand(0,0,570000000L));
        check(1630, trace.trackingTarget(true,3,true,1630,0));
        check(1630, trace.trackingTarget(true,3,false,1410,400000000L));
        check(1520, trace.trackingTarget(true,3,false,1410,650000000L));
        check(1410, trace.trackingTarget(true,3,false,1410,900000000L));
        check(1630, trace.trackingTarget(true,3,true,1630,910000000L));
        check(1410, trace.trackingTarget(true,2,false,1410,920000000L));
        check(1630, trace.trackingTarget(true,2,true,1630,930000000L));
        check(0, trace.trackingTarget(false,2,false,0,940000000L));
        check(1410, trace.trackingTarget(true,2,false,1410,950000000L));
        if (recovery.trialFeed(true, 1620, Double.NaN, 520000000L, true)
                || recovery.trialFeed(false, 1620, 1620, 530000000L, true)
                || recovery.trialFeed(true, 1620, 1620, 540000000L, false)) {
            throw new AssertionError("Trial invalid, disarmed or stationary");
        }
        check(1524, trial.trialIntercept(48, 0, 0, 0, 0).tps);
        check(1524, trial.trialIntercept(52, 0, 0, 0, -4).tps);
        check(1460, trial.trialIntercept(36, 0, 0, 0, 0).tps);
        check(1861, trial.trialIntercept(90, 0, 0, 0, 0).tps);
        check(1538.5, trial.ticksPerSecond(50));
        check(1510, trial.record(48, 1510).trialIntercept(48, 0, 0, 0, 0).tps);
        for (int dir : new int[]{-1, 1}) {
            ShotTable.Solution s = trial.trialIntercept(48, 0, 0, dir * 20, 0);
            check(1538, s.tps);
            check(0, s.offsetX);
            check(-dir * 20 * s.leadSeconds, s.offsetY);
            check(Math.hypot(48, s.offsetY), s.distance);
        }
        ShotTable.Solution moving = trial.trialIntercept(36, 48, -8, 10, 0);
        check(8 * moving.leadSeconds, moving.offsetX);
        check(-10 * moving.leadSeconds, moving.offsetY);
        if (trial.trialIntercept(36, 0, 10, 0, 0) != null
                || trial.trialIntercept(90, 0, -10, 0, 0) != null
                || trial.trialIntercept(60, 0, Double.NaN, 0, 0) != null) {
            throw new AssertionError("Unsupported Hive trial solution");
        }
        ShotTable table = new ShotTable(new double[][] {
            {10, 100, 0.5}, {30, 200, 0.5}, {40, 400, 0}
        });
        check(100, table.ticksPerSecond(10));
        check(150, table.ticksPerSecond(20));
        check(200, table.ticksPerSecond(30));
        check(300, table.ticksPerSecond(35));
        check(400, table.ticksPerSecond(40));
        for (double d : new double[] {9, 41, Double.NaN}) {
            if (!Double.isNaN(table.ticksPerSecond(d))) throw new AssertionError("Unexpected extrapolation");
        }
        check(120, table.solve(20, 0, 10, 0, 0.1).tps);
        check(180, table.solve(20, 0, -10, 0, 0.1).tps);
        ShotTable.Solution lateral = table.solve(20, 0, 0, 10, 0.1);
        check(-6, lateral.offsetY);
        check(Math.hypot(20, 6), lateral.distance);
        check(0, table.solve(35, 0, 3, 0, 0).leadSeconds);
        check(0, table.solve(11, 0, 10, 0, 0).leadSeconds);
        check(0, table.solve(20, 0, Double.NaN, 0, 0).leadSeconds);
        try {
            new ShotTable(new double[][] {{20, 100, 0}, {20, 200, 0}});
            throw new AssertionError("Duplicate distance accepted");
        } catch (IllegalArgumentException expected) { }
        FlywheelReadiness gate = new FlywheelReadiness();
        long ms = 1_000_000L;
        PollenSequence stack = new PollenSequence();
        for (int t = 0; t <= 500; t += 50) {
            stack.observe(true, t >= 150 && t <= 300 ? 4.66 : 3.7, 10, t*ms);
            if (stack.stacked()) throw new AssertionError("Spaced pollen");
        }
        PollenSequence three = new PollenSequence();
        for (int t = 0; t <= 300; t += 50) {
            three.observe(true, 4.3, 10, t*ms);
            if (three.stacked() != (t == 300)) throw new AssertionError("Three pollen timing");
        }
        three.observe(false, 4.3, 10, 320*ms);
        if (three.stacked()) throw new AssertionError("Stack carried into next load");
        stack.observe(true, 9, 0, 510*ms);
        stack.observe(true, 9, 101, 540*ms);
        for (int t = 550; t <= 700; t += 50) {
            stack.observe(true, 5.5, 10, t*ms);
            if (stack.stacked() != (t == 700)) throw new AssertionError("Stack confirmation");
        }
        FlywheelReadiness continuous = new FlywheelReadiness();
        for (int t = 700; t <= 3100; t += 10) {
            // Four loads spaced 500 ms apart, including the former pulse boundaries.
            double speed = t < 2700 && (t - 700) % 500 >= 100 ? 900 : 1465;
            boolean open = continuous.update(true, 1465, speed, t*ms);
            stack.observe(!open, 5.5, 10, t*ms);
            if (!open || stack.stacked()) throw new AssertionError("Feed interrupted at " + t);
        }
        if (gate.update(true, 1400, 1200, 0)
                || !gate.update(true, 1400, 1380, ms)
                || !gate.update(true, 1400, 1320, 2*ms)
                || !gate.update(true, 1400, 1190, 3*ms)
                || !gate.update(true, 1400, 800, 3*ms)
                || !gate.update(true, 1400, 1380, 4*ms)
                || !gate.update(true, 1500, 1400, 80*ms)
                || !gate.update(true, 1500, 1480, 90*ms)
                || !gate.update(true, 1500, 1500, 169*ms)
                || !gate.update(true, 1500, 1500, 170*ms)
                || gate.update(true, 1500, Double.NaN, 180*ms)
                || gate.update(false, 1500, 1500, 190*ms)
                || gate.update(true, 0, 1500, 200*ms)) {
            throw new AssertionError("Feed latch or reset failed");
        }
        if (!gate.update(true, 1550, 1550, 0)
                || gate.update(true, 1560, 1520, ms) || gate.update(true, 1560, 1600, 2*ms)
                || gate.update(true, 1560, 1540, 3*ms) || !gate.update(true, 1560, 1540, 83*ms)
                || !gate.update(true, 1560, 1530, 84*ms) || !gate.update(true, 1560, 900, 85*ms)
                || !gate.update(true, 1560, 1530, 86*ms) || !gate.update(true, 1560, 1560, 87*ms)
                || !gate.update(true, 1560, 1560, 167*ms) || gate.update(true, 1760, 1560, 168*ms)
                || gate.update(false, 1760, 1760, 169*ms)) {
            throw new AssertionError("Precision or mode transition failed");
        }
        gate = new FlywheelReadiness();
        if (gate.update(true, 1467, 1300, 0) || !gate.update(true, 1467, 1460, ms)
                || !gate.update(true, 1467, 1300, 700*ms)
                || !gate.update(true, 1467, 1320, 1600*ms)
                || gate.update(false, 1467, 1320, 1700*ms)
                || gate.update(true, 1467, 1320, 1800*ms)) {
            throw new AssertionError("Rapid feed must hold through dips and reset on release");
        }
        gate = new FlywheelReadiness();
        if (gate.update(true, 1465, 1500, 0) || gate.update(true, 1465, 1520, 100*ms)
                || !gate.update(true, 1465, 1480, 120*ms) || !gate.update(true, 1465, 1460, 199*ms)
                || !gate.update(true, 1465, 1460, 200*ms) || gate.update(true, 1465, 1520, 220*ms)
                || gate.update(false, 1465, 1460, 240*ms)
                || !gate.update(true, 1465, 1460, 400*ms)) {
            throw new AssertionError("Standalone overspeed or immediate feed failed");
        }
        double cmd = 1465;
        for (int t = 0; t <= 1000; t += 20) {
            cmd = gate.command(1465, cmd + 45, t*ms);
        }
        if (Math.abs(cmd + 45 - 1465) > 5) throw new AssertionError("Sustained overspeed");
        check(1465, gate.command(1465, 1280, 1020*ms));
        check(0, gate.command(0, 1500, 1040*ms));
        check(1460, ShotTable.MATCH.ticksPerSecond(48));
        check(1470, ShotTable.MATCH.ticksPerSecond(54));
        ShotTable legacy = ShotTable.fromV1("48,1560,0;60,1490,0;", false);
        check(1460, legacy.ticksPerSecond(48));
        check(1490, legacy.ticksPerSecond(60));
        check(1490, ShotTable.decode(legacy.encode()).ticksPerSecond(60));
        check(1460, ShotTable.fromV1("", false).ticksPerSecond(48));
        check(1560, ShotTable.fromV1("48,1560,0;60,1490,0;", true).ticksPerSecond(48));
        if (FlywheelReadiness.precision(ShotTable.MATCH.ticksPerSecond(48))) {
            throw new AssertionError("Four feet must use rapid feed");
        }
        check(1480, ShotTable.MATCH.ticksPerSecond(60));
        check(1540, ShotTable.MATCH.ticksPerSecond(65));
        check(1600, ShotTable.MATCH.ticksPerSecond(70));
        check(1699.5, ShotTable.MATCH.ticksPerSecond(76.5));
        ShotTable v2 = ShotTable.decode("48,1490,0;60,1510,0;70,1630,0;83,1790,0;");
        ShotTable migrated = ShotTable.fromV2(v2.encode());
        check(1600, migrated.ticksPerSecond(70));
        for (double d = 80; d <= 90; d += 0.25) {
            check(v2.speedForRange(d, 1420), migrated.speedForRange(d, 1420));
            check(v2.speedForRange(d, 1420), ShotTable.MATCH.speedForRange(d, 1420));
        }
        check(1790, ShotTable.MATCH.ticksPerSecond(83));
        check(1460, ShotTable.MATCH.moving(55, 0, 0, 0, 1420, -7).tps);
        check(1480, ShotTable.MATCH.moving(67, 0, 0, 0, 1420, -7).tps);
        check(ShotTable.MATCH.ticksPerSecond(64 + 10 * .8289), ShotTable.MATCH.moving(71, 0, -10, 0, 1420, -7).tps);
        check(1790, ShotTable.MATCH.speedForRange(85, 1420));
        check(5, ShotTable.MATCH.size());
        check(1600, ShotTable.MATCH.speedForRange(36, 1600));
        check(1450, ShotTable.MATCH.speedForRange(36, 1450));
        check(1460, ShotTable.MATCH.speedForRange(47, 1600));
        gate = new FlywheelReadiness();
        if (gate.update(true, 1450, 0, 0) || gate.update(true, 1450, 80, ms)
                || !gate.update(true, 1450, 1440, 2*ms) || !gate.update(true, 1450, 1440, 82*ms)
                || gate.update(false, 1450, 1440, 83*ms)) {
            throw new AssertionError("RB spin-up failed");
        }
        for (double y : new double[]{32, 112}) {
            check(1520, ShotTable.ownCornerPreset(144 - 108, y, 1570));
            check(1520, ShotTable.ownCornerPreset(36, y, 1570));
            check(1570, ShotTable.ownCornerPreset(108, y, 1570));
            check(1420, ShotTable.ownCornerPreset(36, y, 1420));
            check(1600, ShotTable.MATCH.speedForRange(70, ShotTable.ownCornerPreset(36, y, 1570)));
        }
        check(1420, ShotTable.ownCornerPreset(12, 72, 1420));
        check(1470, ShotTable.INNER_CORNER_TPS);
        for (boolean blue : new boolean[]{true, false}) {
            double x = blue ? 96 : 48;
            double sign = blue ? 1 : -1;
            for (int side : new int[]{-1, 1}) {
                double y = 72 + side * 24;
                if (!ShotTable.inInnerCorner(x, y, blue)
                        || !ShotTable.inInnerCorner(x + sign * 24, y, blue)
                        || !ShotTable.inInnerCorner(x, y + side * 24, blue)
                        || !ShotTable.inInnerCorner(x + sign * 12, y + side * 12, blue)
                        || ShotTable.inInnerCorner(x + sign * 18, y + side * 18, blue)
                        || ShotTable.inInnerCorner(x - sign, y, blue)
                        || ShotTable.inInnerCorner(x, y - side, blue)
                        || ShotTable.inInnerCorner(x, y, !blue)) {
                    throw new AssertionError("Mirrored inner corner geometry");
                }
            }
        }
        for (int i = 0; i <= 144 * 8; i++) {
            double x = i / 8.0;
            check(x, ShotTable.blueMapX(x, true));
            check(x, ShotTable.blueMapX(144 - x, false));
        }
        check(-20, ShotTable.blueScoreTableTrim(ShotTable.blueMapX(116, false), 134));
        check(-20, ShotTable.blueScoreTableTrim(28, 134));
        check(-10, ShotTable.blueScoreTableTrim(24.5, 134));
        check(0, ShotTable.blueScoreTableTrim(24, 124));
        check(0, ShotTable.blueScoreTableTrim(20, 138));
        check(0, ShotTable.blueScoreTableTrim(38, 134));
        check(0, ShotTable.blueScoreTableTrim(28, 10));
        check(60, ShotTable.allianceWallBoost(9, 0, 1460));
        check(100, ShotTable.allianceWallBoost(12, -8, 1420));
        check(50, ShotTable.allianceWallBoost(18, 0, 1420));
        check(25, ShotTable.allianceWallBoost(18, 14, 1420));
        check(0, ShotTable.allianceWallBoost(24, 0, 1420));
        check(0, ShotTable.allianceWallBoost(9, -20, 1420));
        check(0, ShotTable.allianceWallBoost(9, 0, 1570));
        for (int x = 0; x <= 144; x++) {
            int blueX = 144 - x;
            for (int y = 0; y <= 144; y++) {
                double dy = (y <= 72 ? 53 : 91) - y;
                check(ShotTable.allianceWallBoost(x, dy, 1460),
                        ShotTable.allianceWallBoost(144 - blueX, dy, 1460));
            }
        }
        ShotTable empty = new ShotTable(new double[0][]);
        ShotTable saved = empty.record(60, 1500).record(36, 1400);
        check(1450, saved.ticksPerSecond(48));
        ShotTable restored = ShotTable.decode(saved.record(37, 1420).encode());
        check(2, restored.size());
        check(1460, restored.ticksPerSecond(48.5));
        check(1400, saved.ticksPerSecond(36));
        check(1400, empty.moving(48, 0, 0, 0, 1400).tps);
        // Restore the original Hive vector by adding the inherited pivot motion.
        double flight = .7928; // BioBuzz model at 60 in
        for (int quarter = -360; quarter <= 360; quarter++) {
            double ips = quarter / 4.0;
            ShotTable.Solution strafe = ShotTable.MATCH.moving(60, 0, 5, ips, 1450);
            check(-ips * flight, strafe.offsetY);
            check(-5 * flight, strafe.offsetX);
            double range = Math.hypot(60 - 5 * flight, ips * flight);
            check(range, strafe.distance);
            check(ShotTable.MATCH.speedForRange(range, 1450), strafe.tps);
        }
        ShotTable custom = ShotTable.MATCH.record(65, 1555);
        check(1555, custom.moving(60, 0, -5 / flight, 0, 1400).tps);
        check(0, custom.moving(60, 0, .5, .5, 1400).leadSeconds);
        check(.673, custom.moving(48, 0, 0, 5, 1400).leadSeconds);
        check(1.0331, custom.moving(100, 0, 0, 5, 1400).leadSeconds);
        check(1555, custom.movingSpeed(60, 65, 1400));
        ShotTable.Solution across = empty.moving(48, 0, 0, 20, 1400);
        check(-12, across.offsetY);
        check(12, empty.moving(48, 0, 0, -20, 1400).offsetY);
        check(Math.hypot(48, 12), across.distance);
        check(-6, empty.moving(48, 0, 10, 20, 1400).offsetX);
        check(-5, table.moving(20, 0, 0, 10, 1400).offsetY);
        check(-10, table.moving(20, 0, 0, 20, 1400).offsetY);
        check(ShotTable.MATCH.ticksPerSecond(Math.hypot(60, 20 * flight)),
                ShotTable.MATCH.moving(60, 0, 0, 20, 1400).tps);
        check(0, across.offsetX);
        // Diagonal line of sight with 40 in/s lateral and 5 in/s closing.
        ShotTable.Solution diagonal = ShotTable.MATCH.moving(36, 48, -29, 28, 1450);
        check(-40 * flight, -0.8 * diagonal.offsetX + 0.6 * diagonal.offsetY);
        check(-5 * flight, 0.6 * diagonal.offsetX + 0.8 * diagonal.offsetY);
        check(Math.hypot(60 - 5 * flight, 40 * flight), diagonal.distance);
        check(1346, empty.moving(48, 0, 20, 0, 1400).tps);
        check(1454, empty.moving(48, 0, -20, 0, 1400).tps);
        check(9.6, empty.moving(48, 0, 200, 0, 1400).distance);
        ShotTable.Solution fast = empty.moving(0, 20, 45, 0, 1400);
        check(-27, fast.offsetX);
        check(0, fast.offsetY);
        check(1400 + 4.5 * (Math.hypot(20, 27) - 20), fast.tps);
        check(fast.tps, empty.moving(0, 20, -45, 0, 1400).tps);
        check(0, empty.moving(48, 0, Double.NaN, 0, 1400).leadSeconds);
        if (!across.estimated || table.moving(20, 0, 1, 0, 1400).estimated) {
            throw new AssertionError("Measured flight time should take priority");
        }
        System.out.println("Turret travel, shot math, strafe interpolation and continuous feed checks passed.");
        for (String arg : args) {
            double inches = Double.parseDouble(arg);
            double tps = ShotTable.MATCH.ticksPerSecond(inches);
            System.out.println(inches + " in -> " + (Double.isFinite(tps)
                    ? tps + " ticks/s" : "outside calibration or missing samples"));
        }
    }
}
