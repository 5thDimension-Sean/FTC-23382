package org.firstinspires.ftc.teamcode.pedro.teleop;

import android.content.SharedPreferences;
import android.os.SystemClock;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.pedro.ShotTable;
import org.firstinspires.ftc.teamcode.pedro.ShooterLight;
import org.firstinspires.ftc.teamcode.pedro.subsystem.ShooterIndicator;
import org.firstinspires.ftc.teamcode.pedro.TeleOpGuard;
import org.firstinspires.ftc.teamcode.pedro.PairBlocker;
import org.firstinspires.ftc.teamcode.pedro.subsystem.TunerRunLog;
import org.firstinspires.ftc.teamcode.pedro.FlywheelReadiness;
import org.firstinspires.ftc.teamcode.pedro.PollenSequence;
import org.firstinspires.ftc.teamcode.pedro.PollenCounter;
import org.firstinspires.ftc.teamcode.pedro.IntakeCompression;
import org.firstinspires.ftc.teamcode.pedro.subsystem.RampSensor;
import org.firstinspires.ftc.teamcode.pedro.subsystem.RampSensor.Beams;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.AimField;
import org.firstinspires.ftc.teamcode.pedro.subsystem.MegaTagPositionReset;
import org.firstinspires.ftc.teamcode.pedro.subsystem.intake;
import org.firstinspires.ftc.teamcode.pedro.subsystem.ChainMatchloader;
import org.firstinspires.ftc.teamcode.pedro.subsystem.FlowerCamera;
// import org.firstinspires.ftc.teamcode.pedro.subsystem.nectarSensors;
import org.firstinspires.ftc.teamcode.pedro.subsystem.turret;
import org.firstinspires.ftc.teamcode.pedro.subsystem.turret.HiveAimObservation;

import java.util.concurrent.ExecutionException;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import java.util.concurrent.TimeUnit;

@TeleOp(name = "Legacy field map", group = "Tuners")
public class teleop extends OpMode {

    private static final double PRECISION_DRIVE_SCALE = 0.50;
    private static final double PRECISION_TURN_SCALE = 0.40;
    private static final int FLYWHEEL_TRIM_STEP_TPS = 20;
    private final TeleOpGuard guard = new TeleOpGuard();
    private double minimumVoltage = Double.POSITIVE_INFINITY;
    private final FlywheelReadiness readiness = new FlywheelReadiness();
    private final AimField aimField = new AimField();
    private final PollenSequence sequence = new PollenSequence();
    private RampSensor ramp;
    private final PollenCounter pollen = new PollenCounter();
    private final IntakeCompression compression = new IntakeCompression();
    private final IntakeCompression.Battery pickupBattery = new IntakeCompression.Battery();
    private long nextTrackingLog;
    private final TunerRunLog trackingLog = new TunerRunLog("HiveTracking",
            "hub_ms", "x", "y", "heading_deg", "yaw_dps", "vx", "vy", "turret_cmd_deg", "range_in",
            "target_tps", "measured_tps", "command_tps", "volts", "intake_cmd", "left_tps", "right_tps",
            "left_amps", "right_amps", "enabled", "open", "cell", "tag_confirmed", "updates", "rejected",
            "frozen", "pose_ready", "faults", "zone_x", "zone_y", "shift_x", "right_deg", "turret_ready",
            "candidate_dx", "candidate_dy", "fresh_amps_ms", "settled", "fix_this_stop", "tag_grace",
            "g1_ly", "g1_lx", "g1_rx", "drive_scale", "turn_scale",
            "intake_direction", "early_D0", "hub2_D0", "sample_spacing_ms", "estimated_held",
            "count_from_load", "events", "voltage_stable", "window_A", "window_tps",
            "early_D2", "hub2_D2", "shooting", "ramp_count", "D2_passes");
    private double candidateDx, candidateDy;
    private long lowSpeedSince;
    private double flywheelAmps;
    private static final long BATTERY_SAMPLE_INTERVAL_NS = TimeUnit.MILLISECONDS.toNanos(250);
    private static final long PICKUP_SAMPLE_NS = TimeUnit.MILLISECONDS.toNanos(100);
    private static final double HIVE_REFERENCE_AGREEMENT_IN = 3;
    private static final long TURRET_SETTLE_NS = TimeUnit.MILLISECONDS.toNanos(700);
    private static final long POSE_RESET_RETRY_NS = TimeUnit.MILLISECONDS.toNanos(500);
    private static final int[] RESET_SWEEP_DEGREES = {0, 30, 60, 90, 120, 90, 60, 30,
            0, -30, -60, -90, -120, -90, -60, -30};

    private boolean turretInitialized;
    private boolean turretCenteredMode;
    private static final int TURRET_TRIM_STEP_DEG = 2;
    private int turretTrimDegrees;
    private boolean visionEnabled = true;
    private int flywheelTrimTps;
    private static final int PRESET_BOOST_TPS = 20;
    private static final String POINTS = "closestPointsV3";
    private boolean referenceButtonDown;
    private SharedPreferences shotPrefs;
    protected boolean hiveTrial() { return false; }
    private ShotTable shots = ShotTable.MATCH;
    private ShotTable beforeSave;
    private long steadySince;
    private double steadySpeed, steadyTarget;
    private boolean calibrating;
    private double calibrationTps;
    private String lastSample = "A saves a stationary sample";
    private Follower follower;
    private final ShooterIndicator indicator = new ShooterIndicator();
    private final FlowerCamera flower = new FlowerCamera();
    private GoBildaPinpointDriver pinpoint;
    private Pose fieldToLocalAimFrame;
    private boolean fieldPoseKnown;
    private double trialRightHeading = Double.NaN;
    private boolean trialHeadingButton;
    private String headingStatus = "Not set";
    // Search within the selected alliance. -1 = auto, 0 = audience, 1 = score table.
    private int targetHint = -1;
    private final Pose[] hiveAimReferences = new Pose[4];
    private final boolean[] tapeReference = new boolean[4];
    private int lastTargetIndex = -1;
    private boolean automaticBurst;
    private boolean standaloneAudienceSide = true;
    private HiveAimObservation pendingHiveReference;
    private MegaTagPositionReset megaTag;
    private ExecutorService visionWorker;
    private Future<Pose> resetMeasurement;
    private boolean resetRequested;
    private Pose resetStartPose;
    private long resetStartedAt;
    private long resetRetryAt;
    private int resetSweepIndex;
    private double resetTurretAngle;
    private String resetStatus = "Press driver Y to request a reset";
    intake intake = new intake();
    turret turret = new turret();
    private final ChainMatchloader loader = new ChainMatchloader();
    // nectarSensors nectar = new nectarSensors();
    private long lastManualUpdate;
    private boolean holdTurret;
    private double heldAngle;
    private String loaderMode = "Drive";
    private static final double LOADER_UNITS_PER_SEC = 0.15;
    private static final double TURRET_DEG_PER_SEC = 120;
    private boolean intakeRunning;
    private PairBlocker pairBlocker;
    private boolean reducedFeed;
    private boolean blockerToggledOpen;
    private boolean shootingEnabled;
    private boolean firingWasActive;
    private long lastBlockerRumble;
    private double batteryVoltage = Double.NaN;
    private long lastBatterySampleAt;
    private static final long FEED_SAMPLE_NS = TimeUnit.MILLISECONDS.toNanos(40);

    @Override
    public void init() {
        reducedFeed = false;
        indicator.init(hardwareMap, ShooterLight.OFF);
        if (hiveTrial()) {
            ramp = new RampSensor(hardwareMap);
            flower.init(hardwareMap);
        }
        pairBlocker = new PairBlocker(PairBlocker.Mode.RAPID);
        shotPrefs = hardwareMap.appContext.getSharedPreferences(
                hiveTrial() ? "hiveFlightTrialV1" : "hiveShotCalibration", 0);
        if (hiveTrial()) shots = ShotTable.HIVE_V1;
        try {
            if (shotPrefs.contains(POINTS)) {
                shots = ShotTable.decode(shotPrefs.getString(POINTS, ""));
            } else if (!hiveTrial()) {
                shots = shotPrefs.contains("closestPointsV2")
                        ? ShotTable.fromV2(shotPrefs.getString("closestPointsV2", ""))
                        : ShotTable.fromV1(shotPrefs.getString("closestPointsV1", ""),
                        shotPrefs.getBoolean("fourFootCorrected", false));
                shotPrefs.edit().putString(POINTS, shots.encode()).apply();
            }
        } catch (IllegalArgumentException invalid) {
            lastSample = "Invalid stored table, using defaults";
        }
        String autoAlliance = Constants.getTeleOpAutoAlliance();
        fieldPoseKnown = autoAlliance != null;
        if (fieldPoseKnown) {
            Constants.selectedTeam = autoAlliance;
        }
        turret.init(hardwareMap);
        turret.useTeleOpFlywheelGains(hiveTrial());
        turretInitialized = true;
        turret.moveBlocker("close");
        loader.init(hardwareMap);
        follower = Constants.createForTeleOp(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
    }

    @Override
    public void init_loop() {
        if (gamepad1.x) {
            Constants.selectedTeam = Constants.colorLeft;
        } else if (gamepad1.b) {
            Constants.selectedTeam = Constants.colorRight;
        }

        telemetry.addData("Team selection", Constants.selectedTeam);
        telemetry.addData("Chain loader start", "%.4f", loader.position());
        if (hiveTrial()) {
            telemetry.addData("Pollen RGB", indicator.status());
            flower.poll(); // Preview only, no drivetrain commands in INIT.
            telemetry.addData("Flower (green ID 1)", flower.status());
            if (gamepad2.dpadUpWasPressed()) pairBlocker.cycleMode();
            telemetry.addData("Fire mode (G2 D-pad Up during INIT)", pairBlocker.mode());
            if (gamepad2.aWasPressed()) reducedFeed = !reducedFeed;
            telemetry.addData("Pickup / paired feed (G2 A during INIT)", "%d TPS", intake.competitionFeedTps(reducedFeed));
            telemetry.addData("Pollen count", !ramp.available() ? "Missing Expansion Hub 2"
                    : reducedFeed ? "Hub 2 D0 + D2 at 1300 TPS" : "Hub 2 D0 + D2 + compression");
        }
        telemetry.addData("Pose source", fieldPoseKnown ? "Auto field pose" : "Standalone");
        follower.localizer.update();
        if (gamepad2.yWasPressed()
                && pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
            pinpoint.recalibrateIMU();
        }
        Pose pose = follower.pose();
        telemetry.addData("Field pose (Pinpoint XY and heading)", "%.1f, %.1f, %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        reportPinpoint();
        telemetry.addData("Pinpoint yaw rate (deg/s)", "%.3f", Math.toDegrees(follower.velocity().omega));
        telemetry.addLine("Gamepad 2 Y: recalibrate Pinpoint while stationary");
        turret.selectAudience(pose, telemetry, !fieldPoseKnown || pose.y() <= Constants.FIELD_CENTER_IN,
                Constants.selectedTeam, System.nanoTime());
        telemetry.addData("Turret", "Waiting for Start");
        aimField.update(fieldPoseKnown ? pose : null, null, null, false);
        telemetry.addData("Select team", "X = %s, B = %s", Constants.colorLeft, Constants.colorRight);
        telemetry.update();
    }

    @Override
    public void start() {
        flower.idle();
        if (hiveTrial()) trackingLog.start();
        loader.drive();
        loaderMode = "Drive";
        intake.initTeleOp(hardwareMap);
        megaTag = new MegaTagPositionReset(hardwareMap.get(Limelight3A.class, "limelight"));
        visionWorker = Executors.newSingleThreadExecutor();
        gamepad1.resetEdgeDetection();
        gamepad2.resetEdgeDetection();
        lastManualUpdate = System.nanoTime();
        follower.localizer.update();
        fieldToLocalAimFrame = follower.pose().invert();
        Constants.setTeleOpAutoAlliance(null);
    }

    @Override
    public void loop() {
        // REV M1 defaults to Circle/B. Only change the drive inputs after START.
        boolean precisionDrive = hiveTrial() && gamepad1.b;
        double driveScale = precisionDrive ? PRECISION_DRIVE_SCALE : 1.0;
        double turnScale = precisionDrive ? PRECISION_TURN_SCALE : 1.0;
        double leftY = gamepad1.left_stick_y;
        double leftX = gamepad1.left_stick_x;
        double rightX = gamepad1.right_stick_x;
        boolean flowerHeld = precisionDrive && gamepad1.left_bumper;
        double strafeRight = leftX * driveScale;
        if (flowerHeld && Math.abs(leftX) < 0.12 && Math.abs(rightX) < 0.12) {
            strafeRight = flower.poll();
            telemetry.addData("Flower assist", flower.status());
        } else {
            flower.idle();
            if (flowerHeld) telemetry.addData("Flower assist", "Stick override");
        }
        follower.manual(-leftY * driveScale, -strafeRight, -rightX * turnScale);
        if (hiveTrial()) {
            telemetry.addData("G1 M1 / Circle drive", "Drive %.0f%% / Turn %.0f%%", driveScale * 100, turnScale * 100);
        }

        long now = System.nanoTime();
        double dt = Math.min(0.05, (now - lastManualUpdate) * 1e-9);
        lastManualUpdate = now;
        double lift = manualAxis(-gamepad2.left_stick_y);
        if (gamepad1.leftBumperWasPressed() && !flowerHeld) {
            loader.toggleDriveDown();
            loaderMode = "Preset";
        } else if (lift != 0) {
            loader.adjustPosition(lift * LOADER_UNITS_PER_SEC * dt);
            loaderMode = "Manual";
        }
        telemetry.addData("Chain loader (G1 LB / G2 LS)", "%s %.4f", loaderMode, loader.position());
        boolean outtakeRunning = gamepad1.left_trigger > 0.5;
        boolean intakePressed = gamepad1.rightTriggerWasPressed();
        boolean shootTogglePressed = gamepad1.rightBumperWasPressed();
        if (outtakeRunning || intakePressed) {
            intakeRunning = !outtakeRunning && !intakeRunning;
            shootingEnabled = false;
            blockerToggledOpen = false;
        }
        // Process RB after RT so the two can start together in a single loop.
        if (!outtakeRunning) {
            if (shootTogglePressed && intakeRunning) {
                shootingEnabled = !shootingEnabled;
                blockerToggledOpen = shootingEnabled;
            }
            if (gamepad2.dpadLeftWasPressed()) {
                blockerToggledOpen = !blockerToggledOpen;
                if (!blockerToggledOpen) {
                    shootingEnabled = false;
                }
            }
        }
        boolean manualBlockerOpen = gamepad2.left_trigger_pressed;
        boolean blockerRequested = manualBlockerOpen || (blockerToggledOpen && !gamepad2.left_bumper);
        // Sample both beams on each side of the loop to catch brief crossings.
        boolean pickup = hiveTrial() && ramp.available() && intakeRunning && !outtakeRunning
                && !shootingEnabled && !blockerRequested;
        Beams early = Beams.UNKNOWN;
        long earlyMs = -1;
        if (pickup) {
            early = ramp.read();
            earlyMs = SystemClock.elapsedRealtime();
            RampSensor.observe(pollen, early, earlyMs, 1, intake, pickupBattery.stable(earlyMs), true);
        }
        if (intakeRunning && !outtakeRunning && !pickup) intake.sampleForwardCurrent(now);

        follower.update();
        Pose current = follower.pose();
        Velocity velocity = follower.velocity();
        boolean poseReady = guard.poseReady(pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                && Double.isFinite(current.x()) && Double.isFinite(current.y()) && Double.isFinite(current.heading())
                && Double.isFinite(velocity.vx) && Double.isFinite(velocity.vy) && Double.isFinite(velocity.omega), now);
        boolean still = poseReady && chassisStill();
        telemetry.addData("Pinpoint faults / tracking", "%d / %s", guard.faults(), poseReady ? "OK" : "Hold");
        if (gamepad1.dpadUpWasPressed()) {
            toggleCenteredTurret();
        }
        if (gamepad1.dpadLeftWasPressed()) {
            turretTrimDegrees += TURRET_TRIM_STEP_DEG;
        }
        if (gamepad1.dpadRightWasPressed()) {
            turretTrimDegrees -= TURRET_TRIM_STEP_DEG;
        }

        double turn = manualAxis(-gamepad2.right_stick_x);
        if (gamepad2.dpadRightWasPressed()) {
            holdTurret = false;
            if (turretCenteredMode) toggleCenteredTurret();
        } else if (turn != 0 && !turretCenteredMode && !outtakeRunning && !holdTurret) {
            double angle = turret.commandedAngleDegrees();
            heldAngle = Double.isFinite(angle) ? angle : 0;
            holdTurret = true;
        }
        boolean manualTurret = holdTurret || gamepad2.b || gamepad2.x;
        Pose fieldPose = current;
        boolean downPressed = gamepad1.dpadDownWasPressed();
        boolean resetHive = hiveTrial() && downPressed;
        if (resetHive) {
            cancelPositionReset();
            resetStatus = "Reacquiring Hive";
            holdTurret = turretCenteredMode = false;
            manualTurret = gamepad2.b || gamepad2.x;
            turret.pauseTargeting();
            pendingHiveReference = null;
            java.util.Arrays.fill(hiveAimReferences, null);
            java.util.Arrays.fill(tapeReference, false);
            guard.requestTrackingReset(now);
            RobotLog.ii("HiveReset", "Requested yaw=%.1f turret=%.1f field=%b",
                    Math.toDegrees(velocity.omega), turret.commandedAngleDegrees(), fieldPoseKnown);
        } else if (!hiveTrial() && downPressed && fieldPoseKnown) {
            visionEnabled = !visionEnabled;
            if (!visionEnabled) {
                cancelPositionReset();
                resetStatus = "Limelight paused";
            } else {
                resetStatus = "Press driver Y to request a reset";
            }
            turret.setVisionPolling(visionEnabled);
        }
        if (guard.reacquiring()) {
            // Require a new driver request after lock, even if RB was pressed during search.
            shootingEnabled = blockerToggledOpen = blockerRequested = automaticBurst = false;
        }
        if (!hiveTrial()) {
            telemetry.addData("Limelight (G1 D-down)", !fieldPoseKnown ? "On until field pose acquired"
                    : visionEnabled ? "On" : "Paused, Pinpoint only");
        }
        if (!resetHive && visionEnabled && !turretCenteredMode) {
            fieldPose = updatePositionReset(fieldPose, !poseReady || manualTurret || outtakeRunning);
        }
        if (hiveTrial() && gamepad1.aWasPressed()) {
            targetHint = targetHint == 1 ? -1 : targetHint + 1;
            pendingHiveReference = null;
            guard.resetStop();
            calibrating = false;
            flywheelTrimTps = 0;
            shootingEnabled = blockerToggledOpen = blockerRequested = false;
        }
        String targetTeam = Constants.selectedTeam;
        boolean targetBlue = Constants.colorLeft.equals(targetTeam);
        int pair = targetBlue ? 2 : 0;
        boolean hint = targetHint >= 0 ? targetHint == 0
                : fieldPoseKnown ? fieldPose.y() <= Constants.FIELD_CENTER_IN : standaloneAudienceSide;
        boolean audienceSide = hint;
        if (visionEnabled && !turretCenteredMode && !resetRequested) {
            audienceSide = turret.selectAudience(fieldPose, telemetry, hint, targetTeam, now);
        } else {
            turret.pauseTargeting();
        }
        int targetIndex = pair + (audienceSide ? 0 : 1);
        if (targetIndex != lastTargetIndex) {
            shootingEnabled = blockerToggledOpen = blockerRequested = automaticBurst = false;
            calibrating = false;
            flywheelTrimTps = 0;
            pendingHiveReference = null;
            guard.resetStop();
            lastTargetIndex = targetIndex;
        }
        if (hiveTrial()) {
            telemetry.addData("G1 A search", "%s / %s", targetTeam,
                    targetHint < 0 ? "Auto" : hint ? "Audience" : "Score table");
        }
        boolean canObserve = still && !manualTurret && !outtakeRunning && !resetRequested
                && !turretCenteredMode && !tapeReference[targetIndex];
        if (!canObserve) guard.resetStop();
        boolean frozen = guard.freeze(shootingEnabled || manualBlockerOpen, automaticBurst || manualBlockerOpen);
        telemetry.addData("Hive reference / rejected", "%s / %d", frozen ? "Burst lock" : "Live", guard.rejected());
        candidateDx = candidateDy = Double.NaN;
        boolean awaitingHive = guard.reacquiring();
        boolean settled = canObserve && !frozen && guard.settled(turret.commandedAngleDegrees(), now);
        if (settled && turret.tagConfirmed()) {
            standaloneAudienceSide = audienceSide;
            Pose observed = confirmHiveAimReference(fieldPose, audienceSide);
            if (observed != null) {
                if (fieldPoseKnown) {
                    // Correct translation only. Pinpoint remains the heading source.
                    Pose row = Constants.uprightTagRow(audienceSide, targetBlue);
                    double ex = row.x() - observed.x(), ey = row.y() - observed.y();
                    candidateDx = ex;
                    candidateDy = ey;
                    double error = Math.hypot(ex, ey);
                    double x = fieldPose.x() + ex, y = fieldPose.y() + ey;
                    if (error < 0.5) guard.referenceUpdated();
                    if (error >= 0.5 && x >= 0 && x <= 144 && y >= 0 && y <= 144 && guard.accept(ex, ey)) {
                        fieldPose = new Pose(x, y, fieldPose.heading());
                        follower.setPose(fieldPose);
                        guard.referenceUpdated();
                        hiveUpdates++;
                    }
                } else {
                    Pose prior = hiveAimReferences[targetIndex];
                    double shiftX = prior == null ? 0 : observed.x() - prior.x();
                    double shiftY = prior == null ? 0 : observed.y() - prior.y();
                    candidateDx = shiftX;
                    candidateDy = shiftY;
                    if (guard.accept(shiftX, shiftY)) {
                        hiveAimReferences[targetIndex] = observed;
                        guard.referenceUpdated();
                        hiveUpdates++;
                    }
                }
            }
        } else {
            pendingHiveReference = null;
            guard.breakSequence();
        }
        telemetry.addData("Hive updates", hiveUpdates);
        boolean tape = !fieldPoseKnown && tapeReference[targetIndex];
        Pose hiveAimReference = fieldPoseKnown ? null : hiveAimReferences[targetIndex];
        Pose cell = fieldPoseKnown ? Constants.hiveCellTarget(audienceSide, targetBlue) : hiveAimReference;
        telemetry.addData("Hive aim reference", fieldPoseKnown ? "Measured hole center"
                : tape ? "48 in tape mark" : hiveAimReference != null ? "Standalone tag row" : "Rough estimate, waiting for Hive tags");
        if (fieldPoseKnown) {
            telemetry.addData("Hive center XY (in)", "%.1f, %.1f", cell.x(), cell.y());
        }
        boolean confirmedFrame = cell != null && !guard.reacquiring();
        if (awaitingHive && confirmedFrame) {
            resetStatus = "Hive reacquired";
            gamepad1.rumble(180);
            RobotLog.ii("HiveReset", "Reacquired cell=%d", targetIndex);
        }
        if (hiveTrial()) {
            telemetry.addData("Hive reset (G1 D-down)", !guard.reacquiring()
                    ? (confirmedFrame ? "Locked" : "Press to reacquire")
                    : !poseReady ? "Waiting for Pinpoint"
                    : !still ? "Stop driving and check Pinpoint yaw"
                    : manualTurret || turretCenteredMode ? "Resume turret with G2 D-right"
                    : !settled ? "Settling" : "Waiting for matching Hive tags");
        }
        boolean tracking = poseReady && !turretCenteredMode && !manualTurret && !resetRequested && !outtakeRunning;
        // Keep the existing standalone start-relative target in the same frame as Pinpoint velocity.
        if (!confirmedFrame) cell = fieldToLocalAimFrame.invert().compose(turret.standaloneGoal());
        Pose pivot = poseReady ? Constants.turretPivot(fieldPose) : fieldPose;
        double vx = still || !poseReady ? 0 : velocity.vx - velocity.omega * (pivot.y() - fieldPose.y());
        double vy = still || !poseReady ? 0 : velocity.vy + velocity.omega * (pivot.x() - fieldPose.x());
        double dx = cell.x() - pivot.x();
        double dy = cell.y() - pivot.y();
        double pivotDistance = Math.hypot(dx, dy);
        String referenceKey = hiveAimReference != null ? "tagCorrection" : "fieldCorrection";
        boolean referencePressed = gamepad2.right_stick_button && !referenceButtonDown;
        referenceButtonDown = gamepad2.right_stick_button;
        if (calibrating && referencePressed) {
            if (hiveTrial() && !fieldPoseKnown && turretCenteredMode && poseReady && chassisStill()
                    && Math.abs(turret.commandedAngleDegrees()) <= 5) {
                // Explicit driver alignment, independent of tag visibility. Session-local.
                hiveAimReferences[targetIndex] = Constants.turretPivot(fieldPose).compose(new Pose(48, 0));
                tapeReference[targetIndex] = true;
                if (guard.reacquiring()) guard.referenceUpdated();
                pendingHiveReference = null;
                calibrationTps = shots.speedForRange(48, ShotTable.TRIAL_PRESET_TPS);
                flywheelTrimTps = 0;
                steadySince = 0;
                lastSample = "48 in tape target set. Exit calibration and resume tracking.";
                RobotLog.ii("HiveSample", "tape target=%d", targetIndex);
            } else if (confirmedFrame && !tape && poseReady && chassisStill() && Double.isFinite(pivotDistance)
                    && pivotDistance > 0 && Math.abs(turret.commandedAngleDegrees()) <= 5) {
                float offset = (float) (48 - pivotDistance);
                shotPrefs.edit().putFloat(referenceKey, offset).apply();
                lastSample = "48 in reference saved";
                RobotLog.ii("HiveSample", "%s offset=%.2f", referenceKey, offset);
                calibrationTps = shots.ticksPerSecond(48);
                if (!Double.isFinite(calibrationTps)) calibrationTps = ShotTable.MATCH.ticksPerSecond(48);
                flywheelTrimTps = 0;
                steadySince = 0;
            } else {
                lastSample = "Need field pose or tags, stationary, turret within 5 deg of forward";
            }
        }
        boolean referenced = confirmedFrame && (tape || shotPrefs.contains(referenceKey));
        double correction = referenced && !tape ? shotPrefs.getFloat(referenceKey, 0) : 0;
        double distance = pivotDistance + correction;
        boolean useRange = poseReady && confirmedFrame && !manualTurret && !resetRequested && !outtakeRunning;
        double preset = PRESET_BOOST_TPS + (!turretCenteredMode && fieldPoseKnown
                ? Constants.zoneTargetTps(fieldPose) : Constants.FLYWHEEL_TARGET_TPS);
        boolean blue = Constants.isBlue();
        boolean fieldMap = !hiveTrial() && useRange && fieldPoseKnown && (blue || Constants.colorRight.equals(Constants.selectedTeam));
        boolean mirrorSpeed = fieldMap && !blue;
        // Mirror the center first so the same heading gives the same pivot offset on both maps.
        double mapX = ShotTable.blueMapX(fieldPose.x(), blue);
        Pose speedPivot = mirrorSpeed
                ? Constants.turretPivot(new Pose(mapX, fieldPose.y(), fieldPose.heading())) : pivot;
        double wallDistance = 2 * Constants.FIELD_CENTER_IN - speedPivot.x();
        if (fieldMap) {
            preset = ShotTable.ownCornerPreset(wallDistance, speedPivot.y(), preset);
        }
        ShotTable.Solution trial = hiveTrial() && tracking && cell != null && !guard.reacquiring()
                ? shots.teleOpShot(dx, dy, vx, vy, referenced, correction) : null;
        String trialState = !tracking ? "Tracking paused" : trial == null
                ? !confirmedFrame ? "Waiting for usable odometry target" : "No valid intercept"
                : !confirmedFrame ? "Odometry fallback (unverified)"
                : trial.estimated ? "Extended range (estimated)"
                : referenced ? "Model + full velocity lead" : "Range curve + lead (unaligned)";
        if (hiveTrial()) {
            preset = ShotTable.TRIAL_PRESET_TPS;
            telemetry.addData("Hive targeting", trialState);
        }
        ShotTable active = (hiveTrial() ? trial != null : useRange) ? shots : ShotTable.UNREFERENCED;
        if (trial != null && !referenced) active = ShotTable.TRIAL_UNALIGNED;
        // Keep physical Hive geometry for turret lead and tape measurements.
        ShotTable.Solution solution = trial != null ? trial
                : active.moving(dx, dy, hiveTrial() ? 0 : vx, hiveTrial() ? 0 : vy, preset, correction);
        double speedDx = mirrorSpeed ? Constants.BLUE_HIVE_X_IN - speedPivot.x() : dx;
        double speedRange = mirrorSpeed ? Math.hypot(speedDx, dy) + correction : distance;
        // Mirror only the stationary calibration. The actual pivot and Hive
        // determine the velocity correction, including pivot motion during turns.
        double effectiveRange = mirrorSpeed ? speedRange + (solution.distance - distance) : solution.distance;
        double stationaryTps = trial != null ? active.extendedSpeed(speedRange)
                : active.speedForRange(speedRange, preset);
        boolean interpolated = useRange && Double.isFinite(active.speedForRange(
                tracking ? effectiveRange : speedRange, Double.NaN));
        double movingTps = mirrorSpeed ? active.movingSpeed(speedRange, effectiveRange, preset) : solution.tps;
        double baseShotTarget = tracking ? movingTps : stationaryTps;
        // Record which local direction corresponds to field +X. The intake
        // is facing field -Y when square to the Hive from the score-table wall.
        if (hiveTrial() && !fieldPoseKnown) {
            boolean down = gamepad1.left_stick_button;
            boolean right = gamepad1.right_stick_button;
            if ((down || right) && !trialHeadingButton) {
                if (down && right) headingStatus = "Press only one stick";
                else if (!poseReady || !chassisStill() || !Double.isFinite(fieldPose.heading())) {
                    headingStatus = "Stop, release and click again";
                } else if (shootingEnabled || blockerRequested || outtakeRunning) {
                    headingStatus = "Turn feed off and click again";
                } else {
                    trialRightHeading = fieldPose.heading() + (down ? Math.PI / 2 : 0);
                    headingStatus = down ? "Set facing down" : "Set facing right";
                    RobotLog.ii("HiveFrame", "intake=%s localDeg=%.1f fieldRightDeg=%.1f",
                            down ? "down" : "right", Math.toDegrees(fieldPose.heading()),
                            Math.toDegrees(trialRightHeading));
                }
            }
            trialHeadingButton = down || right;
            telemetry.addData("G1 L3 down / R3 right", headingStatus);
        }
        double trialShift = 0;
        double rightHeading = fieldPoseKnown ? 0 : hiveTrial() ? guard.zoneHeading(trialRightHeading) : trialRightHeading;
        boolean zoneKnown = fieldPoseKnown || (Double.isFinite(rightHeading) && confirmedFrame && !tape);
        Pose zonePose = fieldPose;
        if (hiveTrial() && zoneKnown && !fieldPoseKnown) {
            Pose row = Constants.uprightTagRow(audienceSide, targetBlue);
            zonePose = row.compose(new Pose(cell.x(), cell.y(), rightHeading).invert()).compose(fieldPose);
            zoneKnown = zonePose.x() >= 0 && zonePose.x() <= 144 && zonePose.y() >= 0 && zonePose.y() <= 144;
            telemetry.addData("Tag field X/Y/deg", "%.1f / %.1f / %.1f",
                    zonePose.x(), zonePose.y(), Math.toDegrees(zonePose.heading()));
        }
        telemetry.addData("Zone direction", !zoneKnown ? "Unknown - L3 down / R3 right"
                : fieldPoseKnown ? "Field" : Double.isFinite(trialRightHeading) ? "Driver" : "Tag row");
        double zoneX = zonePose.x(), zoneY = zonePose.y();
        if (trial != null && !referenced) {
            double adjustment = ShotTable.trialZoneAdjustment(zoneKnown, zoneX, zoneY, gamepad1.x);
            double cornerBoost = ShotTable.cornerTestBoost(trial.distance);
            baseShotTarget += adjustment + cornerBoost;
            if (!calibrating) {
                telemetry.addData("Corner test (TPS)", "+%.1f at %.1f in", cornerBoost, trial.distance);
                telemetry.addData("Zone speed", "+%.1f TPS / %s", 50 + adjustment,
                        zoneKnown ? "Field XY" : "Standalone: hold G1 X for center");
            }
        }
        double wallBoost = fieldMap ? ShotTable.allianceWallBoost(wallDistance, dy, stationaryTps) : 0;
        if (gamepad2.yWasPressed()) {
            calibrating = !calibrating;
            steadySince = 0;
            calibrationTps = Math.max(0, baseShotTarget + flywheelTrimTps);
            flywheelTrimTps = 0;
        }
        if (calibrating) {
            baseShotTarget = calibrationTps;
        } else if (tracking && solution.leadSeconds > 0) {
            cell = new Pose(cell.x() + solution.offsetX, cell.y() + solution.offsetY);
            if (trial != null && zoneKnown) {
                trialShift = ShotTable.trialAimShift(zoneX, zoneY,
                        Constants.hiveCellTarget(audienceSide, targetBlue).x());
                cell = new Pose(cell.x() + trialShift * Math.cos(rightHeading),
                        cell.y() + trialShift * Math.sin(rightHeading));
                telemetry.addData("Zone XY / aim X (in)", "%.1f, %.1f / %+.1f", zoneX, zoneY, trialShift);
            }
        }
        if (gamepad2.dpadUpWasPressed()) {
            flywheelTrimTps += FLYWHEEL_TRIM_STEP_TPS;
        }
        if (gamepad2.dpadDownWasPressed()) {
            flywheelTrimTps -= FLYWHEEL_TRIM_STEP_TPS;
        }
        boolean innerCorner = !calibrating && fieldMap
                && ShotTable.inInnerCorner(fieldPose.x(), fieldPose.y(), Constants.isBlue());
        if (innerCorner) {
            // Replace the stationary baseline while retaining motion compensation and driver trim.
            baseShotTarget += ShotTable.INNER_CORNER_TPS - stationaryTps;
            telemetry.addData("Inner corner baseline", "%.0f ticks/s", ShotTable.INNER_CORNER_TPS);
        } else if (!calibrating && wallBoost > 0) {
            baseShotTarget += wallBoost;
            telemetry.addData("Alliance wall adjustment", "+%.0f ticks/s", wallBoost);
        }
        if (!calibrating && fieldMap) {
            double trim = ShotTable.blueScoreTableTrim(mapX, fieldPose.y());
            if (trim < 0) {
                baseShotTarget += trim;
                telemetry.addData("Scoring table adjustment", "%.0f ticks/s", trim);
            }
        }

        if (hiveTrial()) {
            double spinTarget = readiness.trackingTarget(intakeRunning && !outtakeRunning
                    && !calibrating && tracking && confirmedFrame,
                    targetIndex, trial != null, baseShotTarget, now);
            if (spinTarget > baseShotTarget) {
                telemetry.addData("Tracking gap", "Holding %.0f TPS, auto feed closed", spinTarget);
            }
            baseShotTarget = spinTarget;
        }
        double flywheelVelocity = turret.getFlywheelVelocity();
        Pose fieldPivot = poseReady && zoneKnown && confirmedFrame ? Constants.turretPivot(zonePose) : null;
        boolean corner = fieldPivot != null && PairBlocker.inCorner(fieldPivot.x(), fieldPivot.y());
        boolean pairedFire = hiveTrial() && pairBlocker.select(
                poseReady && confirmedFrame ? pivotDistance : Double.NaN, corner, automaticBurst, now);
        double nominal = Math.max(0, baseShotTarget + flywheelTrimTps);
        boolean shotRequested = !outtakeRunning && shootingEnabled && blockerRequested && intakeRunning && nominal > 0;
        boolean rapidFeed = hiveTrial() && !pairedFire && shotRequested && !manualBlockerOpen;
        if (rapidFeed && trial != null && !calibrating) {
            double boost = ShotTable.rapidFeedBoost(trial.distance, zoneKnown, zoneX, zoneY);
            nominal += boost;
            telemetry.addData("Rapid feed boost (TPS)", "+%.1f", boost);
        }
        if (!shootingEnabled || !intakeRunning || calibrating) readiness.resetFirstShot();
        boolean stageBurst = hiveTrial() && intakeRunning && !calibrating && trial != null
                && !outtakeRunning && !manualBlockerOpen && (shootingEnabled || !blockerToggledOpen);
        boolean fastMotionForBurst = hiveTrial() && !calibrating
                && Math.hypot(vx, vy) >= FlywheelReadiness.FAST_MOTION_IPS;
        double shotTarget = stageBurst
                ? readiness.burstTarget(nominal, flywheelVelocity, fastMotionForBurst) : nominal;
        double flywheelTarget = intakeRunning || outtakeRunning ? shotTarget : 0;
        double minFeedTps = FlywheelReadiness.minimum(shotTarget);
        double cornerTrim = trial != null && zoneKnown && tracking && !calibrating && !holdTurret
                ? ShotTable.redNectarTrimDegrees(zoneX, zoneY, targetBlue, audienceSide) : 0;
        double aimTrim = turretTrimDegrees + cornerTrim;
        if (cornerTrim != 0) telemetry.addData("Red Nectar correction", "%+.1f deg", cornerTrim);
        double previousAngle = turret.commandedAngleDegrees();
        // Manual controls and the driver-requested pose reset take priority.
        if (turretCenteredMode) {
            turret.setTurretAngleDegrees(0);
        } else if (resetStartPose != null && Constants.LIMELIGHT_ROTATES_WITH_TURRET) {
            turret.setTurretAngleDegrees(resetTurretAngle);
        } else if (!outtakeRunning) {
            if (holdTurret) {
                if (gamepad2.x || gamepad2.b) {
                    turn = (gamepad2.x ? 1 : 0) - (gamepad2.b ? 1 : 0);
                }
                heldAngle = turret.clampTurretAngleDegrees(heldAngle + turn * TURRET_DEG_PER_SEC * dt);
                turret.setTurretAngleDegrees(heldAngle);
            } else if (manualTurret) {
                turret.moveTurretManual(gamepad2.b ? 1 : 0);
            } else if (hiveTrial() && !confirmedFrame && !shootingEnabled) {
                // Keep the camera straight ahead while the driver faces the selected tag row.
                if (!guard.keepCameraAngle(now, turret.tagConfirmed())) turret.setTurretAngleDegrees(0);
            } else if (poseReady && Double.isFinite(velocity.omega)) {
                turret.aimTeleOp(pivot, cell, aimTrim, velocity.omega, still, telemetry);
            }
        }
        boolean turretReady = guard.turretReady(previousAngle, turret.commandedAngleDegrees(), still, now);
        // The intercept already requires a tracked aim point. A new tag pair
        // can improve it in the background without holding a ready first shot.
        boolean autoFeed = shotRequested && !manualBlockerOpen && turretReady && poseReady;
        if (hiveTrial() && !fieldPoseKnown && !tape && still) {
            telemetry.addData("Aim after stop", frozen ? "Burst lock"
                    : guard.refreshed() ? "Updated" : "Odometry fallback");
        }
        if (!pickup) intake.sampleVelocity(now);
        // A valid field or odometry target can carry a shot through temporary
        // AprilTag ambiguity. Keep the tipped-Hive interlock active.
        boolean tagReady = turret.tagAllowsFeed(automaticBurst, audienceSide, now)
                || (trial != null && !turret.isHiveCellTipped(audienceSide));
        boolean validTrial = trial != null && tagReady
                && Double.isFinite(velocity.omega) && (!calibrating || chassisStill());
        boolean movingTrial = hiveTrial() && !calibrating && Math.hypot(vx, vy) > 5;
        boolean fastMovingTrial = movingTrial
                && Math.hypot(vx, vy) >= FlywheelReadiness.FAST_MOTION_IPS;
        if (movingTrial) minFeedTps = shotTarget - FlywheelReadiness.MOVING_ENTRY_TPS;
        if (hiveTrial()) {
            telemetry.addData("Fire mode", "%s / %s", pairBlocker.mode(),
                    pairedFire && corner && pairBlocker.mode() == PairBlocker.Mode.AUTO
                            ? "Paired (corner)" : pairedFire ? "Paired" : "Rapid");
        }
        boolean shooting;
        if (!hiveTrial()) {
            shooting = readiness.update(autoFeed && tracking && confirmedFrame && tagReady, shotTarget, flywheelVelocity, now);
        } else if (pairedFire) {
            boolean ready = readiness.driverFeed(autoFeed && validTrial, shotTarget, flywheelVelocity,
                    now, movingTrial, fastMovingTrial);
            // At fast motion, the virtual range and target TPS move every loop.
            // Requiring an 80 ms stationary ±20 TPS window after each pair can
            // strand the blocker in RECOVERY. Use the ±45 TPS moving-feed band
            // only at fast speed; slow and stationary pairs retain the tighter
            // settling check.
            double recoveryMinimum = fastMovingTrial
                    ? shotTarget - FlywheelReadiness.MOVING_ENTRY_TPS : 0;
            shooting = pairBlocker.update(ready, shotTarget, flywheelVelocity, now, recoveryMinimum);
            telemetry.addData("Paired blocker", pairBlocker.phase());
            if (fastMovingTrial && pairBlocker.phase().equals("RECOVERY")) {
                telemetry.addData("Pair recovery", "Moving band: %.0f TPS", recoveryMinimum);
            }
        } else {
            shooting = readiness.rapidDriverFeed(rapidFeed, autoFeed && validTrial, shotTarget,
                    flywheelVelocity, now, movingTrial, fastMovingTrial);
        }
        boolean tagGrace = shooting && !turret.tagConfirmed();
        automaticBurst = shooting;
        boolean blockerOpen = outtakeRunning || manualBlockerOpen || (blockerRequested && (!shootingEnabled || shooting));
        turret.moveBlocker(blockerOpen ? "open" : "close");
        updateBlockerRumble(shootingEnabled && shooting, now);

        // Rapid feed stays slow through spin-up, firing and flywheel recovery.
        sequence.observe(intakeRunning && !blockerOpen,
                intake.leftCurrentAmps() + intake.rightCurrentAmps(), intake.currentSampleAgeMs(), now);
        if (hiveTrial()) {
            intake.runCompetitionFeed(intakeRunning, outtakeRunning, reducedFeed, rapidFeed);
            if (pickup) intake.samplePickup(System.nanoTime(), true);
        } else if (sequence.stacked() && !blockerOpen) {
            intake.holdStack();
        } else {
            intake.runTeleOp(intakeRunning, outtakeRunning);
        }
        if (flywheelTarget > 0 && Math.abs(flywheelVelocity) < 100) {
            if (lowSpeedSince == 0) lowSpeedSince = now;
        } else {
            lowSpeedSince = 0;
        }
        boolean noSpeed = lowSpeedSince != 0 && now - lowSpeedSince >= TimeUnit.SECONDS.toNanos(1);
        String feedStatus = outtakeRunning ? "Reverse" : manualBlockerOpen ? "Manual open"
                : gamepad2.left_bumper ? "G2 LB held" : !intakeRunning ? "Start intake with RT"
                : !shootingEnabled ? (blockerOpen ? "Manual toggle" : "Off")
                : !poseReady ? "Held: Pinpoint unavailable"
                : !turretReady ? "Held: turret settling"
                : hiveTrial() && !validTrial ? "Held: " + (turret.isHiveCellTipped(audienceSide)
                        ? "Hive tipped" : !tagReady ? "Need upright AprilTags" : calibrating ? "Stop to calibrate" : trialState)
                : noSpeed ? "Check flywheel and encoder" : flywheelTarget <= 0 ? "Zero target"
                : pairedFire ? "Pairs: " + pairBlocker.phase()
                : rapidFeed && readiness.transferSettling(now) ? "Slowing transfer"
                : tagGrace ? "Rapid fire (odometry)"
                : shooting && hiveTrial() ? "Rapid fire"
                : movingTrial ? "Moving: waiting for +/-45 TPS"
                : FlywheelReadiness.precision(shotTarget)
                ? (shooting ? "Precision feeding" : "Waiting for +/-20 ticks/s")
                : (shooting ? "Rapid feeding" : "Waiting for +/-20 ticks/s");
        telemetry.addData("G1 RB feed", feedStatus);
        telemetry.addData("Stack estimate", sequence.stacked() ? "Heavy load" : "Normal");
        if (shootTogglePressed) {
            RobotLog.ii("HiveRB", "intake=%b enabled=%b open=%b state=%s", intakeRunning,
                    shootingEnabled, blockerOpen, feedStatus);
        }

        telemetry.addData("Shot mode (G2 Y)", calibrating ? "Calibration" : hiveTrial() ? trialState : interpolated ? "Table" : "Preset");
        telemetry.addData("Pivot to Hive (in)", "%.2f", pivotDistance);
        telemetry.addData("Closest (in)", "%.2f %s", distance, referenced ? "aligned" : "unverified");
        telemetry.addData("Saved points", shots.size());
        if (calibrating) {
            telemetry.addLine("G2 click RS at 48 in with turret forward to align");
            if (hiveTrial() && !fieldPoseKnown) telemetry.addLine("No tags: face target at 48 in, G1 Up center, G2 RS set, G2 Y exit, G2 Right resume");
            boolean valid = useRange && referenced && (!hiveTrial() || ShotTable.HIVE_V1.covers(distance))
                    && chassisStill() && !outtakeRunning
                    && flywheelTarget > 0 && Double.isFinite(distance) && distance > 0
                    && Math.abs(flywheelVelocity - shotTarget) <= 80;
            if (!valid) {
                steadySince = 0;
            } else if (steadySince == 0 || shotTarget != steadyTarget
                    || Math.abs(flywheelVelocity - steadySpeed) > 40) {
                steadySince = now;
                steadySpeed = flywheelVelocity;
                steadyTarget = shotTarget;
            }
            boolean canSave = steadySince != 0 && now - steadySince >= TimeUnit.MILLISECONDS.toNanos(200);
            telemetry.addData("G2 A save / RB undo", !confirmedFrame ? "Need Hive tags or field pose"
                    : !referenced ? "Align at 48 in first" : canSave ? "Ready" : "Stop driving and let speed settle");
            if (gamepad2.rightBumperWasPressed() && beforeSave != null) {
                shots = beforeSave;
                beforeSave = null;
                shotPrefs.edit().putString(POINTS, shots.encode()).apply();
                lastSample = "Undid last point";
                RobotLog.ii("HiveSample", "Undo, table=%s", shots.encode());
            } else if (gamepad2.aWasPressed()) {
                if (canSave) {
                    beforeSave = shots;
                    shots = shots.record(distance, shotTarget);
                    shotPrefs.edit().putString(POINTS, shots.encode()).apply();
                    lastSample = String.format(java.util.Locale.US, "%.2f in, %.0f target, %.0f actual",
                            distance, shotTarget, flywheelVelocity);
                    RobotLog.ii("HiveSample", "%s table=%s", lastSample, shots.encode());
                } else {
                    lastSample = "Not saved. Press A when ready.";
                }
            }
            telemetry.addData("Sample (G2 A)", lastSample);
        } else if (tracking && solution.leadSeconds > 0) {
            if (pivotDistance >= 1) {
                telemetry.addData("Strafe / aim (+ left)", "%+.1f in/s / %+.1f in",
                        (dx * vy - dy * vx) / pivotDistance,
                        (dx * solution.offsetY - dy * solution.offsetX) / pivotDistance);
            }
            telemetry.addData("Motion lead", "%s %.2f s, %.1f in, %+.0f ticks/s",
                    solution.estimated ? "Estimated" : "Table", solution.leadSeconds, effectiveRange,
                    movingTps - stationaryTps);
        } else if (!poseReady) {
            telemetry.addData("Motion lead off", pinpoint.getDeviceStatus());
        } else {
            telemetry.addLine("Motion lead off");
        }

        double command = hiveTrial() && !calibrating
                ? readiness.driverCommand(flywheelTarget, flywheelVelocity, now, fastMovingTrial)
                : readiness.command(flywheelTarget, flywheelVelocity, now);
        turret.setTeleOpVelocity(command, flywheelVelocity);

        String turretMode = turretCenteredMode ? "Centered" : resetStartPose != null ? "Reset"
                : outtakeRunning ? "Paused" : holdTurret ? "Hold (D-right resumes)"
                : manualTurret ? "Manual X/B" : !poseReady ? "Pose unavailable" : "Tracking";
        // The standalone tag reference is local. Use the same field transform as
        // the shot zones, including rotation, without changing the follower pose.
        Pose displayPose = poseReady && zoneKnown ? zonePose : null;
        boolean aiming = tracking && confirmedFrame && Double.isFinite(velocity.omega);
        aimField.update(displayPose, pivot, aiming ? cell : null, turret.tagConfirmed());
        telemetry.addData("Panels Field", !poseReady ? "Waiting for Pinpoint"
                : fieldPoseKnown ? "Field pose" : displayPose != null ? "Tag estimate"
                : "Need tags and heading: L3 down / R3 right");
        telemetry.addData("G2 RS turret command", "%s %+.1f deg / %.4f", turretMode,
                turret.commandedAngleDegrees(), turret.turretServo.getPosition());
        boolean monitoringFeed = flywheelTarget > 0 && (autoFeed || blockerOpen);
        boolean fresh = reportBatteryVoltage(monitoringFeed, pickup);
        if (fresh && monitoringFeed) {
            intake.sampleVelocityNow(now);
        }
        if (hiveTrial()) {
            int direction = PollenCounter.teleOpDirection(intakeRunning, outtakeRunning, blockerOpen, shootingEnabled);
            long motorMs = SystemClock.elapsedRealtime();
            compression.update(motorMs, pickup && direction > 0,
                    intake.targetTicksPerSecond(), intake.leftTicksPerSecond(), intake.rightTicksPerSecond(),
                    intake.leftCurrentAmps() + intake.rightCurrentAmps(), intake.currentSampleAgeMs(),
                    pickupBattery.stable(motorMs), pollen.estimate() == 3);
            Beams beams = direction < 0 ? Beams.UNKNOWN : ramp.read();
            long sampleMs = SystemClock.elapsedRealtime();
            boolean stable = pickupBattery.stable(sampleMs);
            RampSensor.observe(pollen, beams, sampleMs, direction, intake, pickup && stable, true);
            pollen.observeCompression(compression, beams.ramp);
            boolean missing = direction >= 0 && beams == Beams.UNKNOWN;
            indicator.show(missing ? ShooterLight.OFF : ShooterLight.inventory(pollen.estimate()));
            telemetry.addData("Pollen held", "%d / 4  %s%s", pollen.estimate(), indicator.status(),
                    missing ? " (hub unavailable)" : pollen.estimate() == 4 ? " (D2 confirmed)"
                            : pollen.fromLoad() ? " (compression)" : "");
            telemetry.addData("Ramp D0 / Intake D2", "%s / %s", beams.ramp, beams.intake);
            trackingLog.record(false, System.currentTimeMillis(), fieldPose.x(), fieldPose.y(),
                    Math.toDegrees(fieldPose.heading()), Math.toDegrees(velocity.omega), velocity.vx, velocity.vy,
                    turret.commandedAngleDegrees(), distance, flywheelTarget, flywheelVelocity,
                    turret.flywheelSetpointTps(), batteryVoltage, intake.targetTicksPerSecond(),
                    intake.leftTicksPerSecond(), intake.rightTicksPerSecond(), intake.leftCurrentAmps(),
                    intake.rightCurrentAmps(), shootingEnabled ? 1 : 0, blockerOpen ? 1 : 0, targetIndex,
                    turret.tagConfirmed() ? 1 : 0, hiveUpdates, guard.rejected(), frozen ? 1 : 0,
                    poseReady ? 1 : 0, guard.faults(), zoneKnown ? zoneX : Double.NaN,
                    zoneKnown ? zoneY : Double.NaN, trialShift, Math.toDegrees(rightHeading),
                    turretReady ? 1 : 0, candidateDx, candidateDy, intake.currentSampleAgeMs(),
                    settled ? 1 : 0, guard.refreshed() ? 1 : 0, tagGrace ? 1 : 0,
                    leftY, leftX, rightX, driveScale, turnScale,
                    outtakeRunning ? -1 : intakeRunning ? 1 : 0, RampSensor.raw(early.ramp), RampSensor.raw(beams.ramp),
                    earlyMs < 0 ? -1 : sampleMs - earlyMs, pollen.estimate(), pollen.fromLoad() ? 1 : 0,
                    pollen.arrivals(), stable ? 1 : 0, compression.amps(), compression.speed(),
                    RampSensor.raw(early.intake), RampSensor.raw(beams.intake), shooting ? 1 : 0,
                    pollen.rampCount(), pollen.intakePasses());
            telemetry.addData("Tracking file", trackingLog.status());
        }
        if ((now >= nextTrackingLog || fresh) && (flywheelTarget > 0 || manualBlockerOpen || Math.abs(velocity.omega) > 0.2)) {
            nextTrackingLog = now + TimeUnit.MILLISECONDS.toNanos(20);
            RobotLog.ii("HiveDrive", "mode=%s status=%s heading=%.1f yaw=%.1f turret=%.1f target=%.0f actual=%.0f open=%b manual=%b vx=%.1f vy=%.1f range=%.1f lead=%.2f enabled=%b amps=%.2f "
                    + "volts=%.2f fresh=%b setpoint=%.0f intakeCmd=%.0f intakeL=%.0f intakeR=%.0f "
                    + "intakeLAmps=%.2f intakeRAmps=%.2f intakeAmpsAgeMs=%d stack=%b "
                    + "cell=%d source=%s aligned=%b intercept=%b effective=%.2f kp=%.1f aimShiftX=%.1f cornerTrim=%.2f zoneKnown=%b zoneX=%.1f zoneY=%.1f tags=%s confirmed=%b nominal=%.0f frozen=%b rejected=%d poseFaults=%d turretReady=%b state=%s",
                    turretMode, pinpoint.getDeviceStatus(), Math.toDegrees(fieldPose.heading()),
                    Math.toDegrees(velocity.omega), turret.commandedAngleDegrees(),
                    flywheelTarget, flywheelVelocity, blockerOpen, manualBlockerOpen, vx, vy, distance,
                    tracking && !calibrating ? solution.leadSeconds : 0, shootingEnabled, flywheelAmps,
                    batteryVoltage, fresh, turret.flywheelSetpointTps(), intake.targetTicksPerSecond(),
                    intake.leftTicksPerSecond(), intake.rightTicksPerSecond(),
                    intake.leftCurrentAmps(), intake.rightCurrentAmps(), intake.currentSampleAgeMs(),
                    sequence.stacked(), targetIndex, fieldPoseKnown ? "field" : tape ? "tape"
                            : confirmedFrame ? "tags" : "none", referenced, trial != null, effectiveRange,
                    hiveTrial() ? Constants.TRIAL_FLYWHEEL_KP : Constants.TELEOP_FLYWHEEL_KP, trialShift, cornerTrim, zoneKnown, zoneKnown ? zoneX : Double.NaN, zoneKnown ? zoneY : Double.NaN, turret.tagState(), turret.tagConfirmed(), nominal, frozen, guard.rejected(), guard.faults(), turretReady, feedStatus);
        }
        if (intakeRunning && intake.currentSampleAgeMs() <= 100
                && intake.targetTicksPerSecond() >= (rapidFeed ? intake.RAPID_FEED_TPS : 1300)
                && (intake.leftTicksPerSecond() < 500 || intake.rightTicksPerSecond() < 500)
                && intake.leftCurrentAmps() + intake.rightCurrentAmps() > 8) {
            telemetry.addLine("Intake under heavy load - check ball path");
        }
        telemetry.addData("Turret trim (deg, + left)", "%+d", turretTrimDegrees);

        telemetry.addData("Blocker command", "%s %.4f", blockerOpen ? "Open" : "Closed",
                turret.blocker.getPosition());
        telemetry.addData("Flywheel feed speed (ticks/s)", "%.0f", minFeedTps);
        telemetry.addData("Intake running", intakeRunning);
        telemetry.addData("Outtake running", outtakeRunning);
        telemetry.addData("Intake velocity (ticks/s)", "Target %.0f | L %.0f | R %.0f",
                intake.targetTicksPerSecond(), intake.leftTicksPerSecond(), intake.rightTicksPerSecond());
        telemetry.addData("Intake current (A, last forward sample)", "L %.2f, R %.2f",
                intake.leftCurrentAmps(), intake.rightCurrentAmps());
        telemetry.addData("Turret flywheel on", flywheelTarget > 0);
        telemetry.addData("Flywheel target (ticks/s)", "%.1f", flywheelTarget);
        telemetry.addData("Flywheel command (ticks/s)", "%.1f", turret.flywheelSetpointTps());
        telemetry.addData("Flywheel actual (ticks/s)", "%.1f", flywheelVelocity);
        telemetry.addData("Flywheel error (TPS)", "%+.0f", flywheelVelocity - flywheelTarget);
        telemetry.addData("Flywheel trim (ticks/s)", "%+d", flywheelTrimTps);
        telemetry.addData("Flywheel selected (ticks/s)", "%.0f", shotTarget);
        telemetry.addData("Position reset", resetStatus);
        if (visionEnabled && !turretCenteredMode) {
            telemetry.addData("MegaTag2 last attempt", megaTag.lastDiagnostic());
        }
        reportPinpoint();
        telemetry.addData("Tracking XY (in)", "%.1f, %.1f", fieldPose.x(), fieldPose.y());
        telemetry.addData("Pinpoint heading (deg)", "%.1f", Math.toDegrees(fieldPose.heading()));
        telemetry.addData("Pinpoint yaw rate (deg/s)", "%.3f", Math.toDegrees(follower.velocity().omega));
        telemetry.update();
    }

    private int hiveUpdates;

    private Pose confirmHiveAimReference(Pose fieldPose, boolean audienceSide) {
        HiveAimObservation observation = turret.observeHiveAimPoint(fieldPose);
        if (observation == null || observation.audienceSide != audienceSide) {
            guard.breakSequence();
            pendingHiveReference = null;
            return null;
        }
        if (pendingHiveReference != null && observation.timestamp == pendingHiveReference.timestamp) {
            return null;
        }
        if (pendingHiveReference != null && observation.audienceSide == pendingHiveReference.audienceSide
                && Math.hypot(observation.point.x() - pendingHiveReference.point.x(),
                        observation.point.y() - pendingHiveReference.point.y()) <= HIVE_REFERENCE_AGREEMENT_IN) {
            if (!fieldPoseKnown && hiveTrial()) guard.observeHeading(observation.fieldRight);
            Pose average = new Pose(
                    (observation.point.x() + pendingHiveReference.point.x()) / 2,
                    (observation.point.y() + pendingHiveReference.point.y()) / 2);
            pendingHiveReference = observation;
            return average;
        }
        guard.breakSequence();
        if (!fieldPoseKnown && hiveTrial()) guard.observeHeading(observation.fieldRight);
        pendingHiveReference = observation;
        return null;
    }

    private void reportPinpoint() {
        telemetry.addData("Pinpoint status", pinpoint.getDeviceStatus());
        telemetry.addData("Raw Pinpoint (in, deg)", "%.1f, %.1f, %.1f", pinpoint.getPosX(DistanceUnit.INCH),
                pinpoint.getPosY(DistanceUnit.INCH), pinpoint.getHeading(AngleUnit.DEGREES));
        telemetry.addData("Pinpoint pod counts", "%d / %d", pinpoint.getEncoderX(), pinpoint.getEncoderY());
    }

    private boolean reportBatteryVoltage(boolean monitoringFeed, boolean pickup) {
        long now = System.nanoTime();
        long interval = monitoringFeed ? FEED_SAMPLE_NS : pickup ? PICKUP_SAMPLE_NS : BATTERY_SAMPLE_INTERVAL_NS;
        boolean fresh = lastBatterySampleAt == 0 || now - lastBatterySampleAt >= interval;
        if (fresh) {
            flywheelAmps = turret.flywheelCurrentAmps();
            double voltage = Double.POSITIVE_INFINITY;
            for (VoltageSensor sensor : hardwareMap.voltageSensor) {
                double reading = sensor.getVoltage();
                if (reading > 0 && Double.isFinite(reading)) {
                    voltage = Math.min(voltage, reading);
                }
            }
            batteryVoltage = Double.isFinite(voltage) ? voltage : Double.NaN;
            if (hiveTrial()) pickupBattery.sample(SystemClock.elapsedRealtime(), batteryVoltage);
            if (Double.isFinite(batteryVoltage)) minimumVoltage = Math.min(minimumVoltage, batteryVoltage);
            lastBatterySampleAt = now;
        }
        telemetry.addData("Flywheel current (A)", "%.2f", flywheelAmps);
        telemetry.addData("Battery voltage (V)", Double.isFinite(batteryVoltage)
                ? String.format(java.util.Locale.US, "%.2f", batteryVoltage) : "Unavailable");
        if (Double.isFinite(minimumVoltage)) {
            telemetry.addData("Minimum voltage (V)", "%.2f%s", minimumVoltage, minimumVoltage < 9 ? " - check power" : "");
        }
        return fresh;
    }

    private static double manualAxis(double value) {
        final double deadband = 0.15;
        return Math.copySign(Math.max(0, Math.abs(value) - deadband) / (1 - deadband), value);
    }

    private void toggleCenteredTurret() {
        holdTurret = false;
        turretCenteredMode = !turretCenteredMode;
        if (turretCenteredMode) {
            cancelPositionReset();
            resetStatus = "Disabled in manual turret mode";
        } else {
            resetStatus = visionEnabled ? "Press driver Y to request a reset" : "Limelight paused";
        }
    }

    private void cancelPositionReset() {
        resetRequested = false;
        resetStartPose = null;
        if (resetMeasurement != null) {
            resetMeasurement.cancel(true);
            resetMeasurement = null;
        }
    }

    private Pose updatePositionReset(Pose current, boolean turretOverride) {
        long now = System.nanoTime();
        if (gamepad1.yWasPressed()) {
            resetRequested = !resetRequested;
            resetStartPose = null;
            resetSweepIndex = 0;
            resetRetryAt = now;
            resetStatus = resetRequested ? "Queued" : "Canceled by driver";
        }

        boolean canMeasure = resetRequested && chassisStill()
                && !(turretOverride && Constants.LIMELIGHT_ROTATES_WITH_TURRET);
        if (resetRequested && !canMeasure) {
            resetStartPose = null;
            resetStatus = "Queued: waiting for the robot and camera to stop";
        } else if (resetStartPose != null) {
            boolean shifted = Math.hypot(current.x() - resetStartPose.x(), current.y() - resetStartPose.y()) > 1
                    || Math.abs(Math.IEEEremainder(current.heading() - resetStartPose.heading(), 2 * Math.PI))
                    > Math.toRadians(3);
            if (shifted) {
                resetStatus = "Queued: pose shifted during the measurement";
                resetStartPose = null;
            }
        }

        if (resetMeasurement != null && resetMeasurement.isDone()) {
            boolean advanceSweep = resetStartPose != null && Constants.LIMELIGHT_ROTATES_WITH_TURRET;
            try {
                Pose measured = resetMeasurement.get();
                if (resetStartPose != null) {
                    if (measured != null) {
                        current = new Pose(measured.x(), measured.y(), measured.heading());
                        follower.setPose(current);
                        java.util.Arrays.fill(hiveAimReferences, null);
                        java.util.Arrays.fill(tapeReference, false);
                        guard.resetStop();
                        pendingHiveReference = null;
                        fieldPoseKnown = true;
                        if (guard.reacquiring()) guard.referenceUpdated();
                        resetStatus = String.format(java.util.Locale.US, "Applied at (%.1f, %.1f)", current.x(), current.y());
                        resetRequested = false;
                        resetStartPose = null;
                    } else {
                        resetStatus = "Queued: waiting for a valid MegaTag2 pose";
                    }
                }
            } catch (ExecutionException e) {
                if (resetStartPose != null) {
                    resetStatus = "Queued: retrying Limelight";
                }
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
            resetMeasurement = null;
            resetRetryAt = now + POSE_RESET_RETRY_NS;
            if (advanceSweep && resetRequested) {
                resetSweepIndex = (resetSweepIndex + 1) % RESET_SWEEP_DEGREES.length;
                resetStartedAt = now;
                updateResetTurretAngle();
            }
        }

        if (canMeasure && resetRequested && resetStartPose == null && resetMeasurement == null) {
            resetStartPose = current;
            resetStartedAt = now;
            updateResetTurretAngle();
        }

        long settleTime = Constants.LIMELIGHT_ROTATES_WITH_TURRET ? TURRET_SETTLE_NS : 0;
        if (resetStartPose != null && resetMeasurement == null
                && now - resetStartedAt >= settleTime && now - resetRetryAt >= 0) {
            if (!fieldPoseKnown && !Double.isFinite(trialRightHeading) && hiveTrial()) {
                resetStatus = "Set field heading with L3 down or R3 right first";
                resetStartPose = null;
                return current;
            }
            double heading = !fieldPoseKnown && Double.isFinite(trialRightHeading)
                    ? current.heading() - trialRightHeading : current.heading();
            double turretAngle = resetTurretAngle;
            resetMeasurement = visionWorker.submit(() -> megaTag.measure(heading, turretAngle));
            resetStatus = "Reading MegaTag2 at " + turretAngle + " deg";
        }
        return current;
    }

    private void updateResetTurretAngle() {
        // Keep each sweep angle fixed while the camera settles and MegaTag2 samples it.
        resetTurretAngle = Constants.LIMELIGHT_ROTATES_WITH_TURRET
                ? turret.clampTurretAngleDegrees(RESET_SWEEP_DEGREES[resetSweepIndex] + turretTrimDegrees)
                : 0;
        resetStatus = Constants.LIMELIGHT_ROTATES_WITH_TURRET
                ? "Searching at " + resetTurretAngle + " deg"
                : "Queued: waiting for MegaTag2";
    }

    private boolean chassisStill() {
        Velocity velocity = follower.velocity();
        return Math.abs(gamepad1.left_stick_x) < 0.05 && Math.abs(gamepad1.left_stick_y) < 0.05
                && Math.abs(gamepad1.right_stick_x) < 0.05
                && Math.hypot(velocity.vx, velocity.vy) < 2 && Math.abs(velocity.omega) < Math.toRadians(8);
    }

    private void updateBlockerRumble(boolean firing, long now) {
        if (firing) {
            if (!firingWasActive || now - lastBlockerRumble >= TimeUnit.MILLISECONDS.toNanos(300)) {
                gamepad1.rumble(100);
                lastBlockerRumble = now;
            }
        } else if (firingWasActive) {
            gamepad1.stopRumble();
        }
        firingWasActive = firing;
    }

    @Override
    public void stop() {
        indicator.show(ShooterLight.OFF);
        flower.stop();
        gamepad1.stopRumble();
        if (visionWorker != null) {
            visionWorker.shutdownNow();
        }
        intake.stop();
        if (turretInitialized) {
            turret.moveBlocker("close");
            turret.setFlywheelVelocity(0);
            turret.stopTracking();
        }
        if (hiveTrial()) trackingLog.close();
        aimField.clear();
    }
}
