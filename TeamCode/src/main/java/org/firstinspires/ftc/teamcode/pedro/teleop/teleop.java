package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.subsystem.MegaTagPositionReset;
import org.firstinspires.ftc.teamcode.pedro.subsystem.intake;
import org.firstinspires.ftc.teamcode.pedro.subsystem.loader;
// import org.firstinspires.ftc.teamcode.pedro.subsystem.nectarSensors;
import org.firstinspires.ftc.teamcode.pedro.subsystem.turret;

import java.util.concurrent.ExecutionException;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import java.util.concurrent.TimeUnit;

import static org.firstinspires.ftc.teamcode.pedro.subsystem.turret.RED_HIVE_LATERAL_OFFSET_IN;

@TeleOp(name = "23382 Teleop")
public class teleop extends OpMode {

    private static final double FEEDER_POWER = 1.0;
    private static final long TURRET_SETTLE_NS = TimeUnit.MILLISECONDS.toNanos(700);
    private static final long POSE_RESET_RETRY_NS = TimeUnit.MILLISECONDS.toNanos(500);
    private static final int[] RESET_SWEEP_DEGREES = {0, 30, 60, 90, 120, 90, 60, 30,
            0, -30, -60, -90, -120, -90, -60, -30};

    private CRServo servoFeeder;
    private Follower follower;
    private GoBildaPinpointDriver pinpoint;
    private Pose fieldToAimFrame;
    private boolean fieldAimOriginKnown;
    private MegaTagPositionReset megaTag;
    private ExecutorService visionWorker;
    private Future<Pose> resetMeasurement;
    private boolean resetRequested;
    private Pose resetStartPose;
    private long resetStartedAt;
    private long resetRetryAt;
    private int resetSweepIndex;
    private String resetStatus = "Press driver Y to request a reset";
    intake intake = new intake();
    turret turret = new turret();
    loader loader = new loader();
    // nectarSensors nectar = new nectarSensors();
    private int loaderPresses;
    private boolean intakeRunning;
    private boolean blockerToggledOpen;
    private boolean feederEnabled;
    // private long nectarMissingSinceNanos = -1;

    @Override
    public void init() {
        follower = Constants.createForTeleOp(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        intake.initMotors(hardwareMap);
        turret.init(hardwareMap);
        megaTag = new MegaTagPositionReset(hardwareMap.get(Limelight3A.class, "limelight"));
        visionWorker = Executors.newSingleThreadExecutor();
        loader.init(hardwareMap);
        // nectar.init(hardwareMap);
        loader.position("up");
        turret.moveBlocker("close");
        servoFeeder = hardwareMap.get(CRServo.class, "servoFeeder");
        servoFeeder.setPower(0);
    }

    @Override
    public void init_loop() {
        if (gamepad1.x) {
            Constants.selectedTeam = Constants.colorLeft;
        } else if (gamepad1.b) {
            Constants.selectedTeam = Constants.colorRight;
        }

        telemetry.addData("Team selection", Constants.selectedTeam);
        follower.localizer.update();
        if (gamepad1.dpadUpWasPressed()
                && pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
            pinpoint.recalibrateIMU();
        }
        Pose pose = follower.pose();
        telemetry.addData("Pinpoint field pose (in, deg)", "%.1f, %.1f, %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Pinpoint status", pinpoint.getDeviceStatus());
        telemetry.addData("Pinpoint yaw rate (deg/s)", "%.3f", Math.toDegrees(follower.velocity().omega));
        telemetry.addLine("D-pad up: recalibrate Pinpoint while the robot is stationary");
        telemetry.addData("Select team", "X = %s, B = %s", Constants.colorLeft, Constants.colorRight);
        telemetry.update();
    }

    @Override
    public void start() {
        gamepad1.resetEdgeDetection();
        follower.localizer.update();
        Pose aimOrigin = Constants.consumeTeleOpAimOrigin();
        fieldAimOriginKnown = aimOrigin != null;
        if (aimOrigin == null) {
            aimOrigin = follower.pose();
        }
        fieldToAimFrame = aimOrigin.invert();
    }

    @Override
    public void loop() {
        follower.manual(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x
        );

        if (gamepad1.leftBumperWasPressed()) {
            loaderPresses++;
            if (loaderPresses % 2 == 0) {
                loader.position("up");
            } else {
                loader.position("down");
            }
        }
        if(gamepad1.dpad_up){
            loader.positionManual(1);
        }else if (gamepad1.dpad_down){
            loader.positionManual(0);
        }

        boolean outtakeRunning = gamepad1.left_trigger > 0.5;
        boolean intakePressed = gamepad1.rightTriggerWasPressed();
        boolean feederTogglePressed = gamepad1.rightBumperWasPressed();
        if (outtakeRunning || intakePressed) {
            intakeRunning = !outtakeRunning && !intakeRunning;
            feederEnabled = false;
            blockerToggledOpen = false;
        } else {
            if (feederTogglePressed && intakeRunning) {
                feederEnabled = !feederEnabled;
                blockerToggledOpen = feederEnabled;
            }
            if (gamepad1.dpadLeftWasPressed()) {
                blockerToggledOpen = !blockerToggledOpen;
                if (!blockerToggledOpen) {
                    feederEnabled = false;
                }
            }
        }
        boolean blockerOpen = outtakeRunning || gamepad2.left_trigger_pressed
                || (blockerToggledOpen && !gamepad2.left_bumper);
        turret.moveBlocker(blockerOpen ? "open" : "close");
        double feederPower = outtakeRunning ? -FEEDER_POWER
                : (feederEnabled && blockerOpen ? FEEDER_POWER : 0);
        servoFeeder.setPower(feederPower);
        if (outtakeRunning) {
            intake.setPowerGradual(-1);
        } else if (intakeRunning) {
            intake.setPowerGradual(1);
        } else {
            intake.setPowerGradual(0);
        }

        double flywheelTarget = intakeRunning ? Constants.FLYWHEEL_TARGET_TPS : 0;
        // boolean nectarDetected = nectar.nectarPresent(telemetry);
        // if (intakeRunning && !nectarDetected) {
        //     flywheelTarget = Constants.POLLEN_FLYWHEEL_TARGET_TPS;
        // }
        follower.update();
        boolean manualTurret = gamepad2.b || gamepad2.x;
        Pose fieldPose = updatePositionReset(follower.pose(), manualTurret || outtakeRunning);

        // Aim immediately after the odometry update, before slower vision/telemetry work.
        if (resetStartPose != null && Constants.LIMELIGHT_ROTATES_WITH_TURRET) {
            turret.setTurretAngleDegrees(RESET_SWEEP_DEGREES[resetSweepIndex]);
        } else if (!outtakeRunning) {
            if (manualTurret) {
                turret.moveTurretManual(gamepad2.b ? 1 : 0);
            } else {
                turret.aimAtGoal(fieldToAimFrame.compose(fieldPose), telemetry);
            }
        }
        turret.setFlywheelVelocity(flywheelTarget);
        turret.trackHive(fieldPose, telemetry);

        // long now = System.nanoTime();
        // if (nectarDetected) {
        //     nectarMissingSinceNanos = -1;
        // } else if (nectarMissingSinceNanos < 0) {
        //     nectarMissingSinceNanos = now;
        // }
        if (gamepad2.y) {
            turret.moveLink("open");
        } else if (gamepad2.a) {
            turret.moveLink("close");
        // } else {
        //     boolean openLink = nectarMissingSinceNanos >= 0 && now - nectarMissingSinceNanos >= 350_000_000L;
        //     turret.moveLink(openLink ? "open" : "close");
        }

        telemetry.addData("Target Position(block)", turret.blocker.getPosition());
        telemetry.addData("Target Position(linkage)", turret.linkage.getPosition());
        telemetry.addData("Target Position(turret)", turret.turretServo.getPosition());
        telemetry.addData("Target Position(loaderLeft)", loader.loaderLeft.getPosition());
        telemetry.addData("Target Position(loaderRight)", loader.loaderRight.getPosition());
        telemetry.addData("Feeder power", feederPower);
        telemetry.addData("Intake running", intakeRunning);
        telemetry.addData("Outtake running", outtakeRunning);
        telemetry.addData("Turret flywheel on", intakeRunning);
        telemetry.addData("Flywheel target (ticks/s)", "%.1f", flywheelTarget);
        telemetry.addData("Flywheel actual (ticks/s)", "%.1f", turret.getFlywheelVelocity());
        telemetry.addData("Position reset", resetStatus);
        telemetry.addData("MegaTag2 last attempt", megaTag.lastDiagnostic());
        telemetry.addData("Pinpoint yaw rate (deg/s)", "%.3f", Math.toDegrees(follower.velocity().omega));
        telemetry.update();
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
                        current = new Pose(measured.x(), measured.y(), current.heading());
                        follower.setPose(current);
                        if (!fieldAimOriginKnown) {
                            Pose aimOrigin = Constants.RED_HIVE_AIM_ORIGIN;
                            if (Constants.isBlue()) {
                                aimOrigin = new Pose(144, 144, Math.PI).compose(aimOrigin)
                                        .compose(new Pose(0, RED_HIVE_LATERAL_OFFSET_IN));
                            }
                            fieldToAimFrame = aimOrigin.invert();
                            fieldAimOriginKnown = true;
                        }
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
                resetStatus = "Searching at " + RESET_SWEEP_DEGREES[resetSweepIndex] + " deg";
            }
        }

        if (canMeasure && resetRequested && resetStartPose == null && resetMeasurement == null) {
            resetStartPose = current;
            resetStartedAt = now;
            resetStatus = Constants.LIMELIGHT_ROTATES_WITH_TURRET
                    ? "Searching at " + RESET_SWEEP_DEGREES[resetSweepIndex] + " deg"
                    : "Queued: waiting for MegaTag2";
        }

        long settleTime = Constants.LIMELIGHT_ROTATES_WITH_TURRET ? TURRET_SETTLE_NS : 0;
        if (resetStartPose != null && resetMeasurement == null
                && now - resetStartedAt >= settleTime && now - resetRetryAt >= 0) {
            double heading = current.heading();
            int turretAngle = Constants.LIMELIGHT_ROTATES_WITH_TURRET ? RESET_SWEEP_DEGREES[resetSweepIndex] : 0;
            resetMeasurement = visionWorker.submit(() -> megaTag.measure(heading, turretAngle));
            resetStatus = "Reading MegaTag2 at " + turretAngle + " deg";
        }
        return current;
    }

    private boolean chassisStill() {
        Velocity velocity = follower.velocity();
        return Math.abs(gamepad1.left_stick_x) < 0.05 && Math.abs(gamepad1.left_stick_y) < 0.05
                && Math.abs(gamepad1.right_stick_x) < 0.05
                && Math.hypot(velocity.vx, velocity.vy) < 2 && Math.abs(velocity.omega) < Math.toRadians(8);
    }

    @Override
    public void stop() {
        if (visionWorker != null) {
            visionWorker.shutdownNow();
        }
        if (servoFeeder != null) {
            servoFeeder.setPower(0);
        }
        turret.stopTracking();
    }
}
