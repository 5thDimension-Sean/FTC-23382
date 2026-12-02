package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.subsystem.intake;
import org.firstinspires.ftc.teamcode.pedro.subsystem.loader;
import org.firstinspires.ftc.teamcode.pedro.subsystem.nectarSensors;
import org.firstinspires.ftc.teamcode.pedro.subsystem.turret;

@TeleOp(name = "23382 Teleop")
public class teleop extends OpMode {

    private Follower follower;
    private Pose fieldToPlayFrame;
    intake intake = new intake();
    turret turret = new turret();
    loader loader = new loader();
    nectarSensors nectar = new nectarSensors();
    private int loaderPresses;
    private int intakePresses;
    private int flywheelPresses;
    private long nectarMissingSinceNanos = -1;
    private long flywheelStartNanos = -1;

    @Override
    public void init() {
        follower = Constants.createForTeleOp(hardwareMap);
        intake.init(hardwareMap);
        turret.init(hardwareMap);
        loader.init(hardwareMap);
        nectar.init(hardwareMap);
        loader.position("up");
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
        Pose pose = follower.pose();
        telemetry.addData("Pinpoint field pose (in, deg)", "%.1f, %.1f, %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Select team", "X = %s, B = %s", Constants.colorLeft, Constants.colorRight);
        telemetry.update();
    }

    @Override
    public void start() {
        gamepad1.resetEdgeDetection();
        follower.localizer.update();
        fieldToPlayFrame = follower.pose().invert();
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

        boolean outtakeRunning = gamepad1.left_trigger > 0.5;
        boolean intakePressed = gamepad1.rightTriggerWasPressed();
        boolean flywheelPressed = gamepad1.rightBumperWasPressed();
        if (outtakeRunning) {
            // Outtake cancels both toggles, including button presses while reversing.
            intakePresses = 0;
            flywheelPresses = 0;
        } else {
            if (intakePressed) {
                intakePresses++;
                if (intakePresses % 2 == 0) {
                    flywheelPresses = 0;
                }
            }
            if (flywheelPressed) {
                flywheelPresses++;
            }
        }
        boolean intakeRunning = intakePresses % 2 != 0;
        boolean flywheelRunning = flywheelPresses % 2 != 0;
        // Kickers only feed forward while the flywheel is running.
        intake.setKickersEnabled(flywheelRunning);
        if (outtakeRunning) {
            intake.setPowerGradual(-1);
        } else if (intakeRunning) {
            intake.setPowerGradual(1);
        } else {
            intake.setPowerGradual(0);
        }

        boolean nectarDetected = nectar.nectarPresent(telemetry);
        double flywheelTarget = 0;
        if (flywheelRunning) {
            flywheelTarget = nectarDetected ? 1800.0 : 1700.0;
        }
        follower.update();

        long now = System.nanoTime();
        if (flywheelRunning) {
            if (flywheelStartNanos < 0) {
                flywheelStartNanos = now;
            }
        } else {
            flywheelStartNanos = -1;
        }
        // Blocker may open only after the flywheel has had 0.25 s to wind up.
        boolean flywheelWoundUp = flywheelRunning && now - flywheelStartNanos >= 250_000_000L;

        // Aim immediately after the odometry update, before slower vision/telemetry work.
        boolean manualTurret = gamepad2.b || gamepad2.x;
        if (!outtakeRunning) {
            if (manualTurret) {
                turret.moveTurretManual(gamepad2.b ? 1 : 0);
            } else {
                // Keep Pinpoint in field coordinates and aim using the PLAY-relative pose.
                turret.aimAtGoal(fieldToPlayFrame.compose(follower.pose()), telemetry);
            }
        }
        turret.setFlywheelVelocity(flywheelTarget);
        turret.trackHive(follower.pose(), telemetry);

        // Open the linkage after 0.35 s without nectar unless gamepad 2 commands it.
        if (nectarDetected) {
            nectarMissingSinceNanos = -1;
        } else if (nectarMissingSinceNanos < 0) {
            nectarMissingSinceNanos = now;
        }
        if (gamepad2.y) {
            turret.moveLink("open");
        } else if (gamepad2.a) {
            turret.moveLink("close");
        } else {
            boolean openLink = nectarMissingSinceNanos >= 0 && now - nectarMissingSinceNanos >= 350_000_000L;
            turret.moveLink(openLink ? "open" : "close");
        }

        if (outtakeRunning || gamepad2.left_trigger_pressed) {
            turret.moveBlocker("open");
        } else if (gamepad2.left_bumper) {
            turret.moveBlocker("close");
        } else if (flywheelRunning) {
            turret.moveBlocker(flywheelWoundUp ? "open" : "close");
        } else if (manualTurret) {
            turret.moveBlocker("open");
        } else if (intakeRunning) {
            turret.moveBlocker("close");
        }

        telemetry.addData("Target Position(block)", turret.blocker.getPosition());
        telemetry.addData("Target Position(linkage)", turret.linkage.getPosition());
        telemetry.addData("Target Position(turret)", turret.turretServo.getPosition());
        telemetry.addData("Target Position(loaderLeft)", loader.loaderLeft.getPosition());
        telemetry.addData("Target Position(loaderRight)", loader.loaderRight.getPosition());
        telemetry.addData("Intake running", intakeRunning);
        telemetry.addData("Outtake running", outtakeRunning);
        telemetry.addData("Turret flywheel on", flywheelRunning);
        telemetry.addData("Flywheel target (ticks/s)", "%.1f", flywheelTarget);
        telemetry.addData("Flywheel actual (ticks/s)", "%.1f", turret.getFlywheelVelocity());
        telemetry.update();
    }

    @Override
    public void stop() {
        turret.stopTracking();
    }
}
