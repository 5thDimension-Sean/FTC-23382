package org.firstinspires.ftc.teamcode.pedro.subsystem;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Turret Flywheel PIDF Tuner", group = "Tuners")
public class TurretFlywheelTuner extends OpMode {
    private final String[] gainNames = {"P", "I", "D", "F"};
    private final double[] gains = {Constants.TELEOP_FLYWHEEL_KP, Constants.TURRET_FLYWHEEL_KI,
            Constants.TELEOP_FLYWHEEL_KD, Constants.TELEOP_FLYWHEEL_KF};
    private final turret flywheelControl = new turret();
    private final TunerRunLog runLog = new TunerRunLog("flywheel",
            "target_tps", "setpoint_tps", "measured_tps", "error_tps", "kp", "ki", "kd", "kf");
    private final TunerSteps steps = TunerSteps.forMotor();
    private DcMotorEx flywheel;
    private DcMotor.RunMode previousMode;
    private PIDFCoefficients previousGains;
    private int selectedGain;
    private boolean previousRight;
    private boolean previousLeft;
    private boolean previousUp;
    private boolean previousDown;

    @Override
    public void init() {
        flywheel = hardwareMap.get(DcMotorEx.class, "turret");
        previousMode = flywheel.getMode();
        previousGains = flywheel.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheelControl.initFlywheel(flywheel);
        applyGains();
        telemetry.addData("Flywheel motor", "turret");
        telemetry.addData("Sample peak (ticks/s)", Constants.FLYWHEEL_TARGET_TPS);
        telemetry.update();
    }

    @Override
    public void start() {
        steps.reset();
        runLog.start();
    }

    @Override
    public void loop() {
        if (gamepad1.dpad_right && !previousRight) {
            selectedGain = (selectedGain + 1) % gains.length;
        }
        if (gamepad1.dpad_left && !previousLeft) {
            selectedGain = (selectedGain + gains.length - 1) % gains.length;
        }
        boolean increase = gamepad1.dpad_up && !previousUp;
        boolean decrease = gamepad1.dpad_down && !previousDown;
        if (increase != decrease) {
            double step = 0.1;
            if (gamepad1.left_bumper) {
                step = 1.0;
            }
            if (decrease) {
                step = -step;
            }
            gains[selectedGain] = Math.max(0, gains[selectedGain] + step);
            applyGains();
        }
        previousRight = gamepad1.dpad_right;
        previousLeft = gamepad1.dpad_left;
        previousUp = gamepad1.dpad_up;
        previousDown = gamepad1.dpad_down;

        double target = 0;
        int phase = steps.update(gamepad1.right_bumper, gamepad1.a);
        if (phase >= 0) {
            target = Constants.FLYWHEEL_TARGET_TPS * steps.target();
        } else if (gamepad1.right_bumper && !steps.locked()) {
            target = Constants.FLYWHEEL_TARGET_TPS * gamepad1.right_trigger;
        }
        if (target > 0) {
            flywheelControl.setFlywheelVelocity(target);
        } else {
            flywheelControl.stopFlywheel();
        }
        double measured = flywheelControl.getFlywheelVelocity();
        double setpoint = flywheelControl.flywheelSetpointTps();
        runLog.sample(target, setpoint, measured, target - measured, gains[0], gains[1], gains[2], gains[3]);
        telemetry.addData("CSV", runLog.status());
        telemetry.addLine("Manual: RB + RT. Sample: hold RB + A for 21 s with RT released.");
        telemetry.addData("Sample peak (ticks/s)", Constants.FLYWHEEL_TARGET_TPS);
        telemetry.addData("Sample", steps.status());
        telemetry.addLine("D-pad left/right selects gain, up/down adjusts. Hold LB for larger steps.");
        telemetry.addData("Selected gain", gainNames[selectedGain]);
        telemetry.addData("TELEOP_FLYWHEEL_KP", gains[0]);
        telemetry.addData("TURRET_FLYWHEEL_KI", gains[1]);
        telemetry.addData("TELEOP_FLYWHEEL_KD", gains[2]);
        telemetry.addData("TELEOP_FLYWHEEL_KF", gains[3]);
        telemetry.addData("Target (ticks/s)", "%.1f", target);
        telemetry.addData("Ramped setpoint (ticks/s)", "%.1f", setpoint);
        telemetry.addData("Measured (ticks/s)", "%.1f", measured);
        telemetry.addData("Error (ticks/s)", "%.1f", target - measured);
        telemetry.addData("Match feed threshold (ticks/s)", "%.1f", Constants.FLYWHEEL_MIN_FEED_TPS);
        telemetry.addData("Flywheel at feed speed", target > 0 && measured >= Constants.FLYWHEEL_MIN_FEED_TPS);
        telemetry.update();
    }

    private void applyGains() {
        flywheel.setVelocityPIDFCoefficients(gains[0], gains[1], gains[2], gains[3]);
    }

    @Override
    public void stop() {
        if (flywheel != null) {
            flywheelControl.stopFlywheel();
            if (previousGains != null) {
                flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, previousGains);
            }
            if (previousMode != null) {
                flywheel.setMode(previousMode);
            }
        }
        runLog.close();
    }
}
