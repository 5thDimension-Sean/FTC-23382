package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.RobotLog;

@TeleOp(name = "Chain Matchloader Tuner", group = "Tuners")
public final class ChainLoaderTuner extends OpMode {
    private ServoImplEx servo;
    // One unit = 1 microsecond over the existing 500-2500 us PWM range.
    private static final int COARSE_STEP = 100; // 0.0500 per tap
    private int units;
    private boolean armed;

    @Override public void init() {
        servo = hardwareMap.get(ServoImplEx.class, "loaderLeft");
        servo.setPwmDisable();
        servo.setPwmRange(new PwmControl.PwmRange(500, 2500));
        units = 997; // Previous left stowed command, 0.4985.
        armed = false;
        report();
    }

    @Override public void init_loop() { report(); }

    @Override public void start() { gamepad1.resetEdgeDetection(); }

    @Override public void loop() {
        boolean arm = gamepad1.aWasPressed();
        int delta = (gamepad1.dpadUpWasPressed() ? COARSE_STEP: 0)
                - (gamepad1.dpadDownWasPressed() ? COARSE_STEP : 0)
                + (gamepad1.dpadRightWasPressed() ? 1 : 0)
                - (gamepad1.dpadLeftWasPressed() ? 1 : 0);
        boolean wasArmed = armed;
        if (gamepad1.b) {
            servo.setPwmDisable();
            armed = false;
        } else if (!armed && arm) {
            servo.setPosition(units / 2000.0);
            servo.setPwmEnable();
            armed = true;
        } else if (delta != 0) {
            units = Math.max(0, Math.min(2000, units + delta));
            if (armed) servo.setPosition(units / 2000.0);
        }
        if (wasArmed != armed || delta != 0) {
            RobotLog.ii("ChainLoader", "active=%b deltaUs=%d command=%.4f", armed, delta, units / 2000.0);
        }
        report();
    }

    private void report() {
        telemetry.addData("loaderLeft / Control Hub 5", armed ? "ACTIVE" : "PREVIEW - PWM off");
        telemetry.addData("Position command", "%.4f  (%d us)", units / 2000.0, 500 + units);
        telemetry.addLine("G1 A applies preview and enables motion. B releases servo.");
        telemetry.addData("D-pad per tap", "Up/down +/-%.4f | right/left +/-0.0005", COARSE_STEP / 2000.0);
        telemetry.addLine("Old left values: stowed 0.4985 | drive 0.4685 | down 0.3250");
    }

    @Override public void stop() {
        if (servo != null) servo.setPwmDisable();
    }
}
