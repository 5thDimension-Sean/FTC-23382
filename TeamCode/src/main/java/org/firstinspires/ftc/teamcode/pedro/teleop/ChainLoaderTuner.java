package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

@TeleOp(name = "Chain Matchloader Tuner", group = "Tuners")
public final class ChainLoaderTuner extends OpMode {
    private ServoImplEx servo;
    // One unit = 1 microsecond over the existing 500-2500 us PWM range.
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
        int delta = (gamepad1.dpadUpWasPressed() ? 10 : 0)
                - (gamepad1.dpadDownWasPressed() ? 10 : 0)
                + (gamepad1.dpadRightWasPressed() ? 1 : 0)
                - (gamepad1.dpadLeftWasPressed() ? 1 : 0);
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
        report();
    }

    private void report() {
        telemetry.addData("loaderLeft / Control Hub 5", armed ? "ACTIVE" : "PREVIEW - PWM off");
        telemetry.addData("Position command", "%.4f  (%d us)", units / 2000.0, 500 + units);
        telemetry.addLine("G1 A applies preview and enables motion. B releases servo.");
        telemetry.addLine("D-pad up/down +/-0.0050 | right/left +/-0.0005 per tap");
        telemetry.addLine("Old left values: stowed 0.4985 | drive 0.4685 | down 0.3250");
    }

    @Override public void stop() {
        if (servo != null) servo.setPwmDisable();
    }
}
