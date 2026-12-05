package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Feeder Test", group = "Calibration")
public class FeederTest extends OpMode {
    private static final double TEST_POWER = 0.25;
    private final ElapsedTime pulseTimer = new ElapsedTime();
    private CRServo feeder;
    private int pulseMs = 100;
    private boolean pulsing;

    @Override
    public void init() {
        feeder = hardwareMap.get(CRServo.class, "servoFeeder");
        feeder.setPower(0);
    }

    @Override
    public void start() {
        gamepad1.resetEdgeDetection();
    }

    @Override
    public void loop() {
        boolean increase = gamepad1.dpadUpWasPressed();
        boolean decrease = gamepad1.dpadDownWasPressed();
        boolean trigger = gamepad1.aWasPressed();
        if (!pulsing) {
            pulseMs = Math.max(50, Math.min(1000, pulseMs + (increase ? 25 : 0)
                    - (decrease ? 25 : 0)));
            if (trigger && gamepad1.right_bumper) {
                pulseTimer.reset();
                pulsing = true;
            }
        }

        pulsing = pulsing && gamepad1.right_bumper
                && pulseTimer.milliseconds() < pulseMs;
        feeder.setPower(pulsing ? TEST_POWER : 0);

        telemetry.addLine("Hold RB and tap A for one pulse. Release RB to stop.");
        telemetry.addLine("D-pad up/down adjusts pulse duration by 25 ms.");
        telemetry.addData("Pulse (ms)", pulseMs);
        telemetry.addData("Power", pulsing ? TEST_POWER : 0);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (feeder != null) {
            feeder.setPower(0);
        }
    }
}
