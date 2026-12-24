package org.firstinspires.ftc.teamcode.pedro.subsystem;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Axon Position Tuner", group = "Tuners")
public class AxonPositionTuner extends OpMode {
    private final turret rotation = new turret();
    private final TunerSteps steps = TunerSteps.forServo();
    private final TunerRunLog log = new TunerRunLog("axon",
            "target_deg", "command_deg", "servo_position");
    private AxonPositionController controller;
    private long previous;
    private double command;
    private boolean hasCommand;

    @Override
    public void init() {
        rotation.initRotation(hardwareMap);
        telemetry.addLine("Start centered. Check clearance to +/-60 degrees. No position feedback.");
        telemetry.update();
    }

    @Override
    public void start() {
        steps.reset();
        controller = new AxonPositionController(0);
        command = 0;
        hasCommand = false;
        previous = System.nanoTime();
    }

    @Override
    public void loop() {
        long now = System.nanoTime();
        double dt = (now - previous) / 1e9;
        previous = now;
        int phase = steps.update(gamepad1.right_bumper, gamepad1.a, now);
        telemetry.addLine("Hold RB + A for 8 s (+/-60 deg). Release to hold last command.");
        telemetry.addData("Command limit (deg/s)", AxonPositionController.RATE_DEG_S);
        telemetry.addData("Sample", steps.status());
        double target = phase >= 0 ? steps.target() : command;
        if (phase >= 0) {
            if (!hasCommand) log.start();
            command = controller.update(target, dt, Double.NaN);
            rotation.setTurretAngleDegrees(command);
            hasCommand = true;
        }
        if (hasCommand) {
            log.sample(target, command, rotation.turretServo.getPosition());
            telemetry.addData("Target (deg)", target);
            telemetry.addData("Command (deg)", command);
        }
        telemetry.addLine("Actual angle unavailable (no feedback wire)");
        telemetry.addData("CSV", hasCommand ? log.status() : "Waiting for sample");
        telemetry.update();
    }

    @Override
    public void stop() {
        log.close();
    }
}
