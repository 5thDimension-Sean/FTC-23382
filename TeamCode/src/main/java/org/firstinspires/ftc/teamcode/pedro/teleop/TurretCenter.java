package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.pedro.subsystem.turret;

@TeleOp(name = "Turret Center", group = "Tuners")
public class TurretCenter extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        turret turretRotation = new turret();
        turretRotation.initRotation(hardwareMap);

        telemetry.addLine("Press PLAY to command turretServo to center.");
        telemetry.update();
        waitForStart();
        if (!opModeIsActive()) {
            return;
        }

        turretRotation.setTurretAngleDegrees(0.0);
        telemetry.addData("Servo position command", "%.3f", turretRotation.turretServo.getPosition());
        telemetry.addLine("Verify the turret points straight ahead.");
        telemetry.update();

        while (opModeIsActive()) {
            idle();
        }
    }
}
