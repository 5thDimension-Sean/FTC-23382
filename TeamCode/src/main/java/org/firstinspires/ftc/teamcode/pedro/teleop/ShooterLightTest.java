package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.pedro.ShooterLight;
import org.firstinspires.ftc.teamcode.pedro.subsystem.ShooterIndicator;

@TeleOp(name = "Shooter RGB Test", group = "Tuners")
public final class ShooterLightTest extends OpMode {
    private final ShooterIndicator indicator = new ShooterIndicator();

    @Override public void init() {
        indicator.init(hardwareMap);
        telemetry.addData("Servo rgb", indicator.status());
    }

    @Override public void loop() {
        indicator.show(ShooterLight.status(gamepad1.b));
        telemetry.addLine("Hold G1 B for red. Release for green.");
        telemetry.addData("Servo rgb", indicator.status());
    }

    @Override public void stop() { indicator.show(ShooterLight.OFF); }
}
