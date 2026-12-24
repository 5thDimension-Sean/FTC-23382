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
        indicator.show(gamepad1.b ? ShooterLight.RED : gamepad1.y ? ShooterLight.YELLOW
                : gamepad1.a ? ShooterLight.GREEN : ShooterLight.OFF);
        telemetry.addLine("Hold G1 A green / B red / Y yellow. Release for off.");
        telemetry.addData("Servo rgb", indicator.status());
    }

    @Override public void stop() { indicator.show(ShooterLight.OFF); }
}
