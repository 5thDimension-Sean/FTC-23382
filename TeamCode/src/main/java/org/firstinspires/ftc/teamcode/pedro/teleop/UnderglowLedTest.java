package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;

@TeleOp(name = "Underglow LED Test", group = "Test")
public final class UnderglowLedTest extends OpMode {
    private String status;
    private GoBildaPrismDriver prism;
    private boolean pressed;

    @Override public void init() {
        prism = hardwareMap.tryGet(GoBildaPrismDriver.class, "underglow");
        if (prism == null) {
            status = "Configure goBILDA Prism as underglow on Expansion Hub I2C 1";
        } else {
            select(false);
        }
        telemetry.addData("Prism", status);
    }

    @Override public void init_loop() { telemetry.addData("Prism", status); }
    private void select(boolean blueAndWhite) {
        int id = blueAndWhite ? prism.showBlueWhiteFlow() : prism.showBluePinkFlow();
        status = id == 3 ? (blueAndWhite ? "Blue-white gradient flow" : "Blue-pink gradient flow")
                : "Expected ID 3, got " + id + ". Check XT30 power and I2C port.";
    }

    @Override public void loop() {
        boolean down = gamepad1.x || gamepad1.b;
        if (prism != null && down && !pressed) select(gamepad1.b);
        pressed = down;
        telemetry.addLine("X: blue-pink flow | B: blue-white flow");
        telemetry.addData("Prism", status);
    }
}
