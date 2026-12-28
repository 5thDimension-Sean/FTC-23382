package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;

@TeleOp(name = "Underglow LED Test", group = "Test")
public final class UnderglowLedTest extends OpMode {
    private String status;

    @Override public void init() {
        GoBildaPrismDriver prism = hardwareMap.tryGet(GoBildaPrismDriver.class, "underglow");
        if (prism == null) {
            status = "Configure goBILDA Prism as underglow on Expansion Hub I2C 1";
        } else {
            int id = prism.showBlue();
            status = id == 3 ? "ID 3 confirmed. Solid blue sent. LED count " + prism.getNumberOfLEDs()
                    : "Expected ID 3, got " + id + ". Check XT30 power and I2C port.";
        }
        telemetry.addData("Prism", status);
    }

    @Override public void init_loop() { telemetry.addData("Prism", status); }
    @Override public void loop() { telemetry.addData("Prism", status); }
}
