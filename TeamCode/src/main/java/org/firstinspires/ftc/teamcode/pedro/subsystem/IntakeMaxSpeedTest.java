package org.firstinspires.ftc.teamcode.pedro.subsystem;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Intake Max Speed Test", group = "Tuners")
public class IntakeMaxSpeedTest extends IntakeAxleTest {
    @Override protected boolean fullPowerTest() {
        return true;
    }
}
