package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Run the same intake, ramp and indicator test without accessing the HuskyLens. */
@TeleOp(name = "Intake Compression Test", group = "Test")
public final class IntakeCompressionTest extends FloorBallTest {
    @Override protected boolean useCamera() { return false; }
}
