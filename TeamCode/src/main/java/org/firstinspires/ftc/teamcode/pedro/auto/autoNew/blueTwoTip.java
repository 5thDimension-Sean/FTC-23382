package org.firstinspires.ftc.teamcode.pedro.auto.autoNew;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "blueTwoTip", group = "Auto", preselectTeleOp = "23382 Teleop")
public class blueTwoTip extends redTwoTip {
    public blueTwoTip() {
        // Rotate around (72, 72) in Pedro's corner-origin field coordinates.
        super(Constants.colorLeft, Constants.BLUE_FIELD_ROTATION);
    }
}
