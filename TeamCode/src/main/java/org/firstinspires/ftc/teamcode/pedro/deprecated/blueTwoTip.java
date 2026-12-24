package org.firstinspires.ftc.teamcode.pedro.deprecated;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Disabled
@Autonomous(name = "blueTwoTip", group = "Auto", preselectTeleOp = "23382 Teleop")
public class blueTwoTip extends redTwoTip {
    public blueTwoTip() {
        // Rotate around (72, 72) in Pedro's corner-origin field coordinates.
        super(Constants.colorLeft, Constants.BLUE_FIELD_ROTATION);
    }
}
