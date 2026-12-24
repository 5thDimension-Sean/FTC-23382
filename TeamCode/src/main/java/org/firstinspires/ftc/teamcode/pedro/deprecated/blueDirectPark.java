package org.firstinspires.ftc.teamcode.pedro.deprecated;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Disabled
@Autonomous(name = "blueDirectPark", group = "Auto", preselectTeleOp = "23382 Teleop")
public class blueDirectPark extends redDirectPark {
    public blueDirectPark() {
        super(Constants.colorLeft, Constants.BLUE_FIELD_ROTATION);
    }
}
