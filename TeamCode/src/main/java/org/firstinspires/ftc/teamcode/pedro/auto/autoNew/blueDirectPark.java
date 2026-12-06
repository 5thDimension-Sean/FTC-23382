package org.firstinspires.ftc.teamcode.pedro.auto.autoNew;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "blueDirectPark", group = "Auto", preselectTeleOp = "23382 Teleop")
public class blueDirectPark extends redDirectPark {
    public blueDirectPark() {
        super(Constants.colorLeft, Constants.BLUE_FIELD_ROTATION);
    }
}
