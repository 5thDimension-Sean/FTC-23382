package org.firstinspires.ftc.teamcode.pedro.deprecated;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Disabled
@Autonomous(name = "blueScoretable", group = "Auto", preselectTeleOp = "23382 Teleop")
public class blueScoreTable extends redScoreTable {
    public blueScoreTable() {
        super(Constants.colorLeft, Constants.BLUE_FIELD_ROTATION);
    }
}
