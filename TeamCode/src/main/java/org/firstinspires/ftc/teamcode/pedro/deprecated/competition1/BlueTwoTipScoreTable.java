package org.firstinspires.ftc.teamcode.pedro.deprecated.competition1;

import org.firstinspires.ftc.teamcode.pedro.deprecated.AutoField;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

@Disabled
@Autonomous(name = "Blue Two Tip ScoreTable", group = "Competition 1", preselectTeleOp = "23382 Teleop")
public class BlueTwoTipScoreTable extends GardenAuto {
    public BlueTwoTipScoreTable() {
        super(Strategy.TWO_TIP, AutoField.BLUE);
    }
}
