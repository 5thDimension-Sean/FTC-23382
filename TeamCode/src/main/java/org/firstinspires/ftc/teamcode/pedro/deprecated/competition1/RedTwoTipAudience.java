package org.firstinspires.ftc.teamcode.pedro.deprecated.competition1;

import org.firstinspires.ftc.teamcode.pedro.deprecated.AutoField;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

@Disabled
@Autonomous(name = "Red Two Tip Audience", group = "Competition 1", preselectTeleOp = "23382 Teleop")
public class RedTwoTipAudience extends GardenAuto {
    public RedTwoTipAudience() {
        super(Strategy.TWO_TIP, AutoField.RED);
    }
}
