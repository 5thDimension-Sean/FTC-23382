package org.firstinspires.ftc.teamcode.pedro.deprecated.competition1;

import org.firstinspires.ftc.teamcode.pedro.deprecated.AutoField;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

@Disabled
@Autonomous(name = "Red One Tip Audience", group = "Competition 1", preselectTeleOp = "23382 Teleop")
public class RedOneTipAudience extends GardenAuto {
    public RedOneTipAudience() {
        super(Strategy.ONE_TIP, AutoField.RED);
    }
}
