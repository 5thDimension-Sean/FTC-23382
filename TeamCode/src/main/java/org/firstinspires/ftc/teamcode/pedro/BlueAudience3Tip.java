package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Blue Audience 3TIP", group = "Test", preselectTeleOp = "23382 Teleop")
public final class BlueAudience3Tip extends Audience3Tip {
    public BlueAudience3Tip() {
        super(AutoPaths.BLUE);
    }
}
