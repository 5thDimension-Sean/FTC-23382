package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Red Audience 3TIP", group = "Test", preselectTeleOp = "23382 Teleop")
public final class RedAudience3Tip extends Audience3Tip {
    public RedAudience3Tip() {
        super(AutoPaths.RED);
    }
}
