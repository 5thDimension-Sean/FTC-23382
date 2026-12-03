package org.firstinspires.ftc.teamcode.pedro.auto.autoNew;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "blueRightUP", group = "Auto", preselectTeleOp = "23382 Teleop")
public class blueRightUP extends redLeftUP {
    public blueRightUP() {
        super(Constants.colorLeft, new Pose(144, 144, Math.PI));
    }
}
