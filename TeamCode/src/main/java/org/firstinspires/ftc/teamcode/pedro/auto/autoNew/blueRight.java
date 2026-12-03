package org.firstinspires.ftc.teamcode.pedro.auto.autoNew;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "blueRight", group = "Auto", preselectTeleOp = "23382 Teleop")
public class blueRight extends redLeft {
    private static final double FIELD_SIZE_IN = 144.0;

    public blueRight() {
        // Rotate around (72, 72) in Pedro's corner-origin field coordinates.
        super(Constants.colorLeft, new Pose(FIELD_SIZE_IN, FIELD_SIZE_IN, Math.PI));
    }
}
