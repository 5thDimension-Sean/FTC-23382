package org.firstinspires.ftc.teamcode.pedro.auto.autoNew;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pedro.Constants;

public class blueAudience extends redAudience {
    public blueAudience() {
        // Rotate around (72, 72) in Pedro's corner-origin field coordinates.
        super(Constants.colorLeft, Constants.BLUE_FIELD_ROTATION);
    }
}
