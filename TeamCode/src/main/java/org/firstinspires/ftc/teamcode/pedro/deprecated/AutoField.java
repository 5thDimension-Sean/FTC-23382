package org.firstinspires.ftc.teamcode.pedro.deprecated;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/** Route coordinates are authored on red. Hive positions stay in the actual field frame. */
public enum AutoField {
    RED(Constants.colorRight), BLUE(Constants.colorLeft);

    private static final PoseFactory DEGREES = PoseFactory.degrees();
    public final String alliance;

    AutoField(String alliance) {
        this.alliance = alliance;
    }

    public Pose pose(double x, double y, double degrees) {
        Pose red = DEGREES.of(x, y, degrees);
        return this == BLUE ? Constants.BLUE_FIELD_ROTATION.compose(red) : red;
    }

    public Pose control(double x, double y) {
        return pose(x, y, 0);
    }
}
