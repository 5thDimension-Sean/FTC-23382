package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;

/** Applies field-position corrections without rewriting Pinpoint during TeleOp. */
final class TeleOpLocalizer implements Localizer {
    private final Localizer odometry;
    private double offsetX;
    private double offsetY;

    TeleOpLocalizer(Localizer odometry) {
        this.odometry = odometry;
    }

    @Override
    public void setPose(Pose pose) {
        Pose tracked = odometry.pose();
        if (pose.heading() != tracked.heading()) {
            odometry.setPose(pose);
            offsetX = 0;
            offsetY = 0;
        } else {
            offsetX = pose.x() - tracked.x();
            offsetY = pose.y() - tracked.y();
        }
    }

    @Override
    public MotionState state() {
        MotionState state = odometry.state();
        Pose tracked = state.pose();
        return state.withPose(new Pose(tracked.x() + offsetX, tracked.y() + offsetY, tracked.heading()));
    }

    @Override
    public void update() {
        odometry.update();
    }

    @Override
    public void reset() {
        odometry.reset();
        offsetX = 0;
        offsetY = 0;
    }
}
