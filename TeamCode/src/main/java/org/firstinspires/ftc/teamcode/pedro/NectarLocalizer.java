package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Check one Pinpoint sample before allowing Pedro to use it for motor commands. */
final class NectarLocalizer implements Localizer {
    private final Localizer sensor;
    private boolean sampled;

    NectarLocalizer(HardwareMap hardware) {
        sensor = new PinpointLocalizer(hardware, Constants.localizerConfig);
    }

    void sample() {
        sensor.update();
        sampled = true;
    }

    @Override public void update() {
        if (!sampled) sensor.update();
        sampled = false;
    }

    @Override public MotionState state() { return sensor.state(); }
    @Override public void setPose(Pose pose) { sensor.setPose(pose); }
    @Override public void reset() { sensor.reset(); }
}
