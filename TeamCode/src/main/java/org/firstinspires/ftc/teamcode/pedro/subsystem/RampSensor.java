package org.firstinspires.ftc.teamcode.pedro.subsystem;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.pedro.PollenCounter;
import org.firstinspires.ftc.teamcode.pedro.PollenCounter.Reading;

/** Active-high beam on Expansion Hub 2, digital channel 0. No configuration alias needed. */
public final class RampSensor {
    private LynxModule hub;

    public RampSensor(HardwareMap map) {
        for (LynxModule module : map.getAll(LynxModule.class)) {
            if (module.getModuleAddress() == 2) hub = module;
        }
    }

    public boolean available() { return hub != null; }

    public Reading read() {
        if (hub == null) return Reading.UNKNOWN;
        try {
            LynxModule.BulkData data = hub.getBulkData();
            if (!data.isFake()) return data.getDigitalChannelState(0) ? Reading.BLOCKED : Reading.CLEAR;
        } catch (RuntimeException failure) {
            // A failed read is not a clear ramp.
        }
        return Reading.UNKNOWN;
    }

    public static double raw(Reading state) {
        return state == Reading.UNKNOWN ? Double.NaN : state == Reading.BLOCKED ? 1 : 0;
    }

    /** Use the motor sample available at this crossing, including its age. */
    public static void observe(PollenCounter counter, Reading state, long ms, int direction,
                               intake rollers, boolean useLoad, boolean allowQuickPass) {
        double target = rollers.targetTicksPerSecond();
        double left = rollers.leftTicksPerSecond(), right = rollers.rightTicksPerSecond();
        double amps = rollers.leftCurrentAmps() + rollers.rightCurrentAmps();
        long age = rollers.currentSampleAgeMs();
        counter.ramp(state, ms, direction,
                useLoad && PollenCounter.loaded(target, left, right, amps, age),
                useLoad && allowQuickPass && PollenCounter.passing(target, left, right, amps, age));
    }
}
