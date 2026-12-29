package org.firstinspires.ftc.teamcode.pedro.subsystem;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.pedro.PollenCounter;
import org.firstinspires.ftc.teamcode.pedro.PollenCounter.Reading;

/** Active-high beams on Expansion Hub 2. Both inputs come from one bulk read. */
public final class RampSensor {
    public enum Beams {
        UNKNOWN(Reading.UNKNOWN, Reading.UNKNOWN),
        CLEAR(Reading.CLEAR, Reading.CLEAR),
        RAMP_ONLY(Reading.BLOCKED, Reading.CLEAR),
        INTAKE_ONLY(Reading.CLEAR, Reading.BLOCKED),
        BOTH(Reading.BLOCKED, Reading.BLOCKED);

        public final Reading ramp, intake;

        Beams(Reading ramp, Reading intake) {
            this.ramp = ramp;
            this.intake = intake;
        }
    }

    private LynxModule hub;

    public RampSensor(HardwareMap map) {
        for (LynxModule module : map.getAll(LynxModule.class)) {
            if (module.getModuleAddress() == 2) hub = module;
        }
    }

    public boolean available() { return hub != null; }

    public Beams read() {
        if (hub == null) return Beams.UNKNOWN;
        try {
            LynxModule.BulkData data = hub.getBulkData();
            if (data.isFake()) return Beams.UNKNOWN;
            boolean ramp = data.getDigitalChannelState(0);
            boolean intake = data.getDigitalChannelState(2);
            if (ramp) return intake ? Beams.BOTH : Beams.RAMP_ONLY;
            return intake ? Beams.INTAKE_ONLY : Beams.CLEAR;
        } catch (RuntimeException failure) {
            return Beams.UNKNOWN;
        }
    }

    public static double raw(Reading state) {
        return state == Reading.UNKNOWN ? Double.NaN : state == Reading.BLOCKED ? 1 : 0;
    }

    /** Use the motor sample available at this crossing, including its age. */
    public static void observe(PollenCounter counter, Beams state, long ms, int direction,
                               intake rollers, boolean useLoad, boolean allowQuickPass) {
        double target = rollers.targetTicksPerSecond();
        double left = rollers.leftTicksPerSecond(), right = rollers.rightTicksPerSecond();
        double amps = rollers.leftCurrentAmps() + rollers.rightCurrentAmps();
        long age = rollers.currentSampleAgeMs();
        counter.sample(state.ramp, state.intake, ms, direction,
                useLoad && allowQuickPass && PollenCounter.passing(target, left, right, amps, age));
    }
}
