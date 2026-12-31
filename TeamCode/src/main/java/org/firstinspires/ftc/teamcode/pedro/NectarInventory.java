package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.GardenTestSequence.Stage;
import org.firstinspires.ftc.teamcode.pedro.subsystem.RampSensor;
import org.firstinspires.ftc.teamcode.pedro.subsystem.RampSensor.Beams;
import org.firstinspires.ftc.teamcode.pedro.subsystem.ShooterIndicator;

/** Shared RGB and pickup estimate. An unknown count never requests a retry. */
final class NectarInventory {
    private final PollenCounter counter = new PollenCounter();
    private final ShooterIndicator rgb = new ShooterIndicator();
    private RampSensor sensor;
    private boolean lightFailed, tracking;
    private Beams beams = Beams.UNKNOWN;
    private long nextReadMs;
    private int lastShown = -1;
    private Stage lastStage;
    private long residualUntilMs;
    private long residualBlockedSinceMs = -1;
    private long nextResidualReadMs;
    private String residualStatus = "Not checked";
    private String lastResidualLog;

    void init(HardwareMap map) {
        try {
            sensor = new RampSensor(map);
        } catch (RuntimeException failure) {
            RobotLog.ww("NectarInventory", "Beam inputs unavailable: %s", failure);
        }
        try {
            rgb.init(map, ShooterLight.OFF);
        } catch (RuntimeException failure) {
            disableLight(failure);
        }
    }

    private void disableLight(RuntimeException failure) {
        lightFailed = true;
        RobotLog.ww("NectarInventory", "RGB disabled: %s", failure);
    }

    private void show(ShooterLight color) {
        if (lightFailed) return;
        try {
            rgb.show(color);
        } catch (RuntimeException failure) {
            disableLight(failure);
        }
    }

    void off() { show(ShooterLight.OFF); }

    int estimate() {
        return tracking && beams != Beams.UNKNOWN ? counter.estimate() : -1;
    }

    void report(Telemetry telemetry) {
        boolean available = sensor != null && sensor.available();
        telemetry.addData("Pollen estimate", !available ? "Hub 2 unavailable"
                : !tracking ? "Waiting for pickup"
                : beams == Beams.UNKNOWN ? "Unknown" : counter.estimate() + " / 4");
        telemetry.addData("Pollen RGB", lightFailed ? "Unavailable" : rgb.status());
        if (tracking) telemetry.addData("Ramp D0 / Intake D2", "%s / %s", beams.ramp, beams.intake);
        telemetry.addData("Post-shot feed sensor", residualStatus);
    }

    private static boolean shooting(Stage stage) {
        return stage == Stage.PRELOAD || stage == Stage.FAR_SHOT || stage == Stage.FLOWER_SHOT;
    }

    private static boolean afterShot(Stage stage) {
        return stage == Stage.CLEAR_SHOT || stage == Stage.FAR_CLEAR || stage == Stage.FLOWER_CLEAR;
    }

    private void checkPostShotFeedPath(long nowMs) {
        if (sensor == null || !sensor.available()) {
            residualStatus = "Hub 2 unavailable";
            return;
        }
        if (nowMs < nextResidualReadMs) return;
        nextResidualReadMs = nowMs + 25;
        Beams observed = sensor.read();
        if (observed == Beams.UNKNOWN) {
            residualStatus = "Sensor read unavailable";
            residualBlockedSinceMs = -1;
            return;
        }
        beams = observed;
        if (observed == Beams.CLEAR) {
            residualBlockedSinceMs = -1;
            residualStatus = "Clear";
            return;
        }
        if (residualBlockedSinceMs < 0) residualBlockedSinceMs = nowMs;
        residualStatus = nowMs - residualBlockedSinceMs >= 100
                ? "Possible ball remains in feed path (D0=" + observed.ramp + ", D2=" + observed.intake + ")"
                : "Checking beam obstruction";
    }

    // Read on both sides of a long loop, with a gap between Hub transactions.
    void sample(boolean collecting) {
        if (!collecting || sensor == null || !sensor.available()) return;
        long ms = System.nanoTime() / 1_000_000L;
        if (ms < nextReadMs) return;
        beams = sensor.read();
        ms = System.nanoTime() / 1_000_000L;
        nextReadMs = ms + (beams == Beams.UNKNOWN ? 500 : 10);
        // Auto runs open-loop pickup. TeleOp's 1400 TPS compression thresholds
        // do not apply, so use only the two physical beams.
        counter.sample(beams.ramp, beams.intake, ms, 1, false);
        tracking = true;
    }

    void update(Stage stage, boolean left, boolean collecting, boolean open, Telemetry telemetry) {
        long nowMs = System.nanoTime() / 1_000_000L;
        if (shooting(lastStage) && afterShot(stage)) {
            residualUntilMs = nowMs + 500;
            residualBlockedSinceMs = -1;
            residualStatus = "Checking";
        }
        // Preloaded balls did not cross the beams. Hold the pickup count while
        // aiming, then clear it on actual feed, including a feed with no sensor.
        if (open && tracking) {
            counter.sample(PollenCounter.Reading.UNKNOWN, PollenCounter.Reading.UNKNOWN,
                    System.nanoTime() / 1_000_000L, -1, false);
            tracking = false;
            beams = Beams.UNKNOWN;
        } else if (!open) {
            sample(collecting);
        }
        if (!open && nowMs < residualUntilMs) checkPostShotFeedPath(nowMs);
        int held = estimate();
        show(ShooterLight.inventory(held));
        report(telemetry);
        if (!residualStatus.equals(lastResidualLog)
                && (residualStatus.startsWith("Possible ball") || residualStatus.equals("Clear")
                || residualStatus.contains("unavailable"))) {
            RobotLog.ii("NectarInventory", "post-shot feed sensor=%s", residualStatus);
            lastResidualLog = residualStatus;
        }
        if (stage != lastStage || held != lastShown) {
            RobotLog.ii("NectarInventory", "stage=%s left=%b held=%d D0=%s D2=%s ramp=%d passes=%d",
                    stage, left, held, beams.ramp, beams.intake, counter.rampCount(), counter.intakePasses());
            lastShown = held;
            lastStage = stage;
        }
    }
}
