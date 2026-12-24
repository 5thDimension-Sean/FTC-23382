package org.firstinspires.ftc.teamcode.pedro.subsystem;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@TeleOp(name = "Intake Axle Test", group = "Tuners")
public class IntakeAxleTest extends OpMode {
    private final intake rollers = new intake();
    private final TunerRunLog log = new TunerRunLog("intake",
            "target_tps", "left_tps", "right_tps", "left_a", "right_a", "volts", "reversing",
            "open_loop", "power", "reference_tps");
    private DcMotorEx left, right;
    private VoltageSensor battery;
    private boolean armed, running;
    private long start, nextSample;
    private boolean currentStopped;
    private long highSince;

    protected boolean fullPowerTest() {
        return false;
    }

    @Override public void init() {
        if (fullPowerTest()) rollers.init(hardwareMap);
        else rollers.initTeleOp(hardwareMap);
        left = hardwareMap.get(DcMotorEx.class, "intakeLeft");
        right = hardwareMap.get(DcMotorEx.class, "intakeRight");
        battery = hardwareMap.voltageSensor.iterator().next();
        telemetry.addLine("Intake only. After PLAY, hold G1 RT for up to 10 s. Release to stop.");
        if (fullPowerTest()) telemetry.addLine("100% power test. Empty intake, keep clear.");
    }

    @Override public void loop() {
        boolean held = gamepad1.right_trigger > 0.5;
        if (!held) armed = true;
        if (armed && held && !running) {
            armed = false;
            currentStopped = false;
            highSince = 0;
            log.start();
            start = nextSample = System.nanoTime();
            running = true;
        }
        long now = System.nanoTime();
        if (running && (!held || now - start >= 10_000_000_000L)) finish();
        telemetry.addData("CSV", log.status() == null ? "Ready" : log.status());
        if (!running) {
            if (currentStopped) telemetry.addLine("Test stopped due to sustained high current.");
            telemetry.addLine(armed ? "Hold G1 RT to record" : "Release G1 RT to rearm");
            return;
        }
        double power = 0;
        if (fullPowerTest()) power = rollers.runOpenLoopTest((now - start) / 1e9);
        else rollers.runTeleOp(true, false);
        telemetry.addData("Recording (s)", "%.1f / 10", (now - start) / 1e9);
        if (now < nextSample) return;
        nextSample = now + 40_000_000L;
        double l = left.getVelocity(), r = right.getVelocity();
        double la = left.getCurrent(CurrentUnit.AMPS), ra = right.getCurrent(CurrentUnit.AMPS);
        // Preserve a stop-only current cutoff on the bench. Never pulse reverse.
        if ((la >= 3.5 || ra >= 3.5) && (fullPowerTest() ? power >= 0.6
                : Math.abs(l) < 500 && Math.abs(r) < 500)) {
            if (highSince == 0) highSince = now;
            if (now - highSince >= 300_000_000L) {
                currentStopped = true;
                finish();
                return;
            }
        } else highSince = 0;
        double target = rollers.targetTicksPerSecond();
        log.sample(target, l, r, la, ra, battery.getVoltage(), 0,
                fullPowerTest() ? 1 : 0, power, intake.TELEOP_TARGET_TPS);
        if (fullPowerTest()) telemetry.addData("Motor power", "%.0f%%", 100 * power);
        else telemetry.addData("Target (ticks/s)", "%.0f", target);
        telemetry.addData("L / R (ticks/s)", "%.0f / %.0f", l, r);
        telemetry.addData("Current L / R (A)", "%.2f / %.2f", la, ra);
        telemetry.update();
    }

    private void finish() {
        rollers.stop();
        running = false;
        log.close();
    }

    @Override public void stop() {
        finish();
    }
}
