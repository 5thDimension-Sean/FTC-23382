package org.firstinspires.ftc.teamcode.pedro;

import android.os.SystemClock;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.teamcode.pedro.subsystem.TunerRunLog;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.pedro.subsystem.intake;
import org.firstinspires.ftc.teamcode.pedro.subsystem.RampSensor;
import org.firstinspires.ftc.teamcode.pedro.subsystem.RampSensor.Beams;
import org.firstinspires.ftc.teamcode.pedro.subsystem.ShooterIndicator;

import java.util.concurrent.ExecutionException;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;

/** Intake and sensor diagnostic. No drivetrain or shooter commands. */
@TeleOp(name = "HuskyLens Pollen + Ramp", group = "Test")
public class FloorBallTest extends LinearOpMode {
    protected boolean useCamera() { return true; }
    // Match turret.moveBlocker without initializing the turret or shooter.
    private static final double OPEN = 0.25, CLOSED = 0.47;
    private int yellowId = 4;
    private PollenCounter counter = new PollenCounter();
    private final IntakeCompression.Battery battery = new IntakeCompression.Battery();
    private Future<HuskyLens.Block[]> pending;
    private long requested, frameTime = -1;
    private int visible;
    private final java.util.Set<Integer> ids = new java.util.TreeSet<>();
    private String cameraStatus = "Waiting";

    @Override public void runOpMode() throws InterruptedException {
        // Same raw input as Ramp Sensor Finder. No robot configuration edit required.
        RampSensor ramp = new RampSensor(hardwareMap);
        if (!ramp.available()) {
            telemetry.addLine("Missing Expansion Hub 2 - cannot read D0 / D2");
            telemetry.update();
            waitForStart();
            return;
        }
        int attempts = 0;
        // Driver labels for validating sensors. Pickup attempts can fail.
        int held = -1;
        ShooterIndicator indicator = new ShooterIndicator();
        TunerRunLog log = new TunerRunLog("Pollen", "running", "hub2_D0", "estimated_held",
                "yellow_id", "visible", "single_camera_id", "intake_direction", "events", "recent_yellow", "sustained_occupancy",
                "blocker_command", "attempt", "target_tps", "left_tps", "right_tps",
                "left_A", "right_A", "current_age_ms", "driver_held",
                "compression", "window_A", "window_tps", "camera_enabled", "count_from_load", "early_D0", "sample_spacing_ms",
                "battery_V", "minimum_V", "voltage_stable", "early_D2", "hub2_D2", "ramp_count", "D2_passes");
        long nextBatteryMs = 0;
        IntakeCompression compression = new IntakeCompression();
        HuskyLens camera = useCamera() ? hardwareMap.tryGet(HuskyLens.class, "husky") : null;
        try {
            if (camera != null && camera.knock()) {
                camera.selectAlgorithm(HuskyLens.Algorithm.COLOR_RECOGNITION);
            } else camera = null;
        } catch (RuntimeException failure) {
            camera = null;
        }
        ServoImplEx blocker = hardwareMap.get(ServoImplEx.class, "blocker");
        blocker.setPwmRange(new PwmControl.PwmRange(500, 2500));
        blocker.setPosition(CLOSED);
        boolean toggledOpen = false, blockerOpen = false;
        ExecutorService worker = Executors.newSingleThreadExecutor();
        boolean running = false;
        intake rollers = new intake();
        boolean controlsReady = false, forward = false;
        try {
            log.start();
            rollers.initTeleOp(hardwareMap);
            indicator.init(hardwareMap, ShooterLight.OFF);
            while (!isStopRequested()) {
                if (SystemClock.elapsedRealtime() >= nextBatteryMs) {
                    double volts = Double.POSITIVE_INFINITY;
                    for (VoltageSensor sensor : hardwareMap.voltageSensor) {
                        try {
                            double value = sensor.getVoltage();
                            if (value > 0 && Double.isFinite(value)) volts = Math.min(volts, value);
                        } catch (RuntimeException unavailable) {
                            // Other hubs may still provide a valid battery reading.
                        }
                    }
                    long measured = SystemClock.elapsedRealtime();
                    battery.sample(measured, volts);
                    nextBatteryMs = measured + 100;
                }
                int direction = 0;
                Beams early = Beams.UNKNOWN;
                long earlyMs = -1;
                if (!isStarted()) {
                    if (useCamera()) telemetry.addLine("D-pad up/down yellow ID");
                    telemetry.addData("TeleOp pickup", "%d TPS", rollers.competitionFeedTps(false));
                    telemetry.addLine("Start empty. G1 R2 toggles intake, L2 reverses and resets count");
                    if (gamepad1.dpadUpWasPressed()) yellowId++;
                    if (gamepad1.dpadDownWasPressed()) yellowId = Math.max(1, yellowId - 1);
                } else if (!running || gamepad1.aWasPressed()) {
                    running = true;
                    attempts = 0;
                    held = 0;
                    counter = new PollenCounter();
                    compression = new IntakeCompression();
                    frameTime = -1;
                    cameraStatus = "Waiting";
                    // Ignore a camera request from before reset.
                    requested = 0;
                }
                if (running) {
                    if (gamepad2.dpadUpWasPressed()) held = Math.min(4, held + 1);
                    if (gamepad2.dpadDownWasPressed()) held = Math.max(0, held - 1);
                    if (gamepad1.yWasPressed()) attempts++;
                    boolean pressed = gamepad1.rightTriggerWasPressed();
                    boolean reverse = gamepad1.left_trigger > 0.5;
                    if (!controlsReady) {
                        controlsReady = gamepad1.left_trigger < 0.1 && gamepad1.right_trigger < 0.1;
                        reverse = false;
                    } else if (reverse || pressed) {
                        forward = !reverse && !forward;
                        toggledOpen = false;
                    }
                    if (gamepad2.dpadLeftWasPressed() && !reverse) toggledOpen = !toggledOpen;
                    blockerOpen = reverse || gamepad2.left_trigger_pressed
                            || (toggledOpen && !gamepad2.left_bumper);
                    blocker.setPosition(blockerOpen ? OPEN : CLOSED);
                    direction = PollenCounter.teleOpDirection(forward, reverse, blockerOpen, false);
                    // Sample on each side of motor I/O so a short pulse can be
                    // observed even if it clears before the next control loop.
                    if (!useCamera() && direction > 0) {
                        early = ramp.read();
                        earlyMs = SystemClock.elapsedRealtime();
                        RampSensor.observe(counter, early, earlyMs, direction, rollers,
                                !blockerOpen && battery.stable(earlyMs), true);
                    }
                    rollers.runCompetitionFeed(forward, reverse, false);
                    long now = System.nanoTime();
                    if (useCamera()) {
                        rollers.sampleVelocity(now);
                        if (forward) rollers.sampleForwardCurrent(now);
                    } else {
                        rollers.samplePickup(now, forward);
                    }
                    long motorMs = SystemClock.elapsedRealtime();
                    compression.update(motorMs, forward && !blockerOpen,
                            rollers.targetTicksPerSecond(), rollers.leftTicksPerSecond(), rollers.rightTicksPerSecond(),
                            rollers.leftCurrentAmps() + rollers.rightCurrentAmps(), rollers.currentSampleAgeMs(),
                            battery.stable(motorMs), !useCamera() && counter.estimate() == 3);
                    telemetry.addData("Compression", "%s  %.2f A  %.0f TPS",
                            compression.detected() ? "LOADED" : "Unconfirmed", compression.amps(), compression.speed());
                    telemetry.addData("Pickup attempts (G1 Triangle)", attempts);
                    telemetry.addData("Intake target / left / right TPS", "%.0f / %.0f / %.0f",
                            rollers.targetTicksPerSecond(), rollers.leftTicksPerSecond(), rollers.rightTicksPerSecond());
                    if (reverse) held = 0;
                    telemetry.addData("Manual held (G2 up/down)", held);
                    telemetry.addData("G1 R2 toggle / L2 reverse + reset", !controlsReady ? "Release triggers"
                            : reverse ? "REVERSE" : forward ? "ON" : "OFF");
                }
                telemetry.addData("Blocker command", "%s %.2f", blockerOpen ? "OPEN" : "CLOSED",
                        blockerOpen ? OPEN : CLOSED);
                telemetry.addLine("G2 D-pad left toggles | LT opens | LB holds toggle closed");
                if (camera != null) pollCamera(camera, worker);
                if (useCamera()) telemetry.addData("Floor pollen (ID " + yellowId + ")", camera == null ? "Check husky"
                        : frameTime < 0 ? cameraStatus
                        : SystemClock.elapsedRealtime() - frameTime > 350 ? "Stale" : Integer.toString(visible));
                Beams state = ramp.read();
                long sampleMs = SystemClock.elapsedRealtime();
                telemetry.addData("Battery", "%.2f V  min %.2f V  %s", battery.volts(), battery.minimum(),
                        battery.stable(sampleMs) ? "Stable" : "Beam only");
                telemetry.addData("Ramp D0 / Intake D2", "%s / %s", state.ramp, state.intake);
                double raw = RampSensor.raw(state.ramp);
                if (running) {
                    RampSensor.observe(counter, state, sampleMs, direction, rollers,
                            forward && !blockerOpen && battery.stable(sampleMs), !useCamera());
                    if (!useCamera()) counter.observeCompression(compression, state.ramp);
                    indicator.show(direction >= 0 && state == Beams.UNKNOWN
                            ? ShooterLight.OFF : ShooterLight.inventory(counter.estimate()));
                    telemetry.addData("Estimated held", "%d / 4  %s%s", counter.estimate(), indicator.status(),
                            counter.estimate() == 4 ? " (D2 confirmed)" : counter.fromLoad() ? " (compression)" : "");
                }
                if (!running && frameTime >= 0 && SystemClock.elapsedRealtime() - frameTime <= 350) {
                    telemetry.addData("Camera IDs in view", ids.isEmpty() ? "None" : ids.toString());
                }
                if (running) {
                    telemetry.addData("Ramp", counter.sustainedOccupancy() ? "Occupied 0.5s+ (count unknown)" : "No sustained detection");
                    telemetry.addData("Ramp events", counter.arrivals());
                    if (useCamera()) telemetry.addData("With floor sighting in prior 1.5 s", counter.withSightings());
                    telemetry.addLine(counter.armed() ? "Ready | A resets" : "Waiting for clear ramp | A resets");
                }
                boolean fresh = frameTime >= 0 && SystemClock.elapsedRealtime() - frameTime <= 350;
                log.record(false, running ? 1 : 0, raw, running ? counter.estimate() : -1, yellowId, fresh ? visible : -1,
                        fresh && ids.size() == 1 ? ids.iterator().next() : -1, direction,
                        counter.arrivals(), counter.withSightings(), counter.sustainedOccupancy() ? 1 : 0,
                        blockerOpen ? OPEN : CLOSED, attempts, rollers.targetTicksPerSecond(),
                        rollers.leftTicksPerSecond(), rollers.rightTicksPerSecond(),
                        forward ? rollers.leftCurrentAmps() : Double.NaN,
                        forward ? rollers.rightCurrentAmps() : Double.NaN, rollers.currentSampleAgeMs(), held,
                        compression.detected() ? 1 : 0, compression.amps(), compression.speed(), useCamera() ? 1 : 0,
                        counter.fromLoad() ? 1 : 0, RampSensor.raw(early.ramp), earlyMs < 0 ? -1 : sampleMs - earlyMs,
                        battery.volts(), battery.minimum(), battery.stable(sampleMs) ? 1 : 0,
                        RampSensor.raw(early.intake), RampSensor.raw(state.intake),
                        counter.rampCount(), counter.intakePasses());
                telemetry.addData("Pollen log", log.status());
                telemetry.update();
                sleep(!useCamera() && forward ? 2 : 10);
            }
        } finally {
            rollers.stop();
            blocker.setPosition(CLOSED);
            indicator.show(ShooterLight.OFF);
            worker.shutdownNow();
            log.close();
        }
    }

    // Keep slow camera requests out of the ramp sampling loop.
    private void pollCamera(HuskyLens camera, ExecutorService worker) throws InterruptedException {
        long now = SystemClock.elapsedRealtime();
        if (pending != null && pending.isDone()) {
            try {
                HuskyLens.Block[] blocks = pending.get();
                if (requested != 0 && now - requested <= 350) {
                    visible = 0;
                    ids.clear();
                    for (HuskyLens.Block b : blocks) {
                        ids.add(b.id);
                        if (PollenCounter.candidate(b.id, yellowId, b.width, b.height)) visible++;
                    }
                    frameTime = requested;
                    counter.floor(visible, frameTime);
                }
            } catch (ExecutionException failure) {
                frameTime = -1;
                cameraStatus = "Read failed";
            }
            pending = null;
        }
        if (pending == null && now - requested >= 80) {
            requested = now;
            pending = worker.submit(() -> camera.blocks());
        }
    }
}
