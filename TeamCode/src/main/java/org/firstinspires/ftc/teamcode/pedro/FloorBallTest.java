package org.firstinspires.ftc.teamcode.pedro;

import android.os.SystemClock;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.firstinspires.ftc.teamcode.pedro.subsystem.TunerRunLog;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedro.subsystem.intake;
import org.firstinspires.ftc.teamcode.pedro.subsystem.ShooterIndicator;

import java.util.List;
import java.util.concurrent.ExecutionException;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;

/** Intake and sensor diagnostic. No drivetrain or shooter commands. */
@TeleOp(name = "HuskyLens Pollen + Ramp", group = "Test")
public final class FloorBallTest extends LinearOpMode {
    // Match turret.moveBlocker without initializing the turret or shooter.
    private static final double OPEN = 0.25, CLOSED = 0.47;
    private int yellowId = 4;
    private PollenCounter counter = new PollenCounter();
    private Future<HuskyLens.Block[]> pending;
    private long requested, frameTime = -1;
    private int visible;
    private final java.util.Set<Integer> ids = new java.util.TreeSet<>();
    private String cameraStatus = "Waiting";

    @Override public void runOpMode() throws InterruptedException {
        List<NormalizedColorSensor> sensors = hardwareMap.getAll(NormalizedColorSensor.class);
        int index = 0;
        AnalogInput laser = hardwareMap.tryGet(AnalogInput.class, "laserSensor");
        AnalogInput otherInput = hardwareMap.tryGet(AnalogInput.class, "analog");
        int attempts = 0;
        // Driver labels for validating sensors. Pickup attempts can fail.
        int held = -1;
        ShooterIndicator indicator = new ShooterIndicator();
        double empty = Double.NaN, blocked = Double.NaN;
        TunerRunLog log = new TunerRunLog("Pollen", "running", "laser_V", "empty_V", "blocked_V",
                "yellow_id", "visible", "single_camera_id", "intake_direction", "events", "recent_yellow", "sustained_occupancy",
                "blocker_command", "analog_V", "attempt", "target_tps", "left_tps", "right_tps",
                "left_A", "right_A", "current_age_ms", "driver_held");
        HuskyLens camera = hardwareMap.tryGet(HuskyLens.class, "husky");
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
            indicator.init(hardwareMap);
            indicator.show(ShooterLight.OFF);
            while (!isStopRequested()) {
                int direction = 0;
                if (!isStarted()) {
                    telemetry.addLine("D-pad up/down yellow ID");
                    telemetry.addLine(laser == null ? "D-pad left/right sensor" : "G1 X = empty (red), B = blocked (green)");
                    telemetry.addLine("After START: G1 RT toggles intake, hold LT to reverse");
                    if (!sensors.isEmpty()) {
                        if (gamepad1.dpadRightWasPressed()) index = (index + 1) % sensors.size();
                        if (gamepad1.dpadLeftWasPressed()) index = (index + sensors.size() - 1) % sensors.size();
                    }
                    if (gamepad1.dpadUpWasPressed()) yellowId++;
                    if (gamepad1.dpadDownWasPressed()) yellowId = Math.max(1, yellowId - 1);
                } else if (!running || gamepad1.aWasPressed()) {
                    running = true;
                    attempts = 0;
                    held = 0;
                    counter = new PollenCounter();
                    frameTime = -1;
                    cameraStatus = "Waiting";
                    // Ignore a camera request from before reset.
                    requested = 0;
                }
                if (running) {
                    if (gamepad2.dpadUpWasPressed()) held = Math.min(4, held + 1);
                    if (gamepad2.dpadDownWasPressed()) held = Math.max(0, held - 1);
                    indicator.show(ShooterLight.inventory(held));
                    telemetry.addData("Manual held (G2 up/down)", "%d / 4  %s", held, indicator.status());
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
                    direction = reverse ? -1 : forward ? 1 : 0;
                    rollers.runCompetitionFeed(forward, reverse, false);
                    long now = System.nanoTime();
                    rollers.sampleVelocity(now);
                    if (forward) rollers.sampleForwardCurrent(now);
                    telemetry.addData("Pickup attempts (G1 Y)", attempts);
                    telemetry.addData("Intake target / left / right TPS", "%.0f / %.0f / %.0f",
                            rollers.targetTicksPerSecond(), rollers.leftTicksPerSecond(), rollers.rightTicksPerSecond());
                    telemetry.addData("G1 RT toggle / LT reverse", !controlsReady ? "Release triggers"
                            : reverse ? "REVERSE" : forward ? "ON" : "OFF");
                }
                telemetry.addData("Blocker command", "%s %.2f", blockerOpen ? "OPEN" : "CLOSED",
                        blockerOpen ? OPEN : CLOSED);
                telemetry.addLine("G2 D-pad left toggles | LT opens | LB holds toggle closed");
                if (camera != null) pollCamera(camera, worker);
                telemetry.addData("Floor pollen (ID " + yellowId + ")", camera == null ? "Check husky"
                        : frameTime < 0 ? cameraStatus
                        : SystemClock.elapsedRealtime() - frameTime > 350 ? "Stale" : Integer.toString(visible));
                double otherVolts = Double.NaN;
                if (otherInput != null) {
                    try {
                        otherVolts = otherInput.getVoltage();
                        telemetry.addData("Other input (analog)", "%.3f V", otherVolts);
                    } catch (RuntimeException failure) {
                        telemetry.addLine("Other analog input unavailable");
                    }
                }
                double volts = Double.NaN;
                if (laser != null) {
                    try {
                        volts = laser.getVoltage();
                    } catch (RuntimeException failed) {
                        telemetry.addLine("Laser read failed");
                    }
                    if (!running) {
                        if (gamepad1.xWasPressed()) empty = volts;
                        if (gamepad1.bWasPressed()) blocked = volts;
                    }
                    PollenCounter.Reading state = PollenCounter.laser(volts, empty, blocked);
                    telemetry.addData("Laser", "%.3f V %s | empty %.3f blocked %.3f", volts, state, empty, blocked);
                    if (state == PollenCounter.Reading.UNKNOWN) telemetry.addLine("Check X/B calibration in INIT");
                    counter.ramp(state, SystemClock.elapsedRealtime());
                } else if (sensors.isEmpty()) telemetry.addLine("No ramp sensor configured");
                else if (running) readRamp(sensors.get(index), true);
                else {
                    for (int i = 0; i < sensors.size(); i++) readRamp(sensors.get(i), i == index);
                }
                if (!running && frameTime >= 0 && SystemClock.elapsedRealtime() - frameTime <= 350) {
                    telemetry.addData("Camera IDs in view", ids.isEmpty() ? "None" : ids.toString());
                }
                if (running) {
                    telemetry.addData("Ramp", counter.sustainedOccupancy() ? "Occupied 0.5s+ (count unknown)" : "No sustained detection");
                    telemetry.addData("Ramp events", counter.arrivals());
                    telemetry.addData("With floor sighting in prior 1.5 s", counter.withSightings());
                    telemetry.addLine(counter.armed() ? "Ready | A resets" : "Waiting for clear ramp | A resets");
                }
                boolean fresh = frameTime >= 0 && SystemClock.elapsedRealtime() - frameTime <= 350;
                log.record(false, running ? 1 : 0, volts, empty, blocked, yellowId, fresh ? visible : -1,
                        fresh && ids.size() == 1 ? ids.iterator().next() : -1, direction,
                        counter.arrivals(), counter.withSightings(), counter.sustainedOccupancy() ? 1 : 0,
                        blockerOpen ? OPEN : CLOSED, otherVolts, attempts, rollers.targetTicksPerSecond(),
                        rollers.leftTicksPerSecond(), rollers.rightTicksPerSecond(),
                        forward ? rollers.leftCurrentAmps() : Double.NaN,
                        forward ? rollers.rightCurrentAmps() : Double.NaN, rollers.currentSampleAgeMs(), held);
                telemetry.addData("Pollen log", log.status());
                telemetry.update();
                sleep(10);
            }
        } finally {
            rollers.stop();
            blocker.setPosition(CLOSED);
            indicator.show(ShooterLight.OFF);
            worker.shutdownNow();
            log.close();
        }
    }

    private void readRamp(NormalizedColorSensor sensor, boolean selected) {
        String name = (selected ? "> " : "") + hardwareMap.getNamesOf(sensor);
        PollenCounter.Reading reading = PollenCounter.Reading.UNKNOWN;
        try {
            NormalizedRGBA rgb = sensor.getNormalizedColors();
            boolean distance = sensor instanceof DistanceSensor;
            double cm = distance ? ((DistanceSensor) sensor).getDistance(DistanceUnit.CM) : Double.NaN;
            reading = PollenCounter.classify(cm, rgb.red, rgb.green, rgb.blue);
            telemetry.addData(name, "%s %.1f cm R%.4f G%.4f B%.4f",
                    reading, cm, rgb.red, rgb.green, rgb.blue);
            if (selected && !distance) telemetry.addLine("No distance sensor - ramp detection disabled");
        } catch (RuntimeException failure) {
            telemetry.addData(name, "Read failed");
        }
        if (selected) counter.ramp(reading, SystemClock.elapsedRealtime());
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
