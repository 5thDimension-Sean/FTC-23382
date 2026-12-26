package org.firstinspires.ftc.teamcode.pedro;

import android.os.SystemClock;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedro.subsystem.intake;

import java.util.List;
import java.util.concurrent.ExecutionException;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;

/** Intake and sensor diagnostic. No drivetrain or shooter commands. */
@TeleOp(name = "HuskyLens Pollen + Ramp", group = "Test")
public final class FloorBallTest extends LinearOpMode {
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
        HuskyLens camera = hardwareMap.tryGet(HuskyLens.class, "husky");
        try {
            if (camera != null && camera.knock()) {
                camera.selectAlgorithm(HuskyLens.Algorithm.COLOR_RECOGNITION);
            } else camera = null;
        } catch (RuntimeException failure) {
            camera = null;
        }
        ExecutorService worker = Executors.newSingleThreadExecutor();
        boolean running = false;
        intake rollers = new intake();
        boolean controlsReady = false, forward = false;
        try {
            rollers.initTeleOp(hardwareMap);
            while (!isStopRequested()) {
                if (!isStarted()) {
                    telemetry.addLine("INIT: D-pad left/right sensor, up/down yellow ID");
                    telemetry.addLine("After START: G1 RT toggles intake, hold LT to reverse");
                    if (!sensors.isEmpty()) {
                        if (gamepad1.dpadRightWasPressed()) index = (index + 1) % sensors.size();
                        if (gamepad1.dpadLeftWasPressed()) index = (index + sensors.size() - 1) % sensors.size();
                    }
                    if (gamepad1.dpadUpWasPressed()) yellowId++;
                    if (gamepad1.dpadDownWasPressed()) yellowId = Math.max(1, yellowId - 1);
                } else if (!running || gamepad1.aWasPressed()) {
                    running = true;
                    counter = new PollenCounter();
                    frameTime = -1;
                    cameraStatus = "Waiting";
                    // Ignore a camera request from before reset.
                    requested = 0;
                }
                if (running) {
                    boolean pressed = gamepad1.rightTriggerWasPressed();
                    boolean reverse = gamepad1.left_trigger > 0.5;
                    if (!controlsReady) {
                        controlsReady = gamepad1.left_trigger < 0.1 && gamepad1.right_trigger < 0.1;
                        reverse = false;
                    } else if (reverse || pressed) {
                        forward = !reverse && !forward;
                    }
                    rollers.runCompetitionFeed(forward, reverse, false);
                    telemetry.addData("G1 RT toggle / LT reverse", !controlsReady ? "Release triggers"
                            : reverse ? "REVERSE" : forward ? "ON" : "OFF");
                }
                if (camera != null) pollCamera(camera, worker);
                telemetry.addData("Floor pollen (ID " + yellowId + ")", camera == null ? "Check husky"
                        : frameTime < 0 ? cameraStatus
                        : SystemClock.elapsedRealtime() - frameTime > 350 ? "Stale" : Integer.toString(visible));
                if (sensors.isEmpty()) telemetry.addLine("No normalized color sensor configured");
                else if (running) readRamp(sensors.get(index), true);
                else {
                    for (int i = 0; i < sensors.size(); i++) readRamp(sensors.get(i), i == index);
                }
                if (!running && frameTime >= 0 && SystemClock.elapsedRealtime() - frameTime <= 350) {
                    telemetry.addData("Camera IDs in view", ids.isEmpty() ? "None" : ids.toString());
                }
                if (running) {
                    telemetry.addData("Ramp", counter.likelyFull() ? "LIKELY FULL (3 pollen)" : "Full unconfirmed");
                    telemetry.addData("Yellow sensor events", counter.arrivals());
                    telemetry.addData("With floor sighting in prior 1.5 s", counter.withSightings());
                    telemetry.addLine(counter.armed() ? "Ready | A resets" : "Waiting for clear ramp | A resets");
                }
                telemetry.update();
                sleep(10);
            }
        } finally {
            rollers.stop();
            worker.shutdownNow();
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
