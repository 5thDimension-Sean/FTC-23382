package org.firstinspires.ftc.teamcode.pedro.subsystem;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.pedro.FlowerAlign;

import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;

/** One outstanding I2C request at most. Never wait on a camera read in the drive loop. */
public final class FlowerCamera {
    private final FlowerAlign align = new FlowerAlign();
    private HuskyLens camera;
    private ExecutorService worker;
    private Future<FlowerAlign.Frame> pending;
    private long requestedAt;
    private boolean discard;
    private String status = "Check husky on Expansion Hub bus 2";

    public void init(HardwareMap map) {
        try {
            camera = map.tryGet(HuskyLens.class, "husky");
            if (camera == null || !camera.knock()) return;
            camera.selectAlgorithm(HuskyLens.Algorithm.COLOR_RECOGNITION);
            worker = Executors.newSingleThreadExecutor();
            status = "Ready";
        } catch (RuntimeException failed) {
            status = "HuskyLens init failed";
        }
    }

    public void idle() {
        align.reset();
        discard = true;
    }

    public double poll() {
        if (worker == null) return 0;
        long now = System.nanoTime();
        if (pending != null && pending.isDone()) {
            try {
                if (!discard) align.observe(pending.get(), requestedAt);
            } catch (InterruptedException interrupted) {
                Thread.currentThread().interrupt();
                idle();
                return 0;
            } catch (java.util.concurrent.ExecutionException failed) {
                align.reset();
                status = "Camera read failed";
                pending = null;
                return 0;
            }
            pending = null;
        }
        if (pending == null && now - requestedAt >= 80_000_000L) {
            discard = false;
            requestedAt = now;
            pending = worker.submit(() -> {
                FlowerAlign.Frame frame = new FlowerAlign.Frame();
                for (HuskyLens.Block b : camera.blocks(FlowerAlign.COLOR_ID)) {
                    frame.add(b.id, b.x, b.y, b.width, b.height);
                }
                return frame;
            });
        }
        double right = align.strafeRight(now);
        status = align.status();
        return right;
    }

    public boolean available() { return worker != null; }
    public int confirmedCenter() { return align.confirmedCenter(System.nanoTime()); }
    public String status() { return status; }

    public void stop() {
        if (worker != null) worker.shutdownNow();
    }
}
