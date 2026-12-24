package org.firstinspires.ftc.teamcode.pedro.subsystem;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;

public final class TunerRunLog {
    private final String directory;
    private final String[] keys;
    private File file;
    private File pending;

    public TunerRunLog(String directory, String... keys) {
        this.directory = directory;
        this.keys = keys;
    }
    private BufferedWriter csv;
    private String status;
    private long startNs;
    private long nextSampleNs;
    private long nextFlushNs;

    public void start() {
        File folder = new File(AppUtil.FIRST_FOLDER, directory);
        file = new File(folder, "run-" + System.currentTimeMillis() + ".csv");
        pending = new File(folder, file.getName() + ".part");
        try {
            if (!folder.isDirectory() && !folder.mkdirs()) {
                throw new IOException("Cannot create " + folder);
            }
            csv = new BufferedWriter(new FileWriter(pending));
            csv.write("time_s");
            for (String key : keys) csv.write("," + key);
            csv.newLine();
            status = file.getName();
        } catch (IOException | SecurityException e) {
            finish(false);
            status = "Recording failed: " + e.getMessage();
        }
        startNs = System.nanoTime();
        nextSampleNs = nextFlushNs = 0;
    }

    public String status() {
        return status;
    }

    void sample(double... values) {
        record(true, values);
    }

    // TeleOp already publishes its own Panels packet.
    public void record(boolean publishPanels, double... values) {
        long elapsed = System.nanoTime() - startNs;
        if (elapsed < nextSampleNs) return;
        nextSampleNs = elapsed + 20_000_000L;
        if (publishPanels) {
            TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
            for (int i = 0; i < keys.length; i++) panels.addData(keys[i], values[i]);
            panels.update();
        }

        if (csv == null) return;
        try {
            csv.write(Double.toString(elapsed / 1e9));
            for (double value : values) csv.write("," + value);
            csv.newLine();
            if (elapsed >= nextFlushNs) {
                csv.flush();
                nextFlushNs = elapsed + 1_000_000_000L;
            }
        } catch (IOException e) {
            finish(false);
            status = "Recording stopped: " + e.getMessage();
        }
    }

    public void close() {
        finish(true);
    }

    private void finish(boolean publish) {
        if (csv == null) return;
        try {
            csv.close();
            // The laptop watcher only sees completed runs.
            if (publish && !pending.renameTo(file)) status = "Could not finalize " + pending;
        } catch (IOException e) {
            status = "Close failed: " + e.getMessage();
        } finally {
            csv = null;
        }
    }
}
